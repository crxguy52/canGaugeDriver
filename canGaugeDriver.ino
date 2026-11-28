#include "src/Longan_CAN_MCP2515/mcp_can.h"
#include "src/typedefs.h"
#include "src/utils/utils.h"
#include "src/hwdefs.h"
#include "src/limits.h"
#include "src/timers.h"
#include "src/can.h"
#include "src/interrupts.h"
#include "src/outputs.h"
#include <SPI.h>

#define CPU_LED_MAINLOOP
#define CPU_LED_TX1
//#define DEBUG    


/*
GaugeDriver
Program for a Seeed CANBed to recieve CAN data from a GM ECU
and drive a NB Miata tach, speedo, coolant gauge, and lights
Also, send the appropriate CAN messages to command the AC compressor

Every pass of loop(), as fast as it spins:
  - Reads any CAN frames waiting in the MCP2515 and decodes them into engData (can.cpp)

Timer0 sets a flag at MAIN_INT_FREQ_HZ; each tick the main loop:
  - At FREQ_V_BUS_HZ
    - Reads inputs (bus voltage, fuel level, CEL pin, AC request), transmits them in gaugedriver_status over CAN

  - At FREQ_V_BUS_HZ, offset by half an interval (only if AC_COMPRESSOR_ENABLE)
    - Transmits Platform General Status (AC compressor request)

  - At FREQ_1HZ (only if AC_COMPRESSOR_ENABLE)
    - Transmits Platform Configuration Data (AC compressor type)

  - Sets all outputs from engData (outputs.cpp): lights, coolant and fuel PWM,
    tach/speedo intervals and enables, warning flags

Timer1 is used to drive variable frequency outputs
  - TIMER1 COMPA is the tach
    - If tach_enable, interrupt toggles PIN_TACH, else holds it low
    - Always COMPA += count_intvl_tach
  - TIMER1 COMPB is the speedo
    - If speed_enable, interrupt toggles PIN_SPEED, else holds it low
    - Always COMPB += count_intvl_speed
  - TIMER1 COMPC blinks PIN_SRS while warn_blink_flag is set (any warning flag active)

Timer3 is left as Arduino set it up, so analogWrite drives the coolant gauge (PIN_COOLANT)

Timer4 drives the fuel gauge PWM (PIN_FUEL) at TIMER4_PWM_FREQ, with no output pins connected
  - TIMER4 OVF sets PIN_FUEL high, COMPA (OCR4A = fuel_duty) sets it low
*/
 

// Set CAN tranciever chip select pin
MCP_CAN CAN(SPI_CS_PIN);    

 // Define all the variables
EngineData engData;

#ifdef DEBUG
  // CAN RX overflow counts, printed at FREQ_V_BUS_HZ
  uint16_t rx_ovr_events_b0    = 0;   // Number of debug periods in which RXB0 overflowed (dropped >= 1 frame)
  uint16_t rx_ovr_events_b1    = 0;   // Same for RXB1
#endif

volatile bool flag_mainloop = 0;

// Counter variables
uint16_t loopCount                    = 0;
uint16_t count_end_adc                = COUNT_INTVL_V_BUS;    // Runs at FREQ_V_BUS_HZ
uint16_t count_end_patform_gen_stat   = COUNT_INTVL_V_BUS/2;  // Same rate, just offset by half an interval
uint16_t count_end_platform_cfg_data  = COUNT_INTVL_1HZ - 1;  // Offset this interval by 1 so all the events don't happen at once
volatile uint16_t count_intvl_tach    = TIMER1_COMPARE_VALUE;
volatile uint16_t count_intvl_speed   = TIMER1_COMPARE_VALUE;
volatile bool tach_enable             = 0;    // Set in main loop, read by the tach ISR
volatile bool speed_enable            = 0;    // Set in main loop, read by the speedo ISR
volatile bool warn_blink_flag         = 0;
volatile uint8_t fuel_duty            = 0;    // Set in main loop, read by the Timer4 fuel PWM ISRs


void setup()
{
    Serial.begin(115200);       // USB serial port
    
    while (CAN_OK != CAN.begin(CAN_500KBPS))    // init can bus : baudrate = 500k
    {
        Serial.println("CAN BUS FAILED TO INITIALIZE!");
        delay(100);
    }
    Serial.println("CAN BUS INITIALIZED!");

    // Configure the output pins
    pinMode(PIN_ALT,      OUTPUT);
    pinMode(PIN_SRS,      OUTPUT);
    pinMode(PIN_SPEED,    OUTPUT);
    pinMode(PIN_CEL_OUT,  OUTPUT);
    pinMode(PIN_COOLANT,  OUTPUT);
    pinMode(PIN_ABS,      OUTPUT);
    pinMode(PIN_FUEL,     OUTPUT);
    pinMode(PIN_OILP,     OUTPUT);
    pinMode(PIN_TACH,     OUTPUT);
    pinMode(PIN_LED,      OUTPUT);
    pinMode(MCP_PIN_INT,  INPUT_PULLUP);   // MCP2515 drives it; pullup keeps it high (no frame) if it floats

    // Configure the arbID masks on the MCP2515 so we only recieve the messages we care about
    // MCP2515 has 2 masks and 6 filters:
    // 1 mask (RXM0) and 2 filters (RXF0-1) for RXB0 and
    // 1 mask (RXM1) and 4 filters (RXF2-5) for RXB1
    // This libarary enables rolling messages from RXB0 to RXB1 by default (RXB0CTRL:BUKT = 1)

    CAN.init_Mask(0, 0, 0x7FF);        // All bits must match
    CAN.init_Mask(1, 0, 0x7FF);        // All bits must match

    // The ECM sends ENGINE_GENERAL_STATUS_4 and _5 back to back (a fraction of a ms
    // apart). Both go to RXB0 so the second one can roll over into RXB1 instead of
    // being dropped while the first is still unread. RXB1 can't roll back into RXB0.
    // Filters for RXB0 (RXF0-1)
    CAN.init_Filt(0, 0, ID_ENGINE_GENERAL_STATUS_4);
    CAN.init_Filt(1, 0, ID_ENGINE_GENERAL_STATUS_5);

    // Filters for RXB1 (RXF2-5)
    CAN.init_Filt(2, 0, ID_ENGINE_GENERAL_STATUS_1);
    CAN.init_Filt(3, 0, ID_VEHICLE_SPEED_AND_DISTANCE);
    CAN.init_Filt(4, 0, ID_VEHICLE_SPEED_AND_DISTANCE);   // Duplicate just to blank out this filter
    CAN.init_Filt(5, 0, ID_VEHICLE_SPEED_AND_DISTANCE);   // Duplicate just to blank out this filter

    // Set up the timer0 interrupt to run at MAIN_INT_FREQ_HZ
    timer0_init();

    // Congifure timer1
    timer1_init();

    // Configure timer4 for the fuel gauge PWM
    timer4_init();

    // Enable global interrupts
    sei();
}


void loop(){

  // Read CAN on every pass, not just on the main tick
  poll_can(CAN, &engData);

  if(flag_mainloop == 1){     // Main loop flag is set in TIMER0 interrupt

    flag_mainloop = 0;

    #ifdef CPU_LED_MAINLOOP
      digitalWrite(PIN_LED, HIGH);    // High for the whole tick: its width is the longest CAN RX gap
    #endif

    // Backup read over SPI that ignores the INT pin. If MCP_PIN_INT is broken or
    // stuck high, CAN RX falls back to the tick rate instead of stopping silently.
    service_can_rx(CAN, &engData, CAN_RX_POLL_SPI);


    // If it's time to read bus voltage, read and transmit it 
    if (is_due(loopCount, &count_end_adc, COUNT_INTVL_V_BUS)) {

      #ifdef CPU_LED_TX1
        digitalWrite(PIN_LED, HIGH);
      #endif

      // Read bus voltage and gas
      engData.v_bus = analogRead(ADC_VBUS)* ADC2VBUS;

      // Read fuel level (interp1f clamps to the table ends)
      engData.gas_gallons = interp1f(analogRead(ADC_GAS), gasGaugeCounts, gasGaugeGallons, gasNumPts);
      engData.gas_perc = engData.gas_gallons / GAS_CAPACITY * 100;

      // Read the check engine light pin, true = lamp on
      engData.CEL = (digitalRead(PIN_CEL_IN) == CEL_IN_ACTIVE);

      // Read AC compressor request, true = AC requested
      engData.AC_req = (digitalRead(PIN_AC_REQ) == AC_REQ_ACTIVE);

      // Transmit bus voltage, fuel level, AC request and CEL over CAN
      send_gaugedriver_status(CAN, &engData);


    #ifdef DEBUG
        // Overflows since the last print, read before the prints can cause their own
        uint8_t ovr = CAN.checkClearRxOverflow();
        if(ovr & MCP_EFLG_RX0OVR){ rx_ovr_events_b0++; }
        if(ovr & MCP_EFLG_RX1OVR){ rx_ovr_events_b1++; }

        uint16_t rx_gap_max_counts = can_rx_gap_max_get_reset();

        // The prints only exist in DEBUG. Keep their time out of the RX gap (the rest
        // of this tick still counts) so the number reflects the release build.
        can_rx_gap_pause();

        // Serial.print("RPM = ");    Serial.print(engData.rpm);         Serial.print(", ");
        // Serial.print("mph = ");    Serial.print(engData.mph);         Serial.print(", ");
        Serial.print("t_cool = "); Serial.print(engData.t_cool);      Serial.print(", ");
        Serial.print("p_oil, lim = ");  Serial.print(engData.p_oil_psi);   Serial.print(", ");
        Serial.print(interp1f(engData.rpm, oilLimRPM, oilLimPsi, oilLimNpts)); Serial.print(", ");
        // Serial.print("CEL = ");    Serial.print(engData.CEL);         Serial.print(", ");
        // Serial.print("AC_req = "); Serial.print(engData.AC_req);      Serial.print(", ");
        Serial.print("v_bus = ");  Serial.print(engData.v_bus); Serial.print(", ");
        // Serial.print("gas = ");    Serial.print(engData.gas_gallons); Serial.print(" "); Serial.print(engData.gas_perc); Serial.print(", ");
        Serial.print("Flags for oil, cool, voltage: ");
        Serial.print(engData.flag_oil_low);  Serial.print(",");
        Serial.print(engData.flag_cool_hot); Serial.print(",");
        Serial.print(engData.flag_v_low);  Serial.print(", ");
        Serial.print("rx gap max us = "); Serial.print(rx_gap_max_counts * TIMER1_US_PER_COUNT, 0); Serial.print(", ");
        Serial.print("rx ovr b0,b1 = ");  Serial.print(rx_ovr_events_b0); Serial.print(","); Serial.print(rx_ovr_events_b1);
        Serial.println();

        // Discard any overflow the prints caused. Max gap is per print period; overflow counts are cumulative.
        can_rx_gap_resume();
        CAN.checkClearRxOverflow();
      #endif
    }

    // If it's time, transmit Platform General Status (AC compressor request)
    // AC_req is refreshed in the ADC slot above, at the same rate
    if (is_due(loopCount, &count_end_patform_gen_stat, COUNT_INTVL_V_BUS)) {
      #ifdef AC_COMPRESSOR_ENABLE
        send_platform_gen_status(CAN, &engData);
      #endif
    }

    // If it's time, transmit Platform Configuration Data (AC compressor type)
    if (is_due(loopCount, &count_end_platform_cfg_data, COUNT_INTVL_1HZ)) {
      #ifdef AC_COMPRESSOR_ENABLE
        send_platform_cfg_data(CAN);
      #endif
    }

    // Set the outputs based on the data and measurements we've received
    set_outputs(&engData);

    #if defined(CPU_LED_MAINLOOP) || defined(CPU_LED_TX1)
        digitalWrite(PIN_LED, LOW);
    #endif

    loopCount += 1;   // Increment the loop counter

  } // End if mainloop flag
} // End mainloop
