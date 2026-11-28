#include "can.h"


static void decodeGenStatus1(const unsigned char *buf, EngineData *engData){
    // Decode engine RPM
    // uint16_t rpmInt = buf[1] << 8 | buf[2];
    engData->rpm = ((uint16_t)buf[1] << 8 | buf[2]) * 0.25;
}

static void decodeVehicleSpeedAndDistance(const unsigned char *buf, EngineData *engData){
    // Decode vehicle speed
    engData->kph = ((buf[0] & 0x7F) << 8 | buf[1]) * 0.015625;
    engData->mph = engData->kph * 0.6213712;
}

static void decodeEngGenStat4(const unsigned char *buf, EngineData *engData){

    // Decode engine coolant temp, degC
    engData->t_cool = buf[2] - 40;
}

static void decodeEngGenStat5(const unsigned char *buf, EngineData *engData){
    // Decode engine oil pressure
    engData->p_oil_kpa = buf[2] * 4;
    engData->p_oil_psi = buf[2] * 0.580152;
    engData->cel_on    = (buf[6] & 0x4) >> 2;
}

void service_can_rx(MCP_CAN &can, EngineData *engData, bool gate_on_int_pin){
    // Read every frame waiting in the MCP2515 and decode it into engData.
    // Called on every pass of loop(), not just on the main tick: the MCP2515 has only
    // two RX buffers and the ECM sends some frames back to back, so a frame that isn't
    // read before the next one for the same buffer arrives is dropped.
    // MCP_PIN_INT is low while any RX buffer is full (only RX0IF/RX1IF are enabled in
    // CANINTE), so the common case of no frame waiting costs a pin read, not an SPI transfer.
    // With gate_on_int_pin false, skip the pin and ask over SPI: a backup in case the
    // pin is broken or stuck high.
    // Bounded to the number of RX buffers so a stuck-low INT pin can't hang the loop.
    unsigned char len;
    unsigned char buf[MAX_CHAR_IN_MESSAGE];

    for(uint8_t i = 0; i < MCP_NUM_RX_BUFFERS; i++){
        if(gate_on_int_pin && (digitalRead(MCP_PIN_INT) != LOW)){
            break;
        }
        if(can.readMsgBuf(&len, buf) != CAN_OK){
            break;
        }
        handle_received_message(can.getCanId(), buf, engData);
    }
}

// Gap tracking for poll_can(). The MCP2515 only buffers two frames, so the time
// between calls must stay shorter than the gap between back-to-back frames from the ECM.
static uint16_t t_last_poll       = 0;   // TCNT1 at the previous poll_can() call
static uint16_t gap_max_counts    = 0;   // Longest gap seen since the last get/reset
static bool     gap_skip          = 1;   // t_last_poll isn't valid until the first call
static uint16_t t_pause_start     = 0;   // TCNT1 when can_rx_gap_pause() was called

void poll_can(MCP_CAN &can, EngineData *engData){
    uint16_t t_now = timer1_now();
    if(!gap_skip){
        uint16_t gap = t_now - t_last_poll;   // Unsigned subtraction handles TCNT1 wrap
        if(gap > gap_max_counts){ gap_max_counts = gap; }
    }
    gap_skip = 0;
    t_last_poll = t_now;

    service_can_rx(can, engData, CAN_RX_GATE_ON_INT_PIN);
}

uint16_t can_rx_gap_max_get_reset(void){
    uint16_t m = gap_max_counts;
    gap_max_counts = 0;
    return m;
}

void can_rx_gap_pause(void){
    t_pause_start = timer1_now();
}

void can_rx_gap_resume(void){
    // Shift the gap in progress forward by the paused time; the rest of the tick still counts.
    // Breaks if the pause is longer than one TCNT1 wrap.
    t_last_poll += timer1_now() - t_pause_start;
}

void handle_received_message(
    const unsigned long canId,
    const unsigned char *buf,
    EngineData *engData){
 
      // Decode the correct message
      switch(canId){
        case ID_ENGINE_GENERAL_STATUS_1:     
            decodeGenStatus1(buf, engData);
            break;

        case ID_VEHICLE_SPEED_AND_DISTANCE:
            decodeVehicleSpeedAndDistance(buf, engData);
            break;

        case ID_ENGINE_GENERAL_STATUS_4:
            decodeEngGenStat4(buf, engData);
            break;

        case ID_ENGINE_GENERAL_STATUS_5: 
            decodeEngGenStat5(buf, engData);
            break;

        }   
}




static uint8_t scale_to_u8(float value, float scale){
    // Convert a physical value to a rounded uint8 count, saturating at 0 and 255
    float counts = value / scale + 0.5;
    if (counts <= 0)   return 0;
    if (counts >= UINT8_MAX) return UINT8_MAX;
    return (uint8_t)counts;
}

void send_gaugedriver_status(MCP_CAN &can, const EngineData *engData){
    // Pack and transmit gaugedriver_status. Layout must match dbc/gaugeDriver.dbc
    //   byte 0: v_bus     (GD_SCALE_V_BUS)
    //   byte 1: fuel_gal  (GD_SCALE_FUEL_GAL)
    //   byte 2: fuel_pct  (GD_SCALE_FUEL_PCT)
    //   byte 3: bit GD_BIT_AC_REQ = AC_req, bit GD_BIT_CEL = CEL
    unsigned char txBuf[DLC_GAUGEDRIVER];

    txBuf[0] = scale_to_u8(engData->v_bus,       GD_SCALE_V_BUS);
    txBuf[1] = scale_to_u8(engData->gas_gallons, GD_SCALE_FUEL_GAL);
    txBuf[2] = scale_to_u8(engData->gas_perc,    GD_SCALE_FUEL_PCT);
    txBuf[3] = (engData->AC_req << GD_BIT_AC_REQ) | (engData->CEL << GD_BIT_CEL);

    can.sendMsgBuf(ID_GAUGEDRIVER, 0, 0, DLC_GAUGEDRIVER, txBuf);
}


#ifdef AC_COMPRESSOR_ENABLE
void send_platform_gen_status(MCP_CAN &can, const EngineData *engData){
    // Pack and transmit platform_general_status (0x1F1). Impersonates the BCM so the
    // ECM will run the AC compressor. Unlisted signals are sent as 0, same as
    // test_scripts/ac_compressor_cycle.py.
    //   system_power_mode    = Run
    //   ac_comp_mode_request = Engage if AC_req, else Disengage
    //   ac_comp_sys_vda      = Available
    //   ac_comp_norm_load_validity = Valid, ac_comp_normalized_load = 0
    unsigned char txBuf[DLC_PLATFORM_GEN_STATUS] = {0};
    uint8_t modeReq = engData->AC_req ? AC_MODE_ENGAGE : AC_MODE_DISENGAGE;

    txBuf[PGS_BYTE_PWR_MODE] = PWR_MODE_RUN << PGS_SHIFT_PWR_MODE;
    txBuf[PGS_BYTE_AC]       = (modeReq          << PGS_SHIFT_AC_MODE_REQ)
                             | (AC_VDA_AVAILABLE << PGS_SHIFT_AC_VDA);

    can.sendMsgBuf(ID_PLATFORM_GEN_STATUS, 0, 0, DLC_PLATFORM_GEN_STATUS, txBuf);
}

void send_platform_cfg_data(MCP_CAN &can){
    // Pack and transmit platform_configuration_data (0x4E9). Only the compressor type
    // is set. Unlisted signals are sent as 0, same as the Python reference.
    unsigned char txBuf[DLC_PLATFORM_CFG_DATA] = {0};

    txBuf[PCD_BYTE_AC_COMP_TYPE] = AC_COMP_TYPE_FIXED_CLUTCHED << PCD_SHIFT_AC_COMP_TYPE;

    can.sendMsgBuf(ID_PLATFORM_CFG_DATA, 0, 0, DLC_PLATFORM_CFG_DATA, txBuf);
}
#endif
