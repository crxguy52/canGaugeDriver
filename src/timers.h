#pragma once
#include "Arduino.h"

// Loop timing, Hz
#define MAIN_INT_FREQ_HZ    250    // Timer0: runs the main loop at this frequency. Prescaler and compare value are calculated below.
#define FREQ_V_BUS_HZ       10     // Frequency to sample and transmit bus voltage
#define FREQ_1HZ 			1 	   // How often to send the slow BCM (AC) messages
#define WARN_BLINK_HZ       4      // When there's a warning, blink a light this fast

#define TIMER1_PRESCALER    64      // Timer1 is a 16-bit counter

// Timer4: software-routed PWM for the fuel gauge. Matches analogWrite's frequency
// so the dutyTest calibration carries over.
#define TIMER4_PRESCALER    128     // timer4_init() only implements this one value
#define TIMER4_TOP          255     // 8-bit PWM, same resolution as analogWrite
#define TIMER4_PWM_FREQ     (F_CPU / TIMER4_PRESCALER / (TIMER4_TOP + 1))

#if TIMER4_PRESCALER != 128
  #error "timer4_init() only sets the clock select bits for one prescaler, update it if TIMER4_PRESCALER changes"
#endif


// Calculate the prescaler and compare value
#define COUNT_INTVL_V_BUS     (MAIN_INT_FREQ_HZ / FREQ_V_BUS_HZ)
#define COUNT_INTVL_1HZ       (MAIN_INT_FREQ_HZ / FREQ_1HZ)
#define TIMER1_FREQ           (F_CPU / TIMER1_PRESCALER)
#define TIMER1_COMPARE_VALUE  100       // Initialize fast so it updates quickly
#define TIMER1_US_PER_COUNT   (1e6 * TIMER1_PRESCALER / F_CPU)   // TCNT1 resolution, used to time the main loop in DEBUG
#define WARN_BLINK_COUNTS     (TIMER1_FREQ / (2*WARN_BLINK_HZ))

#if WARN_BLINK_COUNTS > 0xFFFF
  #error "WARN_BLINK_COUNTS does not fit in 16-bit OCR1C - raise WARN_BLINK_HZ or lower TIMER1_FREQ"
#endif


// ---- Timer0 (8-bit CTC) config, derived from MAIN_INT_FREQ_HZ ----
// Timer0 counts 0..OCR0A then resets, dividing F_CPU by
// prescaler * (OCR0A + 1). OCR0A is 8 bits (max 255), so only
// F_CPU / (prescaler * N) for N in [1,256], prescaler in {1,8,64,256,1024}
// are actually reachable.

// Pick the smallest prescaler that keeps the tick count within 8 bits
#if   (F_CPU / 1UL    / MAIN_INT_FREQ_HZ) <= 256
  #define TIMER0_PRESCALER 1UL
#elif (F_CPU / 8UL    / MAIN_INT_FREQ_HZ) <= 256
  #define TIMER0_PRESCALER 8UL
#elif (F_CPU / 64UL   / MAIN_INT_FREQ_HZ) <= 256
  #define TIMER0_PRESCALER 64UL
#elif (F_CPU / 256UL  / MAIN_INT_FREQ_HZ) <= 256
  #define TIMER0_PRESCALER 256UL
#elif (F_CPU / 1024UL / MAIN_INT_FREQ_HZ) <= 256
  #define TIMER0_PRESCALER 1024UL
#else
  #error "MAIN_INT_FREQ_HZ too low - no Timer0 prescaler can reach it"
#endif

#define TIMER0_COMPARE_VALUE ((F_CPU + (TIMER0_PRESCALER * MAIN_INT_FREQ_HZ) / 2) \
                        / (TIMER0_PRESCALER * MAIN_INT_FREQ_HZ)) - 1


#if TIMER0_COMPARE_VALUE > 255
  #error "TIMER0_COMPARE_VALUE out of 8-bit range - check MAIN_INT_FREQ_HZ"
#endif


// Configure timer0 to run at MAIN_INT_FREQ_HZ
void timer0_init(void);

void timer1_init(void);

// Read the free-running Timer1 counter (TIMER1_US_PER_COUNT per count), interrupt-safe
uint16_t timer1_now(void);

// Configure timer4 as a fast-PWM timebase with no output pins connected
void timer4_init(void);
