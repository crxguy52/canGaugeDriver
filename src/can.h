#pragma once
#include "Arduino.h"
#include "hwdefs.h"
#include "typedefs.h"
#include "limits.h"
#include "timers.h"

#include "Longan_CAN_MCP2515/mcp_can.h"

void send_gaugedriver_status(MCP_CAN &can, const EngineData *engData);
#ifdef AC_COMPRESSOR_ENABLE
void send_platform_gen_status(MCP_CAN &can, const EngineData *engData);
void send_platform_cfg_data(MCP_CAN &can);
#endif
// gate_on_int_pin values for service_can_rx()
#define CAN_RX_GATE_ON_INT_PIN  true    // Check MCP_PIN_INT first: cheap when no frame is waiting
#define CAN_RX_POLL_SPI         false   // Ask the MCP2515 over SPI, works even if the INT pin is broken
void service_can_rx(MCP_CAN &can, EngineData *engData, bool gate_on_int_pin);

// Call on every pass of loop(). Reads waiting frames and tracks the longest gap between calls.
void poll_can(MCP_CAN &can, EngineData *engData);
// Longest gap between poll_can() calls since the last call to this, in TCNT1 counts. Resets it.
uint16_t can_rx_gap_max_get_reset(void);
// Bracket time that exists only in DEBUG builds (serial prints) so it isn't counted as a gap
void can_rx_gap_pause(void);
void can_rx_gap_resume(void);
void handle_received_message(const unsigned long canId, const unsigned char *buf, EngineData *engData);
