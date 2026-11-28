---
name: can-rx-drops-and-fd-port
description: Why oil-pressure frames were dropped on the MCP2515, the interim fix, and what to carry into the imminent CANBed FD (MCP2517FD) port
metadata:
  type: project
---

**Finding (2026-11-27):** the ECM sends ENGINE_GENERAL_STATUS_4 (0x4C1) then _5 (0x4D1, oil pressure)
a fraction of a ms apart every 500 ms. With both filtered into MCP2515 RXB1 (single buffer, no rollover
out of RXB1) and polled at 250 Hz, a sim against test_scripts/GMLAN_2026-02-14_14-39-30.blf showed
~93% of oil frames dropped. Symptom: oil warning on for seconds after boot (p_oil_psi starts at 0).

**Interim fix on the MCP2515 board:** both IDs moved to RXB0 (rollover into RXB1), CAN read on every
loop() pass gated on the INT pin (D7/PE6, no external pullup, so INPUT_PULLUP is required), SPI backup
read each tick. Margin depends on the longest tick body (the 10 Hz slot); sim says < ~1 ms is clean.
In-car result (2026-11-28, ~2 s of DEBUG output): rx gap max ~1.14 ms every print period; rx ovr
b0,b1 stuck at 1,1 (cumulative), i.e. one overflow per buffer, almost certainly during setup() before
loop() starts reading, and none after. p_oil updating normally. Not run long enough to rule out a
small drop rate at the 1.14 ms gap. Clearing EFLG at the end of setup() would remove the startup count.

**Decision:** no INT-pin ISR. The car will use the CANBed FD (MCP2517FD); the user has 3 boards and
the port is imminent. The non-FD CANBed was only for experimenting.

**Why:** the 2517's message RAM and configurable RX FIFOs remove the 2-buffer problem, so ISR work
on the MCP2515 would be thrown away.

**How to apply (FD port):**
- Keep poll_can()/service_can_rx()/handle_received_message() and the gap instrumentation.
- Replace the RXB0/RXB1 filter layout with 2517 filters into one RX FIFO sized >= 8 messages.
- Drain the FIFO until empty each call; check whether the chosen library reads only one frame per call.
- Replace checkClearRxOverflow() with the 2517 FIFO overflow flags.
- Check on the FD schematic which pin INT goes to.
