#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "elevator.h"

#define TELEMETRY_INTERVAL_MS  500U
#define TELEMETRY_TIMER        TIMER5

/*
 * Telemetry_Init
 * Starts TIMER5 as a periodic 500ms timer.
 * ISR calls Telemetry_Tick which sets an internal ready flag.
 */
void Telemetry_Init(void);

/*
 * Telemetry_Tick  (called from TIMER5 ISR every 500ms)
 * Sets the internal ready flag. No UART work inside ISR.
 */
void Telemetry_Tick(void);

/*
 * Telemetry_IsReady
 * Returns 1 if 500ms has elapsed since last send.
 * Clears the flag automatically on read.
 * Poll in main loop — when 1, call Telemetry_Send immediately.
 */
uint8 Telemetry_IsReady(void);

/*
 * Telemetry_Send
 * Formats and transmits a status report over UART (blocking).
 * Output format:
 *   [A] Fl:X Dir:UP   Spd:100 State:MOVING_UP
 *   [B] Fl:X Dir:---  Spd:0   State:DOORS_OPEN  COMM:OK
 */
void Telemetry_Send(Elevator_t *elevA, RemoteState_t *elevB);

/*
 * Telemetry_PrintUint8
 * Converts uint8 to decimal ASCII and transmits via UART.
 * No printf used — safe for bare-metal.
 */
void Telemetry_PrintUint8(uint8 val);

#endif /* TELEMETRY_H */