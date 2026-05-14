#ifndef MASTER_APP_H
#define MASTER_APP_H

#include "Elevator_Types.h"

/* -----------------------------------------------------------------------
 * Master board GPIO mapping
 *
 * Cabin Buttons (Elev A): PA0-PA3  (floors 1-4), EXTI 0-3
 * Emergency Stop (A)    : PA4  – NOTE: PA4 also used as SPI CS (output).
 *                          Use PA8 for emergency on Master instead.
 * Hallway Calls         : PB0 (U1), PB1 (D2), PB2 (U2),
 *                          PB3 (D3), PB4 (U3), PB5 (D4) – wait!
 *                          PB3/4/5 = SPI. Use PC0-PC5 for hall calls.
 * Floor Sensors (A)     : PA5-PA8, EXTI 5-8
 * Motor LED PWM (A)     : PB6 → TIM4 CH1 AF2   (same pin as Slave board)
 * UART TX               : PA9  AF7
 *
 * SPI Master pins:
 *   PA4=CS(out), PB3=SCK, PB4=MISO, PB5=MOSI
 *
 * Final GPIO plan (no conflicts):
 *   Cabin btns A  : PC0-PC3   EXTI PORT_C, lines 0-3
 *   Emergency A   : PC4       EXTI PORT_C, line 4
 *   Floor sensors A: PC5-PC8  EXTI PORT_C, lines 5-8
 *   Hall calls    : PB8(U1), PB9(D2), PB10(U2), PB11(D3), PB12(U3), PB13(D4)
 *                   → EXTI PORT_B, lines 8-13
 *   Motor PWM A   : PA0 → TIM2 CH1 AF1
 *   UART1 TX      : PA9  AF7
 *   SPI CS        : PA4  output
 *   SPI SCK       : PB3  AF5
 *   SPI MISO      : PB4  AF5
 *   SPI MOSI      : PB5  AF5
 * ----------------------------------------------------------------------- */

void MasterApp_Init(void);
void MasterApp_Run(void);

/* ISR callbacks */
void MasterApp_CabinButtonISR(uint8 floor);
void MasterApp_EmergencyISR(void);
void MasterApp_FloorSensorISR(uint8 floor);
void MasterApp_HallCallISR(uint8 floor, uint8 direction); /* direction: CALL_UP/CALL_DOWN */

#endif /* MASTER_APP_H */
