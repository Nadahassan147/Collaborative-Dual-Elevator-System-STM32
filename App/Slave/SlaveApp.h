#ifndef SLAVE_APP_H
#define SLAVE_APP_H

#include "Elevator_Types.h"

/* -----------------------------------------------------------------------
 * Slave board GPIO mapping  (STM32F401 – same package as Master)
 *
 * Cabin Buttons  : PC0-PC3 (floor 1-4), EXTI lines 0-3
 * Emergency Stop : PC4,     EXTI line 4
 * Floor Sensors  : PC5-PC8, EXTI lines 5-8
 * Motor LED (PWM): PB6  → TIM4 CH1 (AF2)
 * UART TX        : PA9  (same as Master – only one PC connected at a time)
 *
 * SPI (shared with Master harness):
 *   PA4 = CS-in (monitored), PB3=SCK, PB4=MISO, PB5=MOSI
 * ----------------------------------------------------------------------- */

void SlaveApp_Init(void);
void SlaveApp_Run(void);   /* call in main() infinite loop */

/* Called from ISRs to update shared flags (volatile) */
void SlaveApp_CabinButtonISR(uint8 floor);
void SlaveApp_EmergencyISR(void);
void SlaveApp_FloorSensorISR(uint8 floor);

/* Called from Timer ISR (50 ms scheduler tick) */
void SlaveApp_SchedulerTick(void);

#endif /* SLAVE_APP_H */
