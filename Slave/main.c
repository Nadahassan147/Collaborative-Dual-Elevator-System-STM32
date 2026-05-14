/*
 * Slave/main.c
 *
 * Entry point for Board B (Slave MCU – Elevator B).
 * Flash this binary to the Slave STM32F401xE.
 *
 * Build: add -DBOARD_SLAVE to compiler flags or simply build this target.
 */

#include "Rcc.h"
#include "SlaveApp.h"

int main(void) {
    Rcc_Init();         /* Enable HSI oscillator */
    SlaveApp_Init();    /* Peripheral + application init */
    SlaveApp_Run();     /* Never returns */
    return 0;
}
