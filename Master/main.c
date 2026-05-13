/*
 * Master/main.c
 *
 * Entry point for Board A (Master MCU – Dispatcher + Elevator A).
 * Flash this binary to the Master STM32F401xE.
 *
 * Build: add -DBOARD_MASTER to compiler flags or simply build this target.
 */

#include "Rcc.h"
#include "MasterApp.h"

int main(void) {
    Rcc_Init();          /* Enable HSI oscillator */
    MasterApp_Init();    /* Peripheral + application init */
    MasterApp_Run();     /* Never returns */
    return 0;
}
