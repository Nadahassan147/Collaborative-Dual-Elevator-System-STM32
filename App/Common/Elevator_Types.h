#ifndef ELEVATOR_TYPES_H
#define ELEVATOR_TYPES_H

#include "Std_Types.h"

/* -----------------------------------------------------------------------
 * Elevator FSM States
 * ----------------------------------------------------------------------- */
typedef enum {
    ELEV_IDLE        = 0,
    ELEV_MOVING_UP   = 1,
    ELEV_MOVING_DOWN = 2,
    ELEV_DOORS_OPEN  = 3,
    ELEV_EMERGENCY   = 4
} ElevatorState;

/* -----------------------------------------------------------------------
 * Direction type (matches SPI packet direction field)
 * ----------------------------------------------------------------------- */
typedef enum {
    DIR_IDLE = 0,
    DIR_UP   = 1,
    DIR_DOWN = 2
} Direction;

/* -----------------------------------------------------------------------
 * Hallway call descriptor
 * ----------------------------------------------------------------------- */
typedef enum {
    CALL_UP   = 0,
    CALL_DOWN = 1
} CallDirection;

typedef struct {
    uint8         floor;     /* 1-4 */
    CallDirection dir;
    uint8         active;    /* 1 = pending */
} HallCall;

/* -----------------------------------------------------------------------
 * Single elevator descriptor (used by Master Scheduleer)
 * ----------------------------------------------------------------------- */
typedef struct {
    ElevatorState state;
    uint8         currentFloor;  /* 1-4 */
    uint8         targetFloor;   /* 0 = none */
    Direction     direction;
    uint8         emergency;
    uint8         commOk;        /* 0 = SPI fault */
} ElevatorInfo;

/* -----------------------------------------------------------------------
 * System-wide constants
 * ----------------------------------------------------------------------- */
#define NUM_FLOORS          4U
#define DOORS_OPEN_TIME_MS  3000U   /* 3 s */
#define SPI_POLL_PERIOD_MS  50U     /* exchange every 50 ms */
#define UART_PERIOD_MS      500U    /* telemetry every 500 ms */
#define FLOOR_SENSOR_DEBOUNCE_MS 100U

/* PWM duty cycles for motor simulation */
#define PWM_DUTY_STOP   0U
#define PWM_DUTY_SLOW  20U
#define PWM_DUTY_FULL 100U

/* Timer IDs for this elevator */
#define TIM_SCHEDULER   TIMER2   /* 50 ms tick – SPI exchange + FSM */
#define TIM_UART        TIMER3   /* 500 ms tick – UART telemetry   */
#define TIM_DOORS       TIMER4   /* one-shot door open timer        */
#define TIM_BLOCKING    TIMER5   /* synchronous delays              */

/* PWM timer */
#define TIM_PWM         TIMER3
#define PWM_CH          PWM_CHANNEL_1

/*
 * STM32F401xE @ 16 MHz HSI
 * PSC=15999 → 1 kHz tick → ARR=49 → 50 ms period
 * PSC=15999 → 1 kHz tick → ARR=499 → 500 ms period
 * PSC=15999 → 1 kHz tick → ARR=2999 → 3 s period
 *
 * PWM: 10 kHz  → PSC=(16MHz/10kHz)-1=1599, ARR=999
 *   PSC=1599, ARR=999 → 10 kHz PWM
 */
#define SCHED_PSC       15999U
#define SCHED_ARR       49U     /* 50 ms */
#define UART_PSC        15999U
#define UART_ARR        499U    /* 500 ms */
#define DOORS_PSC       15999U
#define DOORS_ARR       2999U   /* 3 s */
#define PWM_PSC         1599U
#define PWM_ARR         999U    /* 10 kHz */

#endif /* ELEVATOR_TYPES_H */
