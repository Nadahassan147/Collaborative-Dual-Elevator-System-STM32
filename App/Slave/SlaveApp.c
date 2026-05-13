/*
 * SlaveApp.c  –  Elevator B (Slave) application
 *
 * Responsibilities:
 *   1. Maintain own elevator FSM (IDLE → MOVING_UP/DOWN → DOORS_OPEN → IDLE)
 *   2. Accept dispatched floor targets from Master via SPI
 *   3. Pre-load SPI TX register with current status before every Master poll
 *   4. Handle cabin floor buttons, floor sensors, emergency stop via EXTI
 *   5. Drive PWM motor LED (0%=stop, 20%=slow, 100%=full speed)
 *   6. Send UART telemetry every 500 ms (polled – the only place polling allowed)
 */

#include "SlaveApp.h"
#include "Elevator_Types.h"
#include "Critical.h"
#include "Spi.h"
#include "Usart.h"
#include "Pwm.h"
#include "Timer.h"
#include "Exti.h"
#include "Gpio.h"
#include "Rcc.h"
#include "Nvic.h"
#include "Std_Types.h"
#include <string.h>

/* -----------------------------------------------------------------------
 * Slave GPIO pins
 * ----------------------------------------------------------------------- */
#define CABIN_BTN_PORT      GPIO_C
#define CABIN_BTN_BASE_PIN  0          /* pins 0-3 = floors 1-4 */
#define EMERG_PORT          GPIO_C
#define EMERG_PIN           4
#define SENSOR_PORT         GPIO_C
#define SENSOR_BASE_PIN     5          /* pins 5-8 = floors 1-4 */
#define MOTOR_LED_PORT      GPIO_B
#define MOTOR_LED_PIN       6          /* TIM4 CH1 AF2 */
#define UART_TX_PORT        GPIO_A
#define UART_TX_PIN         9

/* -----------------------------------------------------------------------
 * Volatile shared state (ISR ↔ main)
 * ----------------------------------------------------------------------- */
static volatile uint8 g_cabin_request[NUM_FLOORS + 1]; /* index 1..4 */
static volatile uint8 g_emergency = 0;
static volatile uint8 g_floor_sensor[NUM_FLOORS + 1];  /* index 1..4; 1 = at floor */
static volatile uint8 g_sched_tick = 0;                /* set by timer ISR */
static volatile uint8 g_uart_tick  = 0;                /* set by timer ISR */
static volatile uint8 g_doors_done = 0;                /* set by door timer ISR */

/* -----------------------------------------------------------------------
 * Elevator state
 * ----------------------------------------------------------------------- */
static ElevatorState g_state       = ELEV_IDLE;
static uint8         g_cur_floor   = 1;
static uint8         g_tgt_floor   = 0;   /* 0 = none */
static Direction     g_direction   = DIR_IDLE;

/* Request queue: floors to visit (can be added by SPI or cabin buttons) */
static uint8 g_queue[NUM_FLOORS + 1];     /* g_queue[f] = 1 if floor f requested */

/* -----------------------------------------------------------------------
 * Forward declarations
 * ----------------------------------------------------------------------- */
static void SlaveApp_InitHardware(void);
static void SlaveApp_ProcessFSM(void);
static void SlaveApp_ProcessSpi(void);
static void SlaveApp_SendTelemetry(void);
static void SlaveApp_SetMotorPwm(uint8 dutyPercent);
static uint8 SlaveApp_PickNextFloor(void);
static void SlaveApp_DoorsTimerCb(void);
static void SlaveApp_SchedTimerCb(void);
static void SlaveApp_UartTimerCb(void);

/* -----------------------------------------------------------------------
 * ISR callbacks (registered with Exti driver)
 * ----------------------------------------------------------------------- */
void SlaveApp_CabinButtonISR(uint8 floor) {
    if (floor >= 1 && floor <= NUM_FLOORS) {
        g_cabin_request[floor] = 1;
        g_queue[floor]         = 1;
    }
}
static void CabinBtn1(void) { SlaveApp_CabinButtonISR(1); }
static void CabinBtn2(void) { SlaveApp_CabinButtonISR(2); }
static void CabinBtn3(void) { SlaveApp_CabinButtonISR(3); }
static void CabinBtn4(void) { SlaveApp_CabinButtonISR(4); }

void SlaveApp_EmergencyISR(void) {
    g_emergency = 1;
}

void SlaveApp_FloorSensorISR(uint8 floor) {
    if (floor >= 1 && floor <= NUM_FLOORS) {
        g_floor_sensor[floor] = 1;
        g_cur_floor = floor;
    }
}
static void Sensor1(void) { SlaveApp_FloorSensorISR(1); }
static void Sensor2(void) { SlaveApp_FloorSensorISR(2); }
static void Sensor3(void) { SlaveApp_FloorSensorISR(3); }
static void Sensor4(void) { SlaveApp_FloorSensorISR(4); }

/* -----------------------------------------------------------------------
 * Timer callbacks (non-blocking)
 * ----------------------------------------------------------------------- */
static void SlaveApp_SchedTimerCb(void) {
    g_sched_tick = 1;
    /* Re-arm timer (async, one-shot per call) */
    Timer_DelayMsAsync(TIM_SCHEDULER, SPI_POLL_PERIOD_MS, SlaveApp_SchedTimerCb);
}

static void SlaveApp_UartTimerCb(void) {
    g_uart_tick = 1;
    Timer_DelayMsAsync(TIM_UART, UART_PERIOD_MS, SlaveApp_UartTimerCb);
}

static void SlaveApp_DoorsTimerCb(void) {
    g_doors_done = 1;
}

/* -----------------------------------------------------------------------
 * Hardware init
 * ----------------------------------------------------------------------- */
static void SlaveApp_InitHardware(void) {
    /* Clocks */
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_GPIOB);
    Rcc_Enable(RCC_GPIOC);
    Rcc_Enable(RCC_TIM2);
    Rcc_Enable(RCC_TIM3);
    Rcc_Enable(RCC_TIM4);
    Rcc_Enable(RCC_TIM5);
    Rcc_Enable(RCC_USART1);
    Rcc_Enable(RCC_SPI1);
    Rcc_Enable(RCC_SYSCFG);

    /* Cabin floor buttons: PC0-PC3, falling edge, pull-up */
    Gpio_Init(GPIO_C, 0, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 1, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 2, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 3, GPIO_INPUT, GPIO_PULL_UP);
    Exti_Init(EXTI_LINE_0, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn1);
    Exti_Init(EXTI_LINE_1, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn2);
    Exti_Init(EXTI_LINE_2, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn3);
    Exti_Init(EXTI_LINE_3, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn4);
    Exti_SetPriority(EXTI_LINE_0, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_1, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_2, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_3, EXTI_PRIORITY_2);
    Exti_Enable(EXTI_LINE_0);
    Exti_Enable(EXTI_LINE_1);
    Exti_Enable(EXTI_LINE_2);
    Exti_Enable(EXTI_LINE_3);

    /* Emergency stop: PC4, highest priority */
    Gpio_Init(GPIO_C, 4, GPIO_INPUT, GPIO_PULL_UP);
    Exti_Init(EXTI_LINE_4, EXTI_PORT_C, EXTI_EDGE_FALLING, SlaveApp_EmergencyISR);
    Exti_SetPriority(EXTI_LINE_4, EXTI_PRIORITY_0);  /* Highest */
    Exti_Enable(EXTI_LINE_4);

    /* Floor sensors: PC5-PC8, rising edge (sensor activates on arrival) */
    Gpio_Init(GPIO_C, 5, GPIO_INPUT, GPIO_PULL_DOWN);
    Gpio_Init(GPIO_C, 6, GPIO_INPUT, GPIO_PULL_DOWN);
    Gpio_Init(GPIO_C, 7, GPIO_INPUT, GPIO_PULL_DOWN);
    Gpio_Init(GPIO_C, 8, GPIO_INPUT, GPIO_PULL_DOWN);
    Exti_Init(EXTI_LINE_5, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor1);
    Exti_Init(EXTI_LINE_6, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor2);
    Exti_Init(EXTI_LINE_7, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor3);
    Exti_Init(EXTI_LINE_8, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor4);
    Exti_SetPriority(EXTI_LINE_5, EXTI_PRIORITY_1);
    Exti_SetPriority(EXTI_LINE_6, EXTI_PRIORITY_1);
    Exti_SetPriority(EXTI_LINE_7, EXTI_PRIORITY_1);
    Exti_SetPriority(EXTI_LINE_8, EXTI_PRIORITY_1);
    Exti_Enable(EXTI_LINE_5);
    Exti_Enable(EXTI_LINE_6);
    Exti_Enable(EXTI_LINE_7);
    Exti_Enable(EXTI_LINE_8);

    /* Motor PWM: PB6 → TIM4 CH1 AF2 */
    Gpio_Init(GPIO_B, 6, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_B, 6, GPIO_AF2);
    Pwm_Init(TIMER4, PWM_CHANNEL_1, PWM_PSC, PWM_ARR);
    Pwm_SetDutyPercent(TIMER4, PWM_CHANNEL_1, PWM_DUTY_STOP);
    Pwm_Start(TIMER4, PWM_CHANNEL_1);

    /* UART */
    Usart1_Init();

    /* SPI as Slave */
    Spi1_Init(SPI_SLAVE, SPI_IDLE_LOW, SPI_SAMPLE_FIRST_TRANSITION);

    /* Timers (non-blocking) */
    Timer_Init(TIM_SCHEDULER, SCHED_PSC, SCHED_ARR);
    Timer_Init(TIM_UART,      UART_PSC,  UART_ARR);
    Timer_Init(TIM_DOORS,     DOORS_PSC, DOORS_ARR);

    /* Kick off recurring timers */
    Timer_DelayMsAsync(TIM_SCHEDULER, SPI_POLL_PERIOD_MS, SlaveApp_SchedTimerCb);
    Timer_DelayMsAsync(TIM_UART,      UART_PERIOD_MS,     SlaveApp_UartTimerCb);
}

/* -----------------------------------------------------------------------
 * SlaveApp_Init
 * ----------------------------------------------------------------------- */
void SlaveApp_Init(void) {
    SlaveApp_InitHardware();

    /* Pre-load the initial SPI TX packet (IDLE @ floor 1) */
    SpiPacket initPkt;
    Spi_BuildPacket(&initPkt, ELEV_IDLE, g_cur_floor, 0, DIR_IDLE, 0);
    Spi_SlavePreload(&initPkt);

    Usart1_TransmitString("Slave: Elevator B initialised\r\n");
}

/* -----------------------------------------------------------------------
 * Motor helper
 * ----------------------------------------------------------------------- */
static void SlaveApp_SetMotorPwm(uint8 dutyPercent) {
    Pwm_SetDutyPercent(TIMER4, PWM_CHANNEL_1, dutyPercent);
}

/* -----------------------------------------------------------------------
 * Pick next floor from queue based on current direction (SCAN algorithm)
 * Returns 0 if queue is empty.
 * ----------------------------------------------------------------------- */
static uint8 SlaveApp_PickNextFloor(void) {
    /* Prefer continuing in current direction */
    if (g_direction == DIR_UP) {
        for (uint8 f = g_cur_floor + 1; f <= NUM_FLOORS; f++) {
            if (g_queue[f]) return f;
        }
        /* No more above – reverse */
        for (uint8 f = g_cur_floor - 1; f >= 1; f--) {
            if (g_queue[f]) return f;
        }
    } else if (g_direction == DIR_DOWN) {
        for (uint8 f = g_cur_floor - 1; f >= 1; f--) {
            if (g_queue[f]) return f;
        }
        for (uint8 f = g_cur_floor + 1; f <= NUM_FLOORS; f++) {
            if (g_queue[f]) return f;
        }
    } else {
        /* IDLE – find nearest */
        uint8 nearest = 0;
        uint8 minDist = 255;
        for (uint8 f = 1; f <= NUM_FLOORS; f++) {
            if (g_queue[f]) {
                uint8 d = (f > g_cur_floor) ? (f - g_cur_floor) : (g_cur_floor - f);
                if (d < minDist) { minDist = d; nearest = f; }
            }
        }
        return nearest;
    }
    return 0;
}

/* -----------------------------------------------------------------------
 * FSM
 * ----------------------------------------------------------------------- */
static void SlaveApp_ProcessFSM(void) {
    /* Emergency overrides everything */
    if (g_emergency) {
        g_state     = ELEV_EMERGENCY;
        g_direction = DIR_IDLE;
        SlaveApp_SetMotorPwm(PWM_DUTY_STOP);
        /* Clear all queues */
        for (uint8 f = 1; f <= NUM_FLOORS; f++) g_queue[f] = 0;
        return;
    }

    switch (g_state) {
        /* ─────────────────────────────────────────────────────────────── */
        case ELEV_IDLE: {
            SlaveApp_SetMotorPwm(PWM_DUTY_STOP);
            uint8 next = SlaveApp_PickNextFloor();
            if (next == 0) break;  /* nothing to do */

            g_tgt_floor = next;
            if (next > g_cur_floor) {
                g_state     = ELEV_MOVING_UP;
                g_direction = DIR_UP;
                SlaveApp_SetMotorPwm(PWM_DUTY_FULL);
            } else if (next < g_cur_floor) {
                g_state     = ELEV_MOVING_DOWN;
                g_direction = DIR_DOWN;
                SlaveApp_SetMotorPwm(PWM_DUTY_FULL);
            } else {
                /* Already at target floor */
                g_queue[next] = 0;
                g_state       = ELEV_DOORS_OPEN;
                g_doors_done  = 0;
                Timer_DelayMsAsync(TIM_DOORS, DOORS_OPEN_TIME_MS, SlaveApp_DoorsTimerCb);
            }
            break;
        }

        /* ─────────────────────────────────────────────────────────────── */
        case ELEV_MOVING_UP:
        case ELEV_MOVING_DOWN: {
            /* Check if we've reached the target floor */
            if (g_floor_sensor[g_tgt_floor]) {
                uint32 saved = Enter_Critical();
                g_floor_sensor[g_tgt_floor] = 0;
                g_queue[g_tgt_floor]        = 0;
                g_cabin_request[g_tgt_floor]= 0;
                Exit_Critical(saved);

                SlaveApp_SetMotorPwm(PWM_DUTY_SLOW); /* slow down then stop */
                /* Brief deceleration – then stop */
                SlaveApp_SetMotorPwm(PWM_DUTY_STOP);

                g_state      = ELEV_DOORS_OPEN;
                g_doors_done = 0;
                Timer_DelayMsAsync(TIM_DOORS, DOORS_OPEN_TIME_MS, SlaveApp_DoorsTimerCb);
            }
            break;
        }

        /* ─────────────────────────────────────────────────────────────── */
        case ELEV_DOORS_OPEN: {
            if (g_doors_done) {
                g_doors_done = 0;
                g_state      = ELEV_IDLE;
                g_direction  = DIR_IDLE;
            }
            break;
        }

        case ELEV_EMERGENCY:
            /* Remain here until reset */
            break;

        default:
            g_state = ELEV_IDLE;
            break;
    }
}

/* -----------------------------------------------------------------------
 * SPI: receive dispatch from Master, send back status
 * ----------------------------------------------------------------------- */
static void SlaveApp_ProcessSpi(void) {
    SpiPacket rxPkt;
    if (Spi_SlaveGetRx(&rxPkt) == SPI_OK) {
        /* Master sent us a target floor (stored in targetFloor field) */
        uint8 dispatched = rxPkt.targetFloor;
        if (dispatched >= 1 && dispatched <= NUM_FLOORS) {
            uint32 saved = Enter_Critical();
            g_queue[dispatched] = 1;
            Exit_Critical(saved);
        }
    }

    /* Always pre-load our current status for next Master poll */
    SpiPacket txPkt;
    Spi_BuildPacket(&txPkt,
                    (uint8)g_state,
                    g_cur_floor,
                    g_tgt_floor,
                    (uint8)g_direction,
                    g_emergency);
    Spi_SlavePreload(&txPkt);
}

/* -----------------------------------------------------------------------
 * UART telemetry (polled, every 500 ms)
 * ----------------------------------------------------------------------- */
static void SlaveApp_SendTelemetry(void) {
    char buf[80];
    static const char *state_names[] = {
        "IDLE", "MOVING_UP", "MOVING_DOWN", "DOORS_OPEN", "EMERGENCY"
    };

    /* Simple hand-rolled sprintf – no stdlib needed */
    uint8 si = (g_state < 5) ? (uint8)g_state : 4;

    Usart1_TransmitString("[SLAVE-B] State=");
    Usart1_TransmitString(state_names[si]);
    Usart1_TransmitString(" Floor=");
    Usart1_TransmitByte('0' + g_cur_floor);
    Usart1_TransmitString(" Tgt=");
    Usart1_TransmitByte('0' + g_tgt_floor);
    if (g_emergency) Usart1_TransmitString(" EMERGENCY!");
    Usart1_TransmitString("\r\n");
}

/* -----------------------------------------------------------------------
 * SlaveApp_SchedulerTick  (called from TIM2 ISR via callback)
 * ----------------------------------------------------------------------- */
void SlaveApp_SchedulerTick(void) {
    g_sched_tick = 1;
}

/* -----------------------------------------------------------------------
 * SlaveApp_Run  –  main application loop (never returns)
 * ----------------------------------------------------------------------- */
void SlaveApp_Run(void) {
    while (1) {
        /* 50 ms scheduler tick */
        if (g_sched_tick) {
            uint32 saved = Enter_Critical();
            g_sched_tick = 0;
            Exit_Critical(saved);

            SlaveApp_ProcessSpi();
            SlaveApp_ProcessFSM();
        }

        /* 500 ms UART tick */
        if (g_uart_tick) {
            uint32 saved = Enter_Critical();
            g_uart_tick = 0;
            Exit_Critical(saved);

            SlaveApp_SendTelemetry();
        }
    }
}
