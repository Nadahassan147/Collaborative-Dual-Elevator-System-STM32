/*
 * MasterApp.c  –  Elevator A (Master) + Dispatcher
 *
 * Responsibilities:
 *   1. Own Elevator A FSM
 *   2. Receive hallway floor calls; run the mandated Task Allocation Algorithm
 *   3. Poll Slave every 50 ms via SPI (full-duplex 8-byte frame)
 *   4. Dispatch floor targets to Slave via SPI txPkt.targetFloor
 *   5. Handle comm fault: if SPI NOK, Master takes all calls, Slave = emergency mode
 *   6. UART telemetry every 500 ms
 */

#include "MasterApp.h"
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

/* -----------------------------------------------------------------------
 * GPIO pin assignments (Master board)
 * ----------------------------------------------------------------------- */
/* Cabin buttons A: PC0-PC3 */
/* Emergency A    : PC4 */
/* Floor sensors A: PC5-PC8 */
/* Hallway calls  : PB8(U1) PB9(D2) PB10(U2) PB11(D3) PB12(U3) PB13(D4) */
/* Motor A PWM    : PA0 → TIM2 CH1 AF1 */

/* -----------------------------------------------------------------------
 * Volatile ISR-shared variables
 * ----------------------------------------------------------------------- */
static volatile uint8 g_cabin_req_A[NUM_FLOORS + 1];     /* 1..4 */
static volatile uint8 g_floor_sensor_A[NUM_FLOORS + 1];  /* 1..4 */
static volatile uint8 g_emergency_A  = 0;
static volatile uint8 g_hall_call_up[NUM_FLOORS + 1];    /* floors 1-4 */
static volatile uint8 g_hall_call_dn[NUM_FLOORS + 1];    /* floors 1-4 */
static volatile uint8 g_sched_tick   = 0;
static volatile uint8 g_uart_tick    = 0;
static volatile uint8 g_doors_done_A = 0;

/* -----------------------------------------------------------------------
 * Elevator A state
 * ----------------------------------------------------------------------- */
static ElevatorState g_stateA     = ELEV_IDLE;
static uint8         g_curFloorA  = 1;
static uint8         g_tgtFloorA  = 0;
static Direction     g_dirA       = DIR_IDLE;
static uint8         g_queueA[NUM_FLOORS + 1];

/* -----------------------------------------------------------------------
 * Slave (Elevator B) last known state (from SPI)
 * ----------------------------------------------------------------------- */
static ElevatorInfo  g_elevB = {
    .state        = ELEV_IDLE,
    .currentFloor = 1,
    .targetFloor  = 0,
    .direction    = DIR_IDLE,
    .emergency    = 0,
    .commOk       = 0
};

/* Pending dispatch for Slave (set by dispatcher, sent next SPI cycle) */
static volatile uint8 g_slave_dispatch_floor = 0;  /* 0 = none pending */
static uint8          g_comm_fault = 0;             /* 1 = SPI fault */

/* -----------------------------------------------------------------------
 * ISR callbacks
 * ----------------------------------------------------------------------- */
void MasterApp_CabinButtonISR(uint8 floor) {
    if (floor >= 1 && floor <= NUM_FLOORS) {
        g_cabin_req_A[floor] = 1;
        g_queueA[floor]      = 1;
    }
}
static void CabinBtn1_A(void) { MasterApp_CabinButtonISR(1); }
static void CabinBtn2_A(void) { MasterApp_CabinButtonISR(2); }
static void CabinBtn3_A(void) { MasterApp_CabinButtonISR(3); }
static void CabinBtn4_A(void) { MasterApp_CabinButtonISR(4); }

void MasterApp_EmergencyISR(void) {
    g_emergency_A = 1;
}

void MasterApp_FloorSensorISR(uint8 floor) {
    if (floor >= 1 && floor <= NUM_FLOORS) {
        g_floor_sensor_A[floor] = 1;
        g_curFloorA = floor;
    }
}
static void Sensor1_A(void) { MasterApp_FloorSensorISR(1); }
static void Sensor2_A(void) { MasterApp_FloorSensorISR(2); }
static void Sensor3_A(void) { MasterApp_FloorSensorISR(3); }
static void Sensor4_A(void) { MasterApp_FloorSensorISR(4); }

/* Hallway calls: U1 D2 U2 D3 U3 D4 */
void MasterApp_HallCallISR(uint8 floor, uint8 direction) {
    if (floor >= 1 && floor <= NUM_FLOORS) {
        if (direction == CALL_UP) g_hall_call_up[floor] = 1;
        else                      g_hall_call_dn[floor] = 1;
    }
}
static void HallU1(void) { MasterApp_HallCallISR(1, CALL_UP); }
static void HallD2(void) { MasterApp_HallCallISR(2, CALL_DOWN); }
static void HallU2(void) { MasterApp_HallCallISR(2, CALL_UP); }
static void HallD3(void) { MasterApp_HallCallISR(3, CALL_DOWN); }
static void HallU3(void) { MasterApp_HallCallISR(3, CALL_UP); }
static void HallD4(void) { MasterApp_HallCallISR(4, CALL_DOWN); }

/* -----------------------------------------------------------------------
 * Timer callbacks
 * ----------------------------------------------------------------------- */
static void MasterApp_SchedTimerCb(void) {
    g_sched_tick = 1;
    Timer_DelayMsAsync(TIM_SCHEDULER, SPI_POLL_PERIOD_MS, MasterApp_SchedTimerCb);
}
static void MasterApp_UartTimerCb(void) {
    g_uart_tick = 1;
    Timer_DelayMsAsync(TIM_UART, UART_PERIOD_MS, MasterApp_UartTimerCb);
}
static void MasterApp_DoorsTimerCb_A(void) {
    g_doors_done_A = 1;
}

/* -----------------------------------------------------------------------
 * Hardware init
 * ----------------------------------------------------------------------- */
static void MasterApp_InitHardware(void) {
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

    /* Cabin buttons A (PC0-PC3) */
    Gpio_Init(GPIO_C, 0, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 1, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 2, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 3, GPIO_INPUT, GPIO_PULL_UP);
    Exti_Init(EXTI_LINE_0, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn1_A);
    Exti_Init(EXTI_LINE_1, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn2_A);
    Exti_Init(EXTI_LINE_2, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn3_A);
    Exti_Init(EXTI_LINE_3, EXTI_PORT_C, EXTI_EDGE_FALLING, CabinBtn4_A);
    Exti_SetPriority(EXTI_LINE_0, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_1, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_2, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_3, EXTI_PRIORITY_2);
    Exti_Enable(EXTI_LINE_0);
    Exti_Enable(EXTI_LINE_1);
    Exti_Enable(EXTI_LINE_2);
    Exti_Enable(EXTI_LINE_3);

    /* Emergency A (PC4) – highest NVIC priority */
    Gpio_Init(GPIO_C, 4, GPIO_INPUT, GPIO_PULL_UP);
    Exti_Init(EXTI_LINE_4, EXTI_PORT_C, EXTI_EDGE_FALLING, MasterApp_EmergencyISR);
    Exti_SetPriority(EXTI_LINE_4, EXTI_PRIORITY_0);
    Exti_Enable(EXTI_LINE_4);

    /* Floor sensors A (PC5-PC8) */
    Gpio_Init(GPIO_C, 5, GPIO_INPUT, GPIO_PULL_DOWN);
    Gpio_Init(GPIO_C, 6, GPIO_INPUT, GPIO_PULL_DOWN);
    Gpio_Init(GPIO_C, 7, GPIO_INPUT, GPIO_PULL_DOWN);
    Gpio_Init(GPIO_C, 8, GPIO_INPUT, GPIO_PULL_DOWN);
    Exti_Init(EXTI_LINE_5, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor1_A);
    Exti_Init(EXTI_LINE_6, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor2_A);
    Exti_Init(EXTI_LINE_7, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor3_A);
    Exti_Init(EXTI_LINE_8, EXTI_PORT_C, EXTI_EDGE_RISING, Sensor4_A);
    Exti_SetPriority(EXTI_LINE_5, EXTI_PRIORITY_1);
    Exti_SetPriority(EXTI_LINE_6, EXTI_PRIORITY_1);
    Exti_SetPriority(EXTI_LINE_7, EXTI_PRIORITY_1);
    Exti_SetPriority(EXTI_LINE_8, EXTI_PRIORITY_1);
    Exti_Enable(EXTI_LINE_5);
    Exti_Enable(EXTI_LINE_6);
    Exti_Enable(EXTI_LINE_7);
    Exti_Enable(EXTI_LINE_8);

    /* Hallway calls (PB8-PB13) */
    /* Hallway calls (PE9-PE14) */
    for (uint8 pin = 9; pin <= 14; pin++) {
        Gpio_Init(GPIO_E, pin, GPIO_INPUT, GPIO_PULL_UP);
    }
    Exti_Init(EXTI_LINE_9,  EXTI_PORT_E, EXTI_EDGE_FALLING, HallU1);
    Exti_Init(EXTI_LINE_10, EXTI_PORT_E, EXTI_EDGE_FALLING, HallD2);
    Exti_Init(EXTI_LINE_11, EXTI_PORT_E, EXTI_EDGE_FALLING, HallU2);
    Exti_Init(EXTI_LINE_12, EXTI_PORT_E, EXTI_EDGE_FALLING, HallD3);
    Exti_Init(EXTI_LINE_13, EXTI_PORT_E, EXTI_EDGE_FALLING, HallU3);
    Exti_Init(EXTI_LINE_14, EXTI_PORT_E, EXTI_EDGE_FALLING, HallD4);

    Exti_SetPriority(EXTI_LINE_9, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_10, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_11, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_12, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_13, EXTI_PRIORITY_2);
    Exti_SetPriority(EXTI_LINE_14, EXTI_PRIORITY_2);
    Exti_Enable(EXTI_LINE_9);
    Exti_Enable(EXTI_LINE_10);
    Exti_Enable(EXTI_LINE_11);
    Exti_Enable(EXTI_LINE_12);
    Exti_Enable(EXTI_LINE_13);
    Exti_Enable(EXTI_LINE_14);


    /* Motor A PWM: PA0 → TIM2 CH1 AF1 */
    Gpio_Init(GPIO_A, 0, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_A, 0, GPIO_AF1);
    Pwm_Init(TIMER2, PWM_CHANNEL_1, PWM_PSC, PWM_ARR);
    Pwm_SetDutyPercent(TIMER2, PWM_CHANNEL_1, PWM_DUTY_STOP);
    Pwm_Start(TIMER2, PWM_CHANNEL_1);

    /* UART */
    Usart1_Init();

    /* SPI Master */
    Spi1_Init(SPI_MASTER, SPI_IDLE_LOW, SPI_SAMPLE_FIRST_TRANSITION);

    /* Timers */
    Timer_Init(TIM_SCHEDULER, SCHED_PSC, SCHED_ARR);
    Timer_Init(TIM_UART,      UART_PSC,  UART_ARR);
    Timer_Init(TIM_DOORS,     DOORS_PSC, DOORS_ARR);

    Timer_DelayMsAsync(TIM_SCHEDULER, SPI_POLL_PERIOD_MS, MasterApp_SchedTimerCb);
    Timer_DelayMsAsync(TIM_UART,      UART_PERIOD_MS,     MasterApp_UartTimerCb);
}

/* -----------------------------------------------------------------------
 * Task Allocation Algorithm  (mandated by spec)
 *
 * Scores an elevator for a hallway call (floor, dir).
 * Lower score = better candidate.
 * Returns 'A' or 'B'.
 * ----------------------------------------------------------------------- */
static char Dispatcher_PickElevator(uint8 callFloor, CallDirection callDir) {
    /* ── Comm fault: Master takes all ─────────────────────────────── */
    if (g_comm_fault || !g_elevB.commOk) return 'A';

    /* ── Immediate: elevator already at floor and IDLE ──────────────── */
    uint8 aAtFloor = (g_stateA == ELEV_IDLE && g_curFloorA == callFloor);
    uint8 bAtFloor = (g_elevB.state == ELEV_IDLE && g_elevB.currentFloor == callFloor);
    if (aAtFloor && !bAtFloor) return 'A';
    if (bAtFloor && !aAtFloor) return 'B';
    if (aAtFloor && bAtFloor) {
        /* Both at floor – pick whichever has no target */
        return (g_tgtFloorA == 0) ? 'A' : 'B';
    }

    /* ── Perfect match: moving toward call in same direction ─────────── */
    uint8 aPerfect = 0, bPerfect = 0;
    if (g_stateA == ELEV_MOVING_UP && callDir == CALL_UP
            && callFloor > g_curFloorA)   aPerfect = 1;
    if (g_stateA == ELEV_MOVING_DOWN && callDir == CALL_DOWN
            && callFloor < g_curFloorA)   aPerfect = 1;

    if (g_elevB.direction == DIR_UP && callDir == CALL_UP
            && callFloor > g_elevB.currentFloor)   bPerfect = 1;
    if (g_elevB.direction == DIR_DOWN && callDir == CALL_DOWN
            && callFloor < g_elevB.currentFloor)   bPerfect = 1;

    if (aPerfect && !bPerfect) return 'A';
    if (bPerfect && !aPerfect) return 'B';

    /* ── Passed match: moving in same direction but already passed ──── */
    /* (lower priority than perfect – handled by distance fallthrough) */

    /* ── Opposite direction: do NOT assign until elevator finishes ─── */
    uint8 aOpposite = 0, bOpposite = 0;
    if (g_stateA == ELEV_MOVING_UP && callDir == CALL_DOWN)   aOpposite = 1;
    if (g_stateA == ELEV_MOVING_DOWN && callDir == CALL_UP)   aOpposite = 1;
    if (g_elevB.direction == DIR_UP && callDir == CALL_DOWN)   bOpposite = 1;
    if (g_elevB.direction == DIR_DOWN && callDir == CALL_UP)   bOpposite = 1;

    /* If only one is going opposite, prefer the other */
    if (aOpposite && !bOpposite) return 'B';
    if (bOpposite && !aOpposite) return 'A';

    /* ── Idle: assign to nearest IDLE elevator ──────────────────────── */
    uint8 aIdle = (g_stateA == ELEV_IDLE);
    uint8 bIdle = (g_elevB.state == ELEV_IDLE);
    if (aIdle || bIdle) {
        uint8 distA = (callFloor > g_curFloorA) ?
                      (callFloor - g_curFloorA) : (g_curFloorA - callFloor);
        uint8 distB = (callFloor > g_elevB.currentFloor) ?
                      (callFloor - g_elevB.currentFloor) :
                      (g_elevB.currentFloor - callFloor);
        if (aIdle && bIdle) return (distA <= distB) ? 'A' : 'B';
        if (aIdle)          return 'A';
        if (bIdle)          return 'B';
    }

    /* ── Fallback: nearest elevator (any state) ─────────────────────── */
    uint8 distA = (callFloor > g_curFloorA) ?
                  (callFloor - g_curFloorA) : (g_curFloorA - callFloor);
    uint8 distB = (callFloor > g_elevB.currentFloor) ?
                  (callFloor - g_elevB.currentFloor) :
                  (g_elevB.currentFloor - callFloor);
    return (distA <= distB) ? 'A' : 'B';
}

/* -----------------------------------------------------------------------
 * Process all pending hallway calls through the dispatcher
 * ----------------------------------------------------------------------- */
static void MasterApp_Dispatch(void) {
    for (uint8 f = 1; f <= NUM_FLOORS; f++) {
        if (g_hall_call_up[f]) {
            char winner = Dispatcher_PickElevator(f, CALL_UP);
            if (winner == 'A') {
                uint32 s = Enter_Critical();
                g_queueA[f]       = 1;
                g_hall_call_up[f] = 0;
                Exit_Critical(s);
            } else {
                /* Dispatch to B via next SPI packet */
                uint32 s = Enter_Critical();
                g_slave_dispatch_floor = f;
                g_hall_call_up[f]      = 0;
                Exit_Critical(s);
            }
        }
        if (g_hall_call_dn[f]) {
            char winner = Dispatcher_PickElevator(f, CALL_DOWN);
            if (winner == 'A') {
                uint32 s = Enter_Critical();
                g_queueA[f]       = 1;
                g_hall_call_dn[f] = 0;
                Exit_Critical(s);
            } else {
                uint32 s = Enter_Critical();
                g_slave_dispatch_floor = f;
                g_hall_call_dn[f]      = 0;
                Exit_Critical(s);
            }
        }
    }
}

/* -----------------------------------------------------------------------
 * SPI exchange: Master polls Slave, sends dispatch
 * ----------------------------------------------------------------------- */
static void MasterApp_SpiExchange(void) {
    /* Build TX packet for Slave */
    SpiPacket txPkt, rxPkt;
    uint32 s = Enter_Critical();
    uint8 dispatch = g_slave_dispatch_floor;
    g_slave_dispatch_floor = 0;
    Exit_Critical(s);

    Spi_BuildPacket(&txPkt,
                    (uint8)g_stateA,
                    g_curFloorA,
                    dispatch,          /* targetFloor = dispatch for B */
                    (uint8)g_dirA,
                    g_emergency_A);

    uint8 result = Spi_MasterExchange(&txPkt, &rxPkt);

    if (result == SPI_OK) {
        g_comm_fault        = 0;
        g_elevB.commOk      = 1;
        g_elevB.state       = (ElevatorState)rxPkt.state;
        g_elevB.currentFloor= rxPkt.currentFloor;
        g_elevB.targetFloor = rxPkt.targetFloor;
        g_elevB.direction   = (Direction)rxPkt.direction;
        g_elevB.emergency   = rxPkt.emergency;
    } else {
        g_comm_fault   = 1;
        g_elevB.commOk = 0;
        /* Put the dispatch back so Master handles it */
        if (dispatch > 0) {
            uint32 s2 = Enter_Critical();
            g_queueA[dispatch] = 1;
            Exit_Critical(s2);
        }
    }
}

/* -----------------------------------------------------------------------
 * Elevator A FSM
 * ----------------------------------------------------------------------- */
static uint8 MasterApp_PickNextFloor_A(void) {
    if (g_dirA == DIR_UP) {
        for (uint8 f = g_curFloorA + 1; f <= NUM_FLOORS; f++)
            if (g_queueA[f]) return f;
        for (uint8 f = g_curFloorA - 1; f >= 1; f--)
            if (g_queueA[f]) return f;
    } else if (g_dirA == DIR_DOWN) {
        for (uint8 f = g_curFloorA - 1; f >= 1; f--)
            if (g_queueA[f]) return f;
        for (uint8 f = g_curFloorA + 1; f <= NUM_FLOORS; f++)
            if (g_queueA[f]) return f;
    } else {
        uint8 nearest = 0, minDist = 255;
        for (uint8 f = 1; f <= NUM_FLOORS; f++) {
            if (g_queueA[f]) {
                uint8 d = (f > g_curFloorA) ? (f - g_curFloorA) : (g_curFloorA - f);
                if (d < minDist) { minDist = d; nearest = f; }
            }
        }
        return nearest;
    }
    return 0;
}

static void MasterApp_SetMotorPwm_A(uint8 duty) {
    Pwm_SetDutyPercent(TIMER2, PWM_CHANNEL_1, duty);
}

static void MasterApp_ProcessFSM_A(void) {
    if (g_emergency_A) {
        g_stateA  = ELEV_EMERGENCY;
        g_dirA    = DIR_IDLE;
        MasterApp_SetMotorPwm_A(PWM_DUTY_STOP);
        for (uint8 f = 1; f <= NUM_FLOORS; f++) g_queueA[f] = 0;
        return;
    }

    switch (g_stateA) {
        case ELEV_IDLE: {
            MasterApp_SetMotorPwm_A(PWM_DUTY_STOP);
            uint8 next = MasterApp_PickNextFloor_A();
            if (next == 0) break;
            g_tgtFloorA = next;
            if (next > g_curFloorA) {
                g_stateA = ELEV_MOVING_UP;
                g_dirA   = DIR_UP;
                MasterApp_SetMotorPwm_A(PWM_DUTY_FULL);
            } else if (next < g_curFloorA) {
                g_stateA = ELEV_MOVING_DOWN;
                g_dirA   = DIR_DOWN;
                MasterApp_SetMotorPwm_A(PWM_DUTY_FULL);
            } else {
                g_queueA[next]  = 0;
                g_stateA        = ELEV_DOORS_OPEN;
                g_doors_done_A  = 0;
                Timer_DelayMsAsync(TIM_DOORS, DOORS_OPEN_TIME_MS,
                                   MasterApp_DoorsTimerCb_A);
            }
            break;
        }

        case ELEV_MOVING_UP:
        case ELEV_MOVING_DOWN: {
            if (g_floor_sensor_A[g_tgtFloorA]) {
                uint32 s = Enter_Critical();
                g_floor_sensor_A[g_tgtFloorA] = 0;
                g_queueA[g_tgtFloorA]          = 0;
                g_cabin_req_A[g_tgtFloorA]     = 0;
                Exit_Critical(s);
                MasterApp_SetMotorPwm_A(PWM_DUTY_SLOW);
                MasterApp_SetMotorPwm_A(PWM_DUTY_STOP);
                g_stateA       = ELEV_DOORS_OPEN;
                g_doors_done_A = 0;
                Timer_DelayMsAsync(TIM_DOORS, DOORS_OPEN_TIME_MS,
                                   MasterApp_DoorsTimerCb_A);
            }
            break;
        }

        case ELEV_DOORS_OPEN: {
            if (g_doors_done_A) {
                g_doors_done_A = 0;
                g_stateA       = ELEV_IDLE;
                g_dirA         = DIR_IDLE;
            }
            break;
        }

        case ELEV_EMERGENCY:
            break;

        default:
            g_stateA = ELEV_IDLE;
            break;
    }
}

/* -----------------------------------------------------------------------
 * UART telemetry
 * ----------------------------------------------------------------------- */
static void MasterApp_SendTelemetry(void) {
    static const char *sn[] = {
        "IDLE", "MOVING_UP", "MOVING_DOWN", "DOORS_OPEN", "EMERGENCY"
    };
    uint8 si = ((uint8)g_stateA < 5) ? (uint8)g_stateA : 4;
    uint8 bsi= (g_elevB.state < 5)   ? (uint8)g_elevB.state : 4;

    Usart1_TransmitString("[MASTER-A] State=");
    Usart1_TransmitString(sn[si]);
    Usart1_TransmitString(" Floor=");
    Usart1_TransmitByte('0' + g_curFloorA);
    Usart1_TransmitString(" Tgt=");
    Usart1_TransmitByte('0' + g_tgtFloorA);
    if (g_emergency_A) Usart1_TransmitString(" EMERGENCY!");
    Usart1_TransmitString("\r\n");

    Usart1_TransmitString("[SLAVE-B]  State=");
    Usart1_TransmitString(sn[bsi]);
    Usart1_TransmitString(" Floor=");
    Usart1_TransmitByte('0' + g_elevB.currentFloor);
    Usart1_TransmitString(g_comm_fault ? " COMM_FAULT!\r\n" : "\r\n");
}

/* -----------------------------------------------------------------------
 * Public API
 * ----------------------------------------------------------------------- */
void MasterApp_Init(void) {
    MasterApp_InitHardware();
    Usart1_TransmitString("Master: Elevator A + Dispatcher initialised\r\n");
}

void MasterApp_Run(void) {
    while (1) {
        if (g_sched_tick) {
            uint32 s = Enter_Critical();
            g_sched_tick = 0;
            Exit_Critical(s);

            MasterApp_Dispatch();      /* hallway calls → A or B */
            MasterApp_SpiExchange();   /* sync with Slave         */
            MasterApp_ProcessFSM_A();  /* Elevator A state machine */
        }

        if (g_uart_tick) {
            uint32 s = Enter_Critical();
            g_uart_tick = 0;
            Exit_Critical(s);

            MasterApp_SendTelemetry();
        }
    }
}
