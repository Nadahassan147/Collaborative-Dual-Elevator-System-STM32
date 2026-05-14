#include "App.h"

#include "Rcc.h"
#include "Gpio.h"
#include "Exti.h"
#include "Nvic.h"
#include "Usart.h"
#include "Spi.h"
#include "Timer.h"
#include "Fsm.h"
#include "Ipc.h"
#include "Schedule.h"
#include "Telemetry.h"
#include "elevator.h"
#include "Critical.h"

/* =========================================================
 * Role flag — set once at startup by reading PC10
 * ========================================================= */
static volatile uint8 g_isMaster = 0U;

/* =========================================================
 * Shared elevator instance (both roles use this)
 * ========================================================= */
static Elevator_t g_elev;

/* =========================================================
 * Master-only: remote state snapshot updated each IPC tick
 * ========================================================= */
static RemoteState_t g_remote;

/* =========================================================
 * SPI packet buffers (Master)
 * ========================================================= */
static volatile uint8 g_spiTxBuf[SPI_PACKET_LEN];
static volatile uint8 g_spiRxBuf[SPI_PACKET_LEN];

/* =========================================================
 * CS pin helpers (Master only)
 * ========================================================= */
static void CS_Low(void)
{
    Gpio_WritePin(GPIO_A, 4, LOW);
}

static void CS_High(void)
{
    Gpio_WritePin(GPIO_A, 4, HIGH);
}

/* =========================================================
 * SPI transfer complete callback (Master)
 * Runs in ISR context — keep minimal.
 * ========================================================= */
static void Master_SpiDoneCallback(void)
{
    IPC_Packet_t rxPkt;
    uint8 i;

    CS_High();

    /* Copy raw bytes into packet struct */
    for (i = 0U; i < SPI_PACKET_LEN; i++)
    {
        ((uint8 *)&rxPkt)[i] = g_spiRxBuf[i];
    }

    /* Decode — updates internal s_remoteState and health flag */
    IPC_DecodeRxPacket(&rxPkt, &g_remote);
}

/* =========================================================
 * SPI receive complete callback (Slave)
 * Runs in ISR context — keep minimal.
 * ========================================================= */
static void Slave_SpiDoneCallback(void)
{
    uint8 rawBuf[SPI_PACKET_LEN];
    IPC_Packet_t rxPkt;
    IPC_Packet_t txPkt;
    uint8 i;

    /* Read what Master sent */
    Spi1_SlaveGetRxBuffer(rawBuf);
    for (i = 0U; i < SPI_PACKET_LEN; i++)
    {
        ((uint8 *)&rxPkt)[i] = rawBuf[i];
    }

    /* Decode master packet to check for target floor command */
    if (IPC_DecodeRxPacket(&rxPkt, &g_remote) != 0U)
    {
        /*
         * Master encodes target floor for slave in the reserved byte.
         * If non-zero, treat it as a new target assignment.
         */
        if (rxPkt.reserved != 0U)
        {
            FSM_SetTarget(&g_elev, rxPkt.reserved);
        }
    }

    /* Pre-load our state for the next transfer */
    IPC_EncodeTxPacket(&g_elev, &txPkt);
    txPkt.reserved = g_elev.target_floor;
    txPkt.checksum = (uint8)(txPkt.header ^ txPkt.state ^ txPkt.floor
                             ^ txPkt.direction ^ txPkt.speed
                             ^ txPkt.flags ^ txPkt.reserved);
    for (i = 0U; i < SPI_PACKET_LEN; i++)
    {
        rawBuf[i] = ((uint8 *)&txPkt)[i];
    }
    Spi1_SlavePreload(rawBuf, SPI_PACKET_LEN);
}

/* =========================================================
 * IPC tick callback — called from TIM2 ISR every 50 ms
 * Master only: encodes local state, drives CS, starts transfer
 * ========================================================= */
static void Master_IpcTick(void)
{
    IPC_Packet_t txPkt;
    uint8 i;
    uint8 pendingFloor;

    IPC_Tick();   /* increments missed-tick counter */

    /* Encode local elevator state into TX packet */
    IPC_EncodeTxPacket(&g_elev, &txPkt);

    /* Piggyback pending target floor for Slave in reserved byte. */
    IPC_GetRemoteState(&g_remote);
    pendingFloor = IPC_ConsumePendingFloor();
    txPkt.reserved = pendingFloor;
    txPkt.checksum = (uint8)(txPkt.header ^ txPkt.state ^ txPkt.floor
                             ^ txPkt.direction ^ txPkt.speed
                             ^ txPkt.flags ^ txPkt.reserved);

    for (i = 0U; i < SPI_PACKET_LEN; i++)
    {
        g_spiTxBuf[i] = ((uint8 *)&txPkt)[i];
    }

    CS_Low();
    Spi1_MasterTransferAsync((uint8 *)g_spiTxBuf, (uint8 *)g_spiRxBuf,
                             SPI_PACKET_LEN, Master_SpiDoneCallback);
}

/* =========================================================
 * ── SHARED EXTI CALLBACKS ─────────────────────────────────
 * Cabin buttons and emergency are identical on both boards.
 * Floor sensors are wired the same on both boards.
 * ========================================================= */

static void Cb_Cabin_F1(void) { FSM_SetTarget(&g_elev, FLOOR_1); }
static void Cb_Cabin_F2(void) { FSM_SetTarget(&g_elev, FLOOR_2); }
static void Cb_Cabin_F3(void) { FSM_SetTarget(&g_elev, FLOOR_3); }
static void Cb_Cabin_F4(void) { FSM_SetTarget(&g_elev, FLOOR_4); }

static void Cb_Emergency(void)
{
    FSM_EmergencyStop(&g_elev);
    Gpio_WritePin(GPIO_D, 13, HIGH);
}

static void Cb_Sensor_F1(void) { FSM_FloorReached(&g_elev, FLOOR_1); }
static void Cb_Sensor_F2(void) { FSM_FloorReached(&g_elev, FLOOR_2); }
static void Cb_Sensor_F3(void) { FSM_FloorReached(&g_elev, FLOOR_3); }
static void Cb_Sensor_F4(void) { FSM_FloorReached(&g_elev, FLOOR_4); }

/* Hall calls — registered only when g_isMaster == 1 */
static void Cb_Hall_U1(void) { Schedule_RegisterCall(FLOOR_1, DIR_UP);   }
static void Cb_Hall_D2(void) { Schedule_RegisterCall(FLOOR_2, DIR_DOWN); }
static void Cb_Hall_U2(void) { Schedule_RegisterCall(FLOOR_2, DIR_UP);   }
static void Cb_Hall_D3(void) { Schedule_RegisterCall(FLOOR_3, DIR_DOWN); }
static void Cb_Hall_U3(void) { Schedule_RegisterCall(FLOOR_3, DIR_UP);   }
static void Cb_Hall_D4(void) { Schedule_RegisterCall(FLOOR_4, DIR_DOWN); }

static void Init_SharedInputs(void)
{
    Gpio_Init(GPIO_C, 0, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 1, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 2, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 3, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_C, 4, GPIO_INPUT, GPIO_PULL_UP);

    Gpio_Init(GPIO_D, 11, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 12, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 14, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 15, GPIO_INPUT, GPIO_PULL_UP);

    Exti_Init(EXTI_LINE_0, EXTI_PORT_C, EXTI_EDGE_FALLING, Cb_Cabin_F1);
    Exti_Init(EXTI_LINE_1, EXTI_PORT_C, EXTI_EDGE_FALLING, Cb_Cabin_F2);
    Exti_Init(EXTI_LINE_2, EXTI_PORT_C, EXTI_EDGE_FALLING, Cb_Cabin_F3);
    Exti_Init(EXTI_LINE_3, EXTI_PORT_C, EXTI_EDGE_FALLING, Cb_Cabin_F4);
    Exti_Init(EXTI_LINE_4, EXTI_PORT_C, EXTI_EDGE_FALLING, Cb_Emergency);

    Exti_Init(EXTI_LINE_11, EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Sensor_F1);
    Exti_Init(EXTI_LINE_12, EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Sensor_F2);
    Exti_Init(EXTI_LINE_14, EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Sensor_F3);
    Exti_Init(EXTI_LINE_15, EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Sensor_F4);

    SetNvicPriority(6,  3U);
    SetNvicPriority(7,  3U);
    SetNvicPriority(8,  3U);
    SetNvicPriority(9,  3U);
    SetNvicPriority(10, 0U);
    SetNvicPriority(23, 3U);
    SetNvicPriority(40, 3U);

    Exti_Enable(EXTI_LINE_0);
    Exti_Enable(EXTI_LINE_1);
    Exti_Enable(EXTI_LINE_2);
    Exti_Enable(EXTI_LINE_3);
    Exti_Enable(EXTI_LINE_4);
    Exti_Enable(EXTI_LINE_11);
    Exti_Enable(EXTI_LINE_12);
    Exti_Enable(EXTI_LINE_14);
    Exti_Enable(EXTI_LINE_15);
}

static void Init_MasterOnlyInputs(void)
{
    Gpio_Init(GPIO_D, 5, GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 6,  GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 7,  GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 8,  GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 9,  GPIO_INPUT, GPIO_PULL_UP);
    Gpio_Init(GPIO_D, 10, GPIO_INPUT, GPIO_PULL_UP);

    Exti_Init(EXTI_LINE_5,  EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Hall_U1);
    Exti_Init(EXTI_LINE_6,  EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Hall_D2);
    Exti_Init(EXTI_LINE_7,  EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Hall_U2);
    Exti_Init(EXTI_LINE_8,  EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Hall_D3);
    Exti_Init(EXTI_LINE_9,  EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Hall_U3);
    Exti_Init(EXTI_LINE_10, EXTI_PORT_D, EXTI_EDGE_FALLING, Cb_Hall_D4);

    Exti_Enable(EXTI_LINE_5);
    Exti_Enable(EXTI_LINE_6);
    Exti_Enable(EXTI_LINE_7);
    Exti_Enable(EXTI_LINE_8);
    Exti_Enable(EXTI_LINE_9);
    Exti_Enable(EXTI_LINE_10);
}

static void Init_Outputs(void)
{
    Gpio_Init(GPIO_B, 6, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_B, 6, GPIO_AF2);

    Gpio_Init(GPIO_D, 13, GPIO_OUTPUT, GPIO_PUSH_PULL);
    Gpio_WritePin(GPIO_D, 13, LOW);
}

static void Init_Uart(void)
{
    Gpio_Init(GPIO_A, 9,  GPIO_AF, GPIO_PUSH_PULL);
    Gpio_Init(GPIO_A, 10, GPIO_AF, GPIO_PUSH_PULL);
    Gpio_SetAF(GPIO_A, 9,  GPIO_AF7);
    Gpio_SetAF(GPIO_A, 10, GPIO_AF7);
    Usart1_Init();
}

static void Init_Spi_Master(void)
{
    Gpio_Init(GPIO_A, 4, GPIO_OUTPUT, GPIO_PUSH_PULL);
    CS_High();

    Spi1_Init(SPI_MASTER, SPI_IDLE_LOW, SPI_SAMPLE_FIRST_TRANSITION);
}

static void Init_Spi_Slave(void)
{
    Spi1_Init(SPI_SLAVE, SPI_IDLE_LOW, SPI_SAMPLE_FIRST_TRANSITION);

    {
        IPC_Packet_t initPkt;
        uint8 buf[SPI_PACKET_LEN];
        uint8 i;
        IPC_EncodeTxPacket(&g_elev, &initPkt);
        for (i = 0U; i < SPI_PACKET_LEN; i++)
        {
            buf[i] = ((uint8 *)&initPkt)[i];
        }
        Spi1_SlavePreload(buf, SPI_PACKET_LEN);
        Spi1_SlaveEnableRx(Slave_SpiDoneCallback);
    }
}

static void SysTick_Init(void)
{
    volatile uint32 *SYST_RVR = (volatile uint32 *)0xE000E014;
    volatile uint32 *SYST_CVR = (volatile uint32 *)0xE000E018;
    volatile uint32 *SYST_CSR = (volatile uint32 *)0xE000E010;

    *SYST_RVR = 15999UL;
    *SYST_CVR = 0UL;
    *SYST_CSR = 0x07UL;
}

void App_Run(void)
{
    Rcc_Enable(RCC_GPIOA);
    Rcc_Enable(RCC_GPIOB);
    Rcc_Enable(RCC_GPIOC);
    Rcc_Enable(RCC_GPIOD);
    Rcc_Enable(RCC_SYSCFG);
    Rcc_Enable(RCC_SPI1);
    Rcc_Enable(RCC_TIM2);
    Rcc_Enable(RCC_TIM3);
    Rcc_Enable(RCC_TIM4);
    Rcc_Enable(RCC_TIM5);
    Rcc_Enable(RCC_USART1);

    Gpio_Init(GPIO_C, 10, GPIO_INPUT, GPIO_PULL_UP);
    {
        volatile uint32 d = 10000U;
        while (d--) {}
    }
    g_isMaster = (Gpio_ReadPin(GPIO_C, 10) == 0U) ? 1U : 0U;

    Init_Outputs();
    Init_Uart();
    Telemetry_Init();

    if (g_isMaster)
    {
        Usart1_TransmitString("[ MASTER ]\r\n");
    }
    else
    {
        Usart1_TransmitString("[ SLAVE ]\r\n");
    }

    FSM_Init(&g_elev);
    IPC_Init();

    if (g_isMaster)
    {
        Init_Spi_Master();
        Timer_StartPeriodic(TIMER2, 50U, Master_IpcTick);
        Schedule_Init();
    }
    else
    {
        Init_Spi_Slave();
    }

    Init_SharedInputs();

    if (g_isMaster)
    {
        Init_MasterOnlyInputs();
    }

    SysTick_Init();

    while (1)
    {
        FSM_Update(&g_elev);

        if (g_isMaster)
        {
            IPC_GetRemoteState(&g_remote);
            Schedule_RunAlgorithm(&g_elev, &g_remote);

            if (Telemetry_IsReady())
            {
                Telemetry_Send(&g_elev, &g_remote);
            }
        }
    }
}
