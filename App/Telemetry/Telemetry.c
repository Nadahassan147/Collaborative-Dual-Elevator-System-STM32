#include "Telemetry.h"
#include "Timer.h"
#include "Usart.h"
#include "Ipc.h"

#define TELEMETRY_INTERVAL_MS   100U

static volatile uint8 Telemetry_ReadyFlag = 0U;

/* =========================================================
 * Helpers
 * ========================================================= */

static const char *StateToStr(ElevatorState_t s)
{
    switch (s)
    {
        case ELEV_IDLE:         return "IDLE";
        case ELEV_MOVING_UP:    return "MOVING_UP";
        case ELEV_MOVING_DOWN:  return "MOVING_DOWN";
        case ELEV_DOORS_OPEN:   return "DOORS_OPEN";
        case ELEV_EMERGENCY:    return "EMERGENCY";
        default:                return "UNKNOWN";
    }
}

static const char *DirToStr(uint8 dir)
{
    switch (dir)
    {
        case DIR_UP:    return "UP";
        case DIR_DOWN:  return "DOWN";
        default:        return "NONE";
    }
}

void Telemetry_PrintUint8(uint8 val)
{
    char buf[4];
    uint8 i = 0U;

    if (val == 0U)
    {
        Usart1_TransmitString("0");
        return;
    }

    while (val > 0U)
    {
        buf[i++] = (char)('0' + (val % 10U));
        val /= 10U;
    }

    uint8 lo = 0U;
    uint8 hi = (uint8)(i - 1U);

    while (lo < hi)
    {
        char t = buf[lo];
        buf[lo] = buf[hi];
        buf[hi] = t;
        lo++;
        hi--;
    }

    buf[i] = '\0';

    Usart1_TransmitString(buf);
}

/* =========================================================
 * Timer Callback
 * ========================================================= */

void Telemetry_Tick(void)
{
    Telemetry_ReadyFlag = 1U;
}

/* =========================================================
 * Init
 * ========================================================= */

void Telemetry_Init(void)
{
    Telemetry_ReadyFlag = 0U;

    Timer_StartPeriodic(
        TELEMETRY_TIMER,
        TELEMETRY_INTERVAL_MS,
        Telemetry_Tick
    );
}

/* =========================================================
 * Ready Check
 * ========================================================= */

uint8 Telemetry_IsReady(void)
{
    if (Telemetry_ReadyFlag != 0U)
    {
        Telemetry_ReadyFlag = 0U;
        return 1U;
    }

    return 0U;
}

/* =========================================================
 * Main Print Function
 * ========================================================= */

void Telemetry_Send(Elevator_t *elevA, RemoteState_t *elevB)
{
    uint8 commOk = IPC_IsCommHealthy();

    /* ---------------- Elevator A ---------------- */

    Usart1_TransmitString("[A] ");

    Usart1_TransmitString(StateToStr(elevA->state));

    Usart1_TransmitString(" F:");
    Telemetry_PrintUint8(elevA->current_floor);

    Usart1_TransmitString(" T:");
    Telemetry_PrintUint8(elevA->target_floor);

    Usart1_TransmitString(" DIR:");
    Usart1_TransmitString(DirToStr(elevA->direction));

    Usart1_TransmitString(" SPD:");
    Telemetry_PrintUint8(elevA->speed_percent);

    Usart1_TransmitString("%");

    if (elevA->flags.emergencyFlag)
    {
        Usart1_TransmitString(" EMRG");
    }

    Usart1_TransmitString("\r\n");

    /* ---------------- Elevator B ---------------- */

    Usart1_TransmitString("[B] ");

    Usart1_TransmitString(StateToStr(elevB->state));

    Usart1_TransmitString(" F:");
    Telemetry_PrintUint8(elevB->current_floor);

    Usart1_TransmitString(" T:");
    Telemetry_PrintUint8(elevB->target_floor);

    Usart1_TransmitString(" DIR:");
    Usart1_TransmitString(DirToStr(elevB->direction));

    Usart1_TransmitString(" SPD:");
    Telemetry_PrintUint8(elevB->speed_percent);

    Usart1_TransmitString("%");

    if (elevB->flags.emergencyFlag)
    {
        Usart1_TransmitString(" EMRG");
    }

    Usart1_TransmitString("\r\n");

    /* ---------------- IPC ---------------- */

    Usart1_TransmitString("IPC:");

    if (commOk)
    {
        Usart1_TransmitString("OK");
    }
    else
    {
        Usart1_TransmitString("FAIL");
    }

    Usart1_TransmitString("\r\n");
    Usart1_TransmitString("--------------------------------\r\n");
}