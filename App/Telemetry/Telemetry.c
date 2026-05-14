#include "Telemetry.h"
#include "Timer.h"
#include "Usart.h"
#include "Ipc.h"

static volatile uint8 Telemetry_ReadyFlag = 0U;

static const char *StateToStr(ElevatorState_t s)
{
    switch (s)
    {
        case ELEV_IDLE:         return "IDLE       ";
        case ELEV_MOVING_UP:    return "MOVING_UP  ";
        case ELEV_MOVING_DOWN:  return "MOVING_DOWN";
        case ELEV_DOORS_OPEN:   return "DOORS_OPEN ";
        case ELEV_EMERGENCY:    return "EMERGENCY  ";
        default:                return "UNKNOWN    ";
    }
}

static const char *DirToStr(uint8 dir)
{
    switch (dir)
    {
        case DIR_UP:    return "UP  ";
        case DIR_DOWN:  return "DOWN";
        default:        return "--- ";
    }
}

static void PrintFloorBar(uint8 floor)
{
    /* Visual floor indicator: [_][_][X][_]  for floor 3 */
    Usart1_TransmitString(" Pos:[");
    for (uint8 f = 1U; f <= 4U; f++)
    {
        Usart1_TransmitString(f == floor ? "X" : "_");
        if (f < 4U) Usart1_TransmitString("|");
    }
    Usart1_TransmitString("]");
}

static void PrintSpeedBar(uint8 speed)
{
    /* 5-block bar: 0-20%=1, 21-40%=2 ... 81-100%=5 */
    Usart1_TransmitString(" Spd:[");
    uint8 filled = (uint8)((speed + 19U) / 20U);   /* round up to 1..5 */
    if (speed == 0U) filled = 0U;
    for (uint8 i = 0U; i < 5U; i++)
    {
        Usart1_TransmitString(i < filled ? "#" : ".");
    }
    Usart1_TransmitString("]");
    Telemetry_PrintUint8(speed);
    Usart1_TransmitString("%");
}

void Telemetry_Tick(void)
{
    Telemetry_ReadyFlag = 1U;
}

void Telemetry_Init(void)
{
    Telemetry_ReadyFlag = 0U;
    Timer_StartPeriodic(TELEMETRY_TIMER, TELEMETRY_INTERVAL_MS, Telemetry_Tick);
}

uint8 Telemetry_IsReady(void)
{
    if (Telemetry_ReadyFlag)
    {
        Telemetry_ReadyFlag = 0U;
        return 1U;
    }
    return 0U;
}

void Telemetry_PrintUint8(uint8 val)
{
    char buf[4];
    uint8 i = 0U;

    if (val == 0U) { Usart1_TransmitString("0"); return; }

    while (val > 0U) { buf[i++] = (char)('0' + (val % 10U)); val /= 10U; }

    uint8 lo = 0U, hi = (uint8)(i - 1U);
    while (lo < hi) { char t = buf[lo]; buf[lo] = buf[hi]; buf[hi] = t; lo++; hi--; }
    buf[i] = '\0';

    Usart1_TransmitString(buf);
}

void Telemetry_Send(Elevator_t *elevA, RemoteState_t *elevB)
{
    uint8 commOk = IPC_IsCommHealthy();

    /* ── Header ── */
    Usart1_TransmitString("\r\n+========= ELEVATOR SYSTEM STATUS =========+\r\n");
    Usart1_TransmitString(commOk ? "| LINK: [OK]    " : "| LINK: [FAIL]  ");
    Usart1_TransmitString("Master->Slave IPC Active         |\r\n");
    Usart1_TransmitString("+-------------------------------------------+\r\n");

    /* ── Elevator A ── */
    Usart1_TransmitString("| ELEV-A  State: ");
    Usart1_TransmitString(StateToStr(elevA->state));
    Usart1_TransmitString("  Tgt:");
    Usart1_TransmitByte(elevA->target_floor ? ('0' + elevA->target_floor) : '-');
    Usart1_TransmitString(elevA->flags.emergencyFlag  ? "  [EMRG!]" : "         ");
    Usart1_TransmitString("  |\r\n|");
    PrintFloorBar(elevA->current_floor);
    PrintSpeedBar(elevA->speed_percent);
    Usart1_TransmitString("    |\r\n");

    /* ── Divider ── */
    Usart1_TransmitString("+-------------------------------------------+\r\n");

    /* ── Elevator B ── */
    Usart1_TransmitString("| ELEV-B  State: ");
    Usart1_TransmitString(StateToStr(elevB->state));
    Usart1_TransmitString("  Tgt:");
    Usart1_TransmitByte(elevB->target_floor ? ('0' + elevB->target_floor) : '-');
    Usart1_TransmitString(elevB->flags.emergencyFlag  ? "  [EMRG!]" : "         ");
    Usart1_TransmitString("  |\r\n|");
    PrintFloorBar(elevB->current_floor);
    PrintSpeedBar(elevB->speed_percent);
    Usart1_TransmitString("    |\r\n");

    /* ── Footer ── */
    Usart1_TransmitString("+==========================================+\r\n");
}