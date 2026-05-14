#include "Fsm.h"
#include "App.h"

void SysTick_Handler(void)
{
    FSM_TickMs();
}

int main(void)
{
    App_Run();
    return 0;
}
