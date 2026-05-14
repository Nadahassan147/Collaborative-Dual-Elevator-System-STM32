

#ifndef NVIC_H
#define NVIC_H
#include "Std_Types.h"


void Nvic_EnableIrq(uint8 IrqNumber);


void Nvic_DisableIrq(uint8 IrqNumber);

void SetNvicPriority(uint8 irqNumber, uint8 priority);

#endif //NVIC_H
