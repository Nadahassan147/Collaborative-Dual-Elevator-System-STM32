#include "Spi.h"
#include "Tc72.h"

void Tc72_Init(uint8 Mode) {
    Tc72_RegisterWrite(0x80, Mode);
}

void Tc72_RegisterWrite(uint8 RegAdd, uint8 Data) {
    uint8 null;
    Spi1_TransmitReceiveByte(RegAdd | (0x1 << 7), &null);
    Spi1_TransmitReceiveByte(Data, &null);
}

void Tc72_RegisterRead(uint8 RegAdd, uint8 *DataPtr) {
    uint8 null;
    Spi1_TransmitReceiveByte(RegAdd & ~(0x1 << 7), &null);
    Spi1_TransmitReceiveByte(0x0, DataPtr);
}
