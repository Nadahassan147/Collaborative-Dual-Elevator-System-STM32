#ifndef TC72_H
#define TC72_H

/*Mode*/
#define TC72_CONTINUOUS  0x00
#define TC72_SHUTDOWN    0x01
#define TC72_ONE_SHOT    0x09


void Tc72_Init(uint8 Mode);

void Tc72_RegisterWrite(uint8 RegAdd, uint8 Data);

void Tc72_RegisterRead(uint8 RegAdd, uint8 * DataPtr);

#endif /* TC72_H */
