#include <Std_Types.h>
#include "Gpio.h"
#include "Gpio_Private.h"
#include "Bit_Operation.h"

uint32 addressMap[4] = {GPIOA_BASE_ADDR, GPIOB_BASE_ADDR, GPIOC_BASE_ADDR, GPIOD_BASE_ADDR};

void Gpio_Init(uint8 PortName, uint8 PinNumber, uint8 PinMode, uint8 DefaultState) {
    uint8 addressIndex = PortName - GPIO_A;
    GpioType* gpioDevice = (GpioType*) addressMap[addressIndex];

    SET_FIELD(gpioDevice->GPIO_MODER, (PinNumber * 2), 2, PinMode);

    if (PinMode == GPIO_INPUT) {
        SET_FIELD(gpioDevice->GPIO_PUPDR, (PinNumber * 2), 2, DefaultState);
    } else {
        if (DefaultState == 1) {
            SET_BIT(gpioDevice->GPIO_OTYPER, PinNumber);
        } else {
            CLR_BIT(gpioDevice->GPIO_OTYPER, PinNumber);
        }
    }
}

uint8 Gpio_WritePin(uint8 PortName, uint8 PinNumber, uint8 Data) {
    uint8 status = NOK;
    uint8 addressIndex = PortName - GPIO_A;
    GpioType* gpioDevice = (GpioType*) addressMap[addressIndex];

    uint8 pinMode = GET_FIELD(gpioDevice->GPIO_MODER, (PinNumber * 2), 2);

    if (pinMode == GPIO_OUTPUT || pinMode == GPIO_AF) {
        if (Data == 1) {
            SET_BIT(gpioDevice->GPIO_ODR, PinNumber);
        } else {
            CLR_BIT(gpioDevice->GPIO_ODR, PinNumber);
        }
        status = OK;
    }
    return status;
}

uint8 Gpio_ReadPin(uint8 PortName, uint8 PinNum) {
    uint8 addressIndex = PortName - GPIO_A;
    GpioType* gpioDevice = (GpioType*) addressMap[addressIndex];

    return GET_BIT(gpioDevice->GPIO_IDR, PinNum);
}

void Gpio_SetAF(uint8 PortName, uint8 PinNumber, uint8 AF) {
    uint8 addressIndex = PortName - GPIO_A;
    GpioType* gpioDevice = (GpioType*) addressMap[addressIndex];

    if (PinNumber < 8) {
        SET_FIELD(gpioDevice->GPIO_AFRL, (PinNumber * 4), 4, AF);
    } else {
        uint8 pos= PinNumber - 8;
        SET_FIELD(gpioDevice->GPIO_AFRH, ((pos) * 4), 4, AF);
    }
}