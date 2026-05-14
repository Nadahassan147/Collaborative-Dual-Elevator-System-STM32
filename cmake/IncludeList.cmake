set(INCLUDE_LIST ${INCLUDE_LIST}
        ${ARM_DIR}/arm-none-eabi/include
        ${PROJECT_PATH}/STM32-base/startup
        ${PROJECT_PATH}/STM32-base-STM32Cube/CMSIS/ARM/inc
        ${PROJECT_PATH}/STM32-base-STM32Cube/CMSIS/${SERIES_FOLDER}/inc
        ${PROJECT_PATH}/include
        ${PROJECT_PATH}/Lib
        ${PROJECT_PATH}/App/Common
        ${PROJECT_PATH}/App
        ${PROJECT_PATH}/App/Master
        ${PROJECT_PATH}/App/Slave
#        ${PROJECT_PATH}/IPC
#        ${PROJECT_PATH}/FSM
        ${PROJECT_PATH}/drivers/Rcc
        ${PROJECT_PATH}/drivers/Gpio
        ${PROJECT_PATH}/drivers/LCD
        ${PROJECT_PATH}/drivers/Exti
        ${PROJECT_PATH}/drivers/Led
        ${PROJECT_PATH}/drivers/Logic
        ${PROJECT_PATH}/drivers/Timer
        ${PROJECT_PATH}/drivers/PWM
        ${PROJECT_PATH}/drivers/ADC
        ${PROJECT_PATH}/drivers/Nvic
        ${PROJECT_PATH}/drivers/Spi
        ${PROJECT_PATH}/drivers/Tc72
        ${PROJECT_PATH}/drivers/Usart
        ${PROJECT_PATH}/drivers/RingBuffer


)

if (USE_HAL)
    set(INCLUDE_LIST ${INCLUDE_LIST} ${PROJECT_PATH}/STM32-base-STM32Cube/HAL/${SERIES_FOLDER}/inc)
endif ()