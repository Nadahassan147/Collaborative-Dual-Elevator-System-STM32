set(INCLUDE_LIST ${INCLUDE_LIST}
        ${ARM_DIR}/arm-none-eabi/include
        ${PROJECT_PATH}/STM32-base/startup
        ${PROJECT_PATH}/STM32-base-STM32Cube/CMSIS/ARM/inc
        ${PROJECT_PATH}/STM32-base-STM32Cube/CMSIS/${SERIES_FOLDER}/inc
        ${PROJECT_PATH}/drivers/Exti
        ${PROJECT_PATH}/drivers/Gpio
        ${PROJECT_PATH}/include
        ${PROJECT_PATH}/Lib
        ${PROJECT_PATH}/drivers/Nvic
        ${PROJECT_PATH}/drivers/Pwm
        ${PROJECT_PATH}/drivers/RCC
        ${PROJECT_PATH}/drivers/RingBuffer
        ${PROJECT_PATH}/drivers/Spi
        ${PROJECT_PATH}/drivers/Timer
        ${PROJECT_PATH}/drivers/Usart
        ${PROJECT_PATH}/App/FSM
        ${PROJECT_PATH}/App/Project
        ${PROJECT_PATH}/App/Dispatch
        ${PROJECT_PATH}/drivers/IPC
        ${PROJECT_PATH}/App/Telemetry
        ${PROJECT_PATH}/driver/DMA


)

if (USE_HAL)
    set(INCLUDE_LIST ${INCLUDE_LIST} ${PROJECT_PATH}/STM32-base-STM32Cube/HAL/${SERIES_FOLDER}/inc)
endif ()