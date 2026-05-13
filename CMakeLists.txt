cmake_minimum_required(VERSION 3.30)
include(cmake/ArmToolchain.cmake)

project(final_project C)

set(CMAKE_C_STANDARD                11)
set(CMAKE_C_STANDARD_REQUIRED       ON)
set(CMAKE_C_EXTENSIONS              ON)
enable_language(ASM)

set(PROJECT_PATH                         ${CMAKE_CURRENT_SOURCE_DIR})
include(cmake/Device.cmake)
include(cmake/SourceList.cmake)
include(cmake/IncludeList.cmake)

set(LINKER_SCRIPTS_BASE_DIR              ${PROJECT_PATH}/STM32-base/linker/)
set(STARTUP_BASE_DIR                     ${PROJECT_PATH}/STM32-base/startup/)

function(configure_board_target TARGET_NAME BOARD_DEFINE)
        add_executable(${TARGET_NAME} ${SHARED_SOURCE_LIST} ${ARGN} ${STARTUP_BASE_DIR}/${SERIES_FOLDER}/${MAPPED_DEVICE}.s)
        target_include_directories(${TARGET_NAME} PUBLIC
                ${PROJECT_SOURCE_DIR}
                ${INCLUDE_LIST}
        )
        target_compile_definitions(${TARGET_NAME} PUBLIC ${COMPILER_DEFINE} ${BOARD_DEFINE})
        target_compile_options(${TARGET_NAME} PUBLIC
                ${CPU_PARAMETERS}
                -Wall
                -Wpedantic
                -Wno-unused-parameter
        )
        target_link_options(${TARGET_NAME} PRIVATE
                ${CPU_PARAMETERS}
                -L${LINKER_SCRIPTS_BASE_DIR}
                -T${LINKER_SCRIPTS_BASE_DIR}/${SERIES_FOLDER}/${DEVICE}.ld
                #        -nostartfiles
                -Xlinker --gc-sections
                -Wl,-Map=${TARGET_NAME}.map
                --specs=nano.specs
                #-u _printf_float                # STDIO float formatting support
        )
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET_NAME}>
        )
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${TARGET_NAME}> ${TARGET_NAME}.hex
        )
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}> ${TARGET_NAME}.bin
        )
endfunction()

configure_board_target(${CMAKE_PROJECT_NAME} BOARD_MASTER ${MASTER_BOARD_SOURCES})
configure_board_target(${CMAKE_PROJECT_NAME}_slave BOARD_SLAVE ${SLAVE_BOARD_SOURCES})


message(STATUS "SRC_FILES = ${SRC_FILES}")
