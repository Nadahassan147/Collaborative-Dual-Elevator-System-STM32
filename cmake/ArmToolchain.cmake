# ==================== Toolchain settings ====================

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(ARM_DIR "D:/ES_clion codes/arm-gnu-toolchain-15.2.rel1-mingw-w64-x86_64-arm-none-eabi")
set(ARM_TOOLCHAIN_DIR "${ARM_DIR}/bin")

if(MINGW OR CYGWIN OR WIN32)
    set(Extension ".exe")
else()
    set(Extension "")
endif()

set(TOOLCHAIN_PREFIX "arm-none-eabi-")

# === Correct way to set compilers (NO flags here!) ===
set(CMAKE_C_COMPILER   "${ARM_TOOLCHAIN_DIR}/${TOOLCHAIN_PREFIX}gcc${Extension}")
set(CMAKE_ASM_COMPILER "${CMAKE_C_COMPILER}")
set(CMAKE_CXX_COMPILER "${ARM_TOOLCHAIN_DIR}/${TOOLCHAIN_PREFIX}g++${Extension}")
set(CMAKE_LINKER       "${ARM_TOOLCHAIN_DIR}/${TOOLCHAIN_PREFIX}ld${Extension}")

# Post-build tools
set(CMAKE_OBJCOPY "${ARM_TOOLCHAIN_DIR}/${TOOLCHAIN_PREFIX}objcopy${Extension}" CACHE FILEPATH "")
set(CMAKE_OBJDUMP "${ARM_TOOLCHAIN_DIR}/${TOOLCHAIN_PREFIX}objdump${Extension}" CACHE FILEPATH "")
set(CMAKE_SIZE    "${ARM_TOOLCHAIN_DIR}/${TOOLCHAIN_PREFIX}size${Extension}"    CACHE FILEPATH "")

# Flags (moved to target_compile_options instead)
set(C_FLAGS   "-fdata-sections -ffunction-sections -fsigned-char -fmessage-length=0 -ffreestanding")
set(CPP_FLAGS "-fno-rtti -fno-exceptions -fno-threadsafe-statics")

# Clean executable name
set(CMAKE_EXECUTABLE_SUFFIX_C   ".elf" CACHE INTERNAL "")
set(CMAKE_EXECUTABLE_SUFFIX_CXX ".elf" CACHE INTERNAL "")
set(CMAKE_EXECUTABLE_SUFFIX_ASM ".elf" CACHE INTERNAL "")