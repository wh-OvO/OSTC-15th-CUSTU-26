#
# CMake toolchain file: STM32CubeCLT 1.22.0 GNU Tools for STM32 (arm-none-eabi-gcc)
# Target: STM32F407VET6, Cortex-M4F, hard-float ABI, 168 MHz.
#
# Works on Windows with the default STM32CubeCLT installation
#   D:/STM32CubeCLT_1.22.0/GNU-tools-for-STM32/bin
# or with arm-none-eabi-gcc anywhere on PATH (override ARM_TOOLCHAIN_DIR).
#
set(CMAKE_SYSTEM_NAME      Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Without startup/linker script the compiler test must build a static library.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(DEFINED ENV{STM32CubeCLT_1_22_0_PATH} AND NOT "$ENV{STM32CubeCLT_1_22_0_PATH}" STREQUAL "")
    set(_app_clt_guess "$ENV{STM32CubeCLT_1_22_0_PATH}")
else()
    set(_app_clt_guess "D:/STM32CubeCLT_1.22.0")
endif()

set(ARM_TOOLCHAIN_DIR "${_app_clt_guess}/GNU-tools-for-STM32/bin" CACHE PATH
    "Directory containing arm-none-eabi-gcc (STM32CubeCLT GNU tools)")

find_program(ARM_NONE_EABI_GCC
    NAMES arm-none-eabi-gcc arm-none-eabi-gcc.exe
    HINTS "${ARM_TOOLCHAIN_DIR}" "${_app_clt_guess}/GNU-tools-for-STM32/bin"
)
find_program(ARM_NONE_EABI_AR
    NAMES arm-none-eabi-ar arm-none-eabi-ar.exe
    HINTS "${ARM_TOOLCHAIN_DIR}" "${_app_clt_guess}/GNU-tools-for-STM32/bin"
)
find_program(ARM_NONE_EABI_OBJCOPY
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS "${ARM_TOOLCHAIN_DIR}" "${_app_clt_guess}/GNU-tools-for-STM32/bin"
)
find_program(ARM_NONE_EABI_OBJDUMP
    NAMES arm-none-eabi-objdump arm-none-eabi-objdump.exe
    HINTS "${ARM_TOOLCHAIN_DIR}" "${_app_clt_guess}/GNU-tools-for-STM32/bin"
)
find_program(ARM_NONE_EABI_SIZE
    NAMES arm-none-eabi-size arm-none-eabi-size.exe
    HINTS "${ARM_TOOLCHAIN_DIR}" "${_app_clt_guess}/GNU-tools-for-STM32/bin"
)

if(NOT ARM_NONE_EABI_GCC)
    message(FATAL_ERROR
        "arm-none-eabi-gcc was not found. Install STM32CubeCLT 1.22.0 at "
        "D:/STM32CubeCLT_1.22.0 (or add its GNU-tools-for-STM32/bin to PATH), "
        "or pass -DARM_TOOLCHAIN_DIR=<dir>.")
endif()

set(CMAKE_C_COMPILER   "${ARM_NONE_EABI_GCC}")
set(CMAKE_ASM_COMPILER "${ARM_NONE_EABI_GCC}")
if(ARM_NONE_EABI_AR)
    set(CMAKE_AR "${ARM_NONE_EABI_AR}" CACHE FILEPATH "ARM archiver")
endif()
if(ARM_NONE_EABI_OBJCOPY)
    set(CMAKE_OBJCOPY "${ARM_NONE_EABI_OBJCOPY}" CACHE FILEPATH "ARM objcopy")
endif()
if(ARM_NONE_EABI_OBJDUMP)
    set(CMAKE_OBJDUMP "${ARM_NONE_EABI_OBJDUMP}" CACHE FILEPATH "ARM objdump")
endif()
if(ARM_NONE_EABI_SIZE)
    set(CMAKE_SIZE "${ARM_NONE_EABI_SIZE}" CACHE FILEPATH "ARM size tool")
endif()

set(APP_MCU_FLAGS "-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb")
set(CMAKE_C_FLAGS_INIT   "${APP_MCU_FLAGS}")
set(CMAKE_ASM_FLAGS_INIT "${APP_MCU_FLAGS}")
set(CMAKE_C_FLAGS_DEBUG_INIT   "-Og -g3")
set(CMAKE_C_FLAGS_RELEASE_INIT "-O2 -g3 -DNDEBUG")

# Firmware-only linker flags for the CubeMX2 executable target.
set(CMAKE_EXE_LINKER_FLAGS_INIT "${APP_MCU_FLAGS} -Wl,--gc-sections -specs=nano.specs -specs=nosys.specs")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
