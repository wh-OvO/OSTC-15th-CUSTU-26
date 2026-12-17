cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME f407vet6)

# Include toolchain file for standalone builds. When this project is added as
# a subdirectory of the repository root build (see ../CMakeLists.txt), the root
# toolchain (cmake/gcc-arm-none-eabi.cmake) is already active; including the
# CubeMX-generated toolchain again would overwrite the absolute compiler path
# with the bare name "arm-none-eabi-gcc".
if(NOT CMAKE_TOOLCHAIN_FILE)
    include("${CMAKE_CURRENT_LIST_DIR}/cmake/gcc-arm-none-eabi.cmake")
endif()
set(CMAKE_EXECUTABLE_SUFFIX_C ".elf")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add linked libraries (keyword signature to match cmake/user_app.cmake)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE
    stm32cubemx

    # Add user defined libraries
)

# ---------------------------------------------------------------------------
# Chess robot application integration (repository-owned, user-managed block).
#
# The CubeMX 1 project intentionally generates HAL + CMSIS only (no CMSIS_V2
# FreeRTOS middleware); cmake/user_app.cmake adds our Protocol/Control/BSP/App
# objects, the STM32CubeF4 FreeRTOS kernel and .bin/.hex/size post-build steps.
# Keep this block when regenerating sources; CubeMX 6.12.1 does not rewrite
# this CMakeLists.txt after its initial creation.
# ---------------------------------------------------------------------------
set(CHESS_FIRMWARE_HAL_INCLUDE_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/Core/Inc"
    "${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc"
    "${CMAKE_CURRENT_LIST_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy"
    "${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include"
    "${CMAKE_CURRENT_LIST_DIR}/Drivers/CMSIS/Include"
)
set(APP_BUILD_FIRMWARE_EXE ON CACHE BOOL
    "Build the full chess robot firmware (HAL + App + 7 FreeRTOS tasks)" FORCE)
include("${CMAKE_CURRENT_LIST_DIR}/../cmake/user_app.cmake")

# Linker script and map placement. The root toolchain only supplies common
# MCU flags, so attach the generated STM32F407VETx memory map explicitly when
# this project is built through the repository root preset.
string(FIND "${CMAKE_TOOLCHAIN_FILE}" "/f407vet6/cmake/gcc-arm-none-eabi.cmake" _app_own_toolchain)
if(_app_own_toolchain EQUAL -1)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
        "-T${CMAKE_CURRENT_LIST_DIR}/STM32F407VETx_FLASH.ld"
        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.map"
        "-Wl,--print-memory-usage"
        "-Wl,--no-warn-rwx-segments"
    )
endif()
