cmake_minimum_required(VERSION 3.22)

#
# Root build entry for the chess robot firmware.
#
# - Default / arm-stub-* presets: standalone HAL-less verification archive.
# - arm-cubemx-debug preset (APP_BUILD_FIRMWARE_EXE=ON): builds the real
#   STM32F407VET6 firmware from the CubeMX 1 generated project in f407vet6/
#   (HAL + CMSIS + our App/BSP + STM32CubeF4 FreeRTOS kernel) into
#   build/arm-cubemx-debug/firmware/f407vet6.elf (+ .bin/.hex).
#
project(chess_ec_root LANGUAGES C ASM)

if(APP_BUILD_FIRMWARE_EXE)
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/f407vet6/CMakeLists.txt")
        message(FATAL_ERROR
            "f407vet6/CMakeLists.txt not found. Generate the CubeMX 1 project from "
            "f407vet6/f407vet6.ioc before building APP_BUILD_FIRMWARE_EXE=ON.")
    endif()
    add_subdirectory(f407vet6 firmware)
else()
    set(APP_STANDALONE_ROOT ON)
    include(cmake/user_app.cmake)
endif()
