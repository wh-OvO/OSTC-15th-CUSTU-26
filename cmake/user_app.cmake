#
# cmake/user_app.cmake -- modular application build for the chess robot.
#
# Two supported usages:
#  1) Standalone (this repository, stub/HAL-less static verification):
#       cmake --preset arm-stub-debug && cmake --build --preset arm-stub-debug
#     builds Protocol + Control + BSP + App + Core into Cortex-M4F objects and
#     archives them as libchess_ec_firmware.a.
#  2) Inside a CubeMX-generated root CMakeLists.txt (CubeMX2 layout or
#     CubeMX 1 f407vet6/CMakeLists.txt): include this file after the generated
#     executable target exists and enable APP_BUILD_FIRMWARE_EXE.
#     The module then links the four object libraries + the STM32CubeF4
#     FreeRTOS kernel into the generated firmware executable and adds
#     .bin/.hex/size post-build outputs. CubeMX-generated sources are not
#     replaced by this module.
#

get_filename_component(APP_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)

# ---------------------------------------------------------------------------
# User-facing compile-time options (shared by all App/Control/BSP targets)
# ---------------------------------------------------------------------------
set(APP_IMU_BACKEND "WIT_UART" CACHE STRING "IMU backend: WIT_UART or SPI2_ICM42688")
set_property(CACHE APP_IMU_BACKEND PROPERTY STRINGS WIT_UART SPI2_ICM42688)
set(APP_MECANUM_LAYOUT "TOP_X" CACHE STRING "Mecanum roller layout: TOP_X or CONTACT_X")
set_property(CACHE APP_MECANUM_LAYOUT PROPERTY STRINGS TOP_X CONTACT_X)
option(APP_ENABLE_VOFA_STREAM "Stream 10 tuning channels over USART3 JustFloat" ON)
option(APP_ENABLE_I2C_RECOVERY_CHECK "Poll I2C1 deadlock recovery in Task_HMI_Debug" ON)
option(APP_ENABLE_UART1_BACKUP "Parse USART1 binary backup frames in Task_Comm_Rx" ON)
option(APP_BUILD_STUB_ARCHIVE "Archive the HAL-less stub build as libchess_ec_firmware.a" ON)
option(APP_BUILD_FIRMWARE_EXE "Attach libraries to a CubeMX2-generated firmware executable" OFF)

string(TOUPPER "${APP_IMU_BACKEND}" _app_imu_backend)
string(TOUPPER "${APP_MECANUM_LAYOUT}" _app_layout)

if(_app_imu_backend STREQUAL "WIT_UART")
    set(_app_bsp_wit 1)
    set(_app_bsp_spi2 0)
elseif(_app_imu_backend STREQUAL "SPI2_ICM42688")
    set(_app_bsp_wit 0)
    set(_app_bsp_spi2 1)
else()
    message(FATAL_ERROR "APP_IMU_BACKEND='${APP_IMU_BACKEND}' invalid: use WIT_UART or SPI2_ICM42688")
endif()

if(_app_layout STREQUAL "TOP_X")
    set(_app_ctrl_layout 0)
elseif(_app_layout STREQUAL "CONTACT_X")
    set(_app_ctrl_layout 1)
else()
    message(FATAL_ERROR "APP_MECANUM_LAYOUT='${APP_MECANUM_LAYOUT}' invalid: use TOP_X or CONTACT_X")
endif()

if(APP_ENABLE_VOFA_STREAM)
    set(_app_vofa 1)
else()
    set(_app_vofa 0)
endif()
if(APP_ENABLE_I2C_RECOVERY_CHECK)
    set(_app_i2c_check 1)
else()
    set(_app_i2c_check 0)
endif()
if(APP_ENABLE_UART1_BACKUP)
    set(_app_uart_backup 1)
else()
    set(_app_uart_backup 0)
endif()

# CMake cache variables USE_HAL_DRIVER / USE_FREERTOS (set by arm-cubemx-debug)
# become real compiler defines for every application object library.
set(_app_common_defs
    APP_IMU_BACKEND=${_app_imu_backend}
    APP_MECANUM_LAYOUT=${_app_layout}
    APP_ENABLE_VOFA_STREAM=${_app_vofa}
    APP_ENABLE_I2C_RECOVERY_CHECK=${_app_i2c_check}
    APP_ENABLE_UART1_BACKUP=${_app_uart_backup}
)
if(USE_HAL_DRIVER)
    list(APPEND _app_common_defs USE_HAL_DRIVER=1)
endif()
if(USE_FREERTOS)
    list(APPEND _app_common_defs USE_FREERTOS=1)
endif()
# When this module is included from a CubeMX2-generated root (no standalone
# marker), real STM32F4 HAL + FreeRTOS are by definition present: enable both
# branches even if the caller did not pass -DUSE_HAL_DRIVER/-DUSE_FREERTOS.
if(NOT APP_STANDALONE_ROOT)
    list(APPEND _app_common_defs USE_HAL_DRIVER=1 USE_FREERTOS=1 STM32F407xx)
endif()

function(_app_apply_compiler_flags target_name)
    set_target_properties(${target_name} PROPERTIES
        C_STANDARD 99
        C_EXTENSIONS OFF
        C_STANDARD_REQUIRED ON
        POSITION_INDEPENDENT_CODE OFF
    )
    target_compile_options(${target_name} PRIVATE
        -Wall -Wextra -Werror -Wpedantic
        -fdata-sections -ffunction-sections -fno-common
    )
    target_compile_definitions(${target_name} PRIVATE ${_app_common_defs})
endfunction()

# ---------------------------------------------------------------------------
# 1) chess_protocol: pure C99 wire codec
# ---------------------------------------------------------------------------
add_library(chess_protocol OBJECT
    "${APP_SOURCE_DIR}/Protocol/protocol_can.c"
    "${APP_SOURCE_DIR}/Protocol/protocol_crc16.c"
    "${APP_SOURCE_DIR}/Protocol/protocol_uart.c"
    "${APP_SOURCE_DIR}/Protocol/protocol_vofa.c"
)
target_include_directories(chess_protocol PUBLIC "${APP_SOURCE_DIR}/Protocol")
_app_apply_compiler_flags(chess_protocol)

# ---------------------------------------------------------------------------
# 2) chess_control: pure C99/FPU cascade controller, kinematics, Mahony
# ---------------------------------------------------------------------------
add_library(chess_control OBJECT
    "${APP_SOURCE_DIR}/Control/kinematics/mecanum_kinematics.c"
    "${APP_SOURCE_DIR}/Control/pid/pid_controller.c"
    "${APP_SOURCE_DIR}/Control/pid/cascade_chassis_ctrl.c"
    "${APP_SOURCE_DIR}/Control/estimator/attitude_mahony.c"
)
target_include_directories(chess_control PUBLIC
    "${APP_SOURCE_DIR}/Control"
    "${APP_SOURCE_DIR}/Protocol"
)
target_compile_definitions(chess_control PRIVATE CTRL_MECANUM_LAYOUT=${_app_ctrl_layout})
_app_apply_compiler_flags(chess_control)

# ---------------------------------------------------------------------------
# 3) chess_bsp: board drivers against bsp_hal_port.h (real HAL or stub)
# ---------------------------------------------------------------------------
add_library(chess_bsp OBJECT
    "${APP_SOURCE_DIR}/BSP/bsp_board.c"
    "${APP_SOURCE_DIR}/BSP/bsp_hal_port.c"
    "${APP_SOURCE_DIR}/BSP/bsp_hal_stub.c"
    "${APP_SOURCE_DIR}/BSP/comm_hal/bsp_can1.c"
    "${APP_SOURCE_DIR}/BSP/comm_hal/bsp_uart_comm.c"
    "${APP_SOURCE_DIR}/BSP/diag/bsp_dwt_diag.c"
    "${APP_SOURCE_DIR}/BSP/encoder/bsp_encoder.c"
    "${APP_SOURCE_DIR}/BSP/hmi/bsp_hmi.c"
    "${APP_SOURCE_DIR}/BSP/hmi/bsp_i2c_recovery.c"
    "${APP_SOURCE_DIR}/BSP/imu/bsp_imu.c"
    "${APP_SOURCE_DIR}/BSP/imu/bsp_imu_wit_uart.c"
    "${APP_SOURCE_DIR}/BSP/imu/bsp_imu_spi2_raw.c"
    "${APP_SOURCE_DIR}/BSP/motor_driver/bsp_motor_at8236.c"
    "${APP_SOURCE_DIR}/BSP/power_adc/bsp_power_adc.c"
)
target_include_directories(chess_bsp PUBLIC "${APP_SOURCE_DIR}/BSP")
target_compile_definitions(chess_bsp PUBLIC
    BSP_IMU_BACKEND_WIT_UART=${_app_bsp_wit}
    BSP_IMU_BACKEND_SPI2_ICM42688=${_app_bsp_spi2}
)
_app_apply_compiler_flags(chess_bsp)

# ---------------------------------------------------------------------------
# 4) chess_app: RTOS port abstraction, blackboard, FSM, 7 tasks, entry
# ---------------------------------------------------------------------------
add_library(chess_app OBJECT
    "${APP_SOURCE_DIR}/App/app_shared_state.c"
    "${APP_SOURCE_DIR}/App/app_safety_fsm.c"
    "${APP_SOURCE_DIR}/App/app_tasks.c"
    "${APP_SOURCE_DIR}/App/app_entry.c"
)
target_include_directories(chess_app PUBLIC "${APP_SOURCE_DIR}/App")
target_include_directories(chess_app PRIVATE
    "${APP_SOURCE_DIR}/App"
    "${APP_SOURCE_DIR}/Protocol"
    "${APP_SOURCE_DIR}/Control"
    "${APP_SOURCE_DIR}/BSP"
)
target_compile_definitions(chess_app PRIVATE
    BSP_IMU_BACKEND_WIT_UART=${_app_bsp_wit}
    BSP_IMU_BACKEND_SPI2_ICM42688=${_app_bsp_spi2}
)
_app_apply_compiler_flags(chess_app)

# ---------------------------------------------------------------------------
# 4b) Firmware-only integration: STM32CubeF4 FreeRTOS kernel (GCC ARM_CM4F)
# ---------------------------------------------------------------------------
# The CubeMX 1 .ioc deliberately has no FreeRTOS middleware (its CMSIS_V2
# template conflicts with this repository's native seven-task App and its
# Core/Inc/FreeRTOSConfig.h).  The real kernel still comes from the installed
# STM32Cube_FW_F4 package.  Point CHESS_FIRMWARE_FREERTOS_SRC_DIR at its
# Source/ directory if the firmware is stored outside the usual locations.
if(APP_BUILD_FIRMWARE_EXE)
    if(NOT CHESS_FIRMWARE_FREERTOS_SRC_DIR)
        file(GLOB _app_fr_candidates LIST_DIRECTORIES true
            "$ENV{USERPROFILE}/STM32Cube/Repository/STM32Cube_FW_F4_*/Middlewares/Third_Party/FreeRTOS/Source"
            "D:/STM32Cube/Repository/STM32Cube_FW_F4_*/Middlewares/Third_Party/FreeRTOS/Source"
        )
        if(_app_fr_candidates)
            list(SORT _app_fr_candidates)
            list(GET _app_fr_candidates -1 CHESS_FIRMWARE_FREERTOS_SRC_DIR)
        endif()
    endif()
    set(APP_FREERTOS_SOURCE_DIR "${CHESS_FIRMWARE_FREERTOS_SRC_DIR}" CACHE PATH
        "FreeRTOS Source directory from the installed STM32Cube FW_F4 package")
    if(NOT EXISTS "${APP_FREERTOS_SOURCE_DIR}/tasks.c" OR
       NOT EXISTS "${APP_FREERTOS_SOURCE_DIR}/portable/GCC/ARM_CM4F/port.c" OR
       NOT EXISTS "${APP_FREERTOS_SOURCE_DIR}/portable/MemMang/heap_4.c")
        message(FATAL_ERROR
            "STM32CubeF4 FreeRTOS kernel not found. Install STM32Cube_FW_F4 "
            "(Repository Manager) or pass -DCHESS_FIRMWARE_FREERTOS_SRC_DIR=<...>/"
            "Middlewares/Third_Party/FreeRTOS/Source (current: '${APP_FREERTOS_SOURCE_DIR}').")
    endif()

    set(_app_freertos_includes
        "${APP_FREERTOS_SOURCE_DIR}/include"
        "${APP_FREERTOS_SOURCE_DIR}/portable/GCC/ARM_CM4F"
        "${APP_SOURCE_DIR}/Core/Inc"   # repository-owned FreeRTOSConfig.h
    )
    target_include_directories(chess_app PRIVATE ${_app_freertos_includes})
    if(CHESS_FIRMWARE_HAL_INCLUDE_DIRS)
        foreach(_app_hal_target chess_protocol chess_control chess_bsp chess_app)
            target_include_directories(${_app_hal_target} PRIVATE
                ${CHESS_FIRMWARE_HAL_INCLUDE_DIRS})
        endforeach()
    endif()

    add_library(chess_freertos OBJECT
        "${APP_FREERTOS_SOURCE_DIR}/tasks.c"
        "${APP_FREERTOS_SOURCE_DIR}/queue.c"
        "${APP_FREERTOS_SOURCE_DIR}/list.c"
        "${APP_FREERTOS_SOURCE_DIR}/portable/GCC/ARM_CM4F/port.c"
        "${APP_FREERTOS_SOURCE_DIR}/portable/MemMang/heap_4.c"
    )
    # PUBLIC so the generated executable target (whose main.c/it.c use
    # FreeRTOS.h and our FreeRTOSConfig.h) receives the same include paths.
    target_include_directories(chess_freertos PUBLIC ${_app_freertos_includes})
    set_target_properties(chess_freertos PROPERTIES
        C_STANDARD 11
        C_STANDARD_REQUIRED ON
        C_EXTENSIONS ON
        POSITION_INDEPENDENT_CODE OFF
    )
    target_compile_options(chess_freertos PRIVATE
        -fdata-sections -ffunction-sections
    )
    message(STATUS "[chess_app] FreeRTOS kernel: ${APP_FREERTOS_SOURCE_DIR}")
endif()

# ---------------------------------------------------------------------------
# 5) Core/Src/main.c for the standalone stub archive (no HAL symbols used)
# ---------------------------------------------------------------------------
if(APP_STANDALONE_ROOT)
    add_library(chess_core OBJECT
        "${APP_SOURCE_DIR}/Core/Src/main.c"
    )
    target_include_directories(chess_core PRIVATE
        "${APP_SOURCE_DIR}/Core/Inc"
        "${APP_SOURCE_DIR}/App"
        "${APP_SOURCE_DIR}/Protocol"
        "${APP_SOURCE_DIR}/Control"
        "${APP_SOURCE_DIR}/BSP"
    )
    _app_apply_compiler_flags(chess_core)

    # Standalone static archive: Protocol + Control + BSP + App + Core
    if(APP_BUILD_STUB_ARCHIVE)
        add_library(chess_ec_firmware STATIC
            $<TARGET_OBJECTS:chess_protocol>
            $<TARGET_OBJECTS:chess_control>
            $<TARGET_OBJECTS:chess_bsp>
            $<TARGET_OBJECTS:chess_app>
            $<TARGET_OBJECTS:chess_core>
        )
        set_target_properties(chess_ec_firmware PROPERTIES
            ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
            OUTPUT_NAME "chess_ec_firmware"
        )
        message(STATUS "[chess_app] IMU backend=${_app_imu_backend} layout=${_app_layout} "
                       "VOFA=${_app_vofa} archive=${CMAKE_BINARY_DIR}/libchess_ec_firmware.a")
    endif()
endif()

# ---------------------------------------------------------------------------
# CubeMX2 firmware integration (attach to the generated executable target)
# ---------------------------------------------------------------------------
function(app_attach_to_cubemx_target target_name)
    if(NOT TARGET "${target_name}")
        message(FATAL_ERROR "CubeMX2 firmware target '${target_name}' does not exist")
    endif()
    # OBJECT libraries: linking adds every Protocol/Control/BSP/App object
    # file (and the FreeRTOS kernel in firmware mode) to the generated executable.
    set(_app_firmware_libs chess_app chess_control chess_bsp chess_protocol)
    if(TARGET chess_freertos)
        # -lm is not pulled in by nano.specs; Control uses sinf/cosf/fmodf.
        list(APPEND _app_firmware_libs chess_freertos m)
    endif()
    target_link_libraries("${target_name}" PRIVATE ${_app_firmware_libs})
    target_include_directories("${target_name}" PRIVATE "${APP_SOURCE_DIR}/App")
    if(TARGET chess_freertos)
        # Generated main.c uses #ifdef USE_FREERTOS for RTOS hooks and needs
        # the same compile-time contract as the App/BSP object libraries.
        target_compile_definitions("${target_name}" PRIVATE USE_HAL_DRIVER=1 USE_FREERTOS=1)
    endif()
    if(ARM_NONE_EABI_OBJCOPY OR CMAKE_OBJCOPY)
        set(_objcopy "${CMAKE_OBJCOPY}")
        if(NOT _objcopy)
            set(_objcopy "${ARM_NONE_EABI_OBJCOPY}")
        endif()
        add_custom_command(TARGET "${target_name}" POST_BUILD
            COMMAND "${_objcopy}" -O binary "$<TARGET_FILE:${target_name}>" "$<TARGET_FILE_DIR:${target_name}>/${target_name}.bin"
            COMMAND "${_objcopy}" -O ihex   "$<TARGET_FILE:${target_name}>" "$<TARGET_FILE_DIR:${target_name}>/${target_name}.hex"
            COMMENT "Generating ${target_name}.bin and ${target_name}.hex"
        )
    endif()
    if(CMAKE_SIZE)
        add_custom_command(TARGET "${target_name}" POST_BUILD
            COMMAND "${CMAKE_SIZE}" --format=berkeley "$<TARGET_FILE:${target_name}>"
            COMMENT "Firmware memory usage (arm-none-eabi-size)"
        )
    endif()
    message(STATUS "[chess_app] attached to CubeMX firmware target '${target_name}' "
                   "IMU=${_app_imu_backend} layout=${_app_layout} VOFA=${_app_vofa}")
endfunction()

# Inside a CubeMX-generated root CMakeLists.txt the executable target is
# normally named ${CMAKE_PROJECT_NAME} and already exists at include() time.
if(APP_BUILD_FIRMWARE_EXE)
    set(APP_FIRMWARE_TARGET "${CMAKE_PROJECT_NAME}" CACHE STRING "CubeMX2 firmware executable target")
    if(TARGET "${APP_FIRMWARE_TARGET}")
        app_attach_to_cubemx_target("${APP_FIRMWARE_TARGET}")
    else()
        message(FATAL_ERROR
            "APP_BUILD_FIRMWARE_EXE=ON but no firmware target '${APP_FIRMWARE_TARGET}' exists yet. "
            "Generate the project with STM32CubeMX 1/2 (HAL + CMSIS and, for firmware, "
            "STM32CubeF4 FreeRTOS sources), then include cmake/user_app.cmake after "
            "add_executable() or pass -DAPP_FIRMWARE_TARGET=<target>.")
    endif()
elseif(NOT APP_STANDALONE_ROOT AND TARGET "${CMAKE_PROJECT_NAME}")
    # Transparent attach when this file is included at the end of a generated root.
    app_attach_to_cubemx_target("${CMAKE_PROJECT_NAME}")
endif()
