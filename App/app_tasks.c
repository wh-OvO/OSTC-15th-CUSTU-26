/**
 * @file app_tasks.c
 * @brief Seven-task real-time application implementation.
 *
 * Task priority / period / stack (words):
 *   Task_Safety     REALTIME(5)      10 ms   512   HMI debounce, ADC, CAN health, FSM
 *   Task_Control    HIGH(4)           5 ms  1024   encoder -> cascade control -> PWM
 *   Task_IMU_Odom   ABOVE_NORMAL(3)   5 ms  1024   IMU (+Mahony for SPI2) + odometry
 *   Task_Comm_Rx    ABOVE_NORMAL(3)   5 ms   768   CAN1 RX + optional USART1 backup
 *   Task_Comm_Tx    NORMAL(2)        10 ms   512   0x201/202/203/204 feedback
 *   Task_Logic_FSM  NORMAL(2)        20 ms   768   keys/team/buzzer/status LED
 *   Task_HMI_Debug  LOW(1)           50 ms   512   D2 heartbeat, optional I2C recovery, VOFA+
 */
#include "app_tasks.h"

#include <string.h>

#include "app_config.h"
#include "app_rtos_port.h"
#include "app_shared_state.h"
#include "app_safety_fsm.h"

#include "bsp_board.h"
#include "diag/bsp_dwt_diag.h"
#include "comm_hal/bsp_can1.h"
#include "comm_hal/bsp_uart_comm.h"
#include "encoder/bsp_encoder.h"
#include "hmi/bsp_hmi.h"
#include "hmi/bsp_i2c_recovery.h"
#include "imu/bsp_imu.h"
#include "motor_driver/bsp_motor_at8236.h"
#include "power_adc/bsp_power_adc.h"

#include "pid/cascade_chassis_ctrl.h"
#include "estimator/attitude_mahony.h"
#include "protocol_can.h"
#include "protocol_uart.h"
#include "protocol_vofa.h"

#if APP_ENABLE_DWT_PROFILE
#define APP_PROF_BEGIN() uint32_t _app_prof_t0 = bsp_dwt_begin()
#define APP_PROF_END(slot) bsp_dwt_end((slot), _app_prof_t0)
#else
#define APP_PROF_BEGIN() do { } while (0)
#define APP_PROF_END(slot) do { (void)(slot); } while (0)
#endif

#ifdef USE_FREERTOS
#include "app_entry.h"
#endif

/* ========================================================================== */
/* Small numeric helpers (finite-safe; no dependency on libm rounding)         */
/* ========================================================================== */

static int16_t task_sat_i16(float value)
{
    if (!(value == value)) {
        return 0;
    }
    if (value >= 32767.0f) {
        return (int16_t)32767;
    }
    if (value <= -32768.0f) {
        return (int16_t)-32768;
    }
    return (int16_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static int16_t task_wrap_i16(float value)
{
    int32_t rounded;

    if (!(value == value)) {
        return 0;
    }
    if (value > 2147483000.0f) {
        value = 2147483000.0f;
    } else if (value < -2147483000.0f) {
        value = -2147483000.0f;
    }
    rounded = (int32_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
    return (int16_t)(uint16_t)((uint32_t)rounded & 0xFFFFU);
}

static float task_clampf(float value, float lo, float hi)
{
    if (!(value == value)) {
        return 0.0f;
    }
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

static uint8_t task_motion_state_allows_drive(uint8_t state)
{
    /* Only ARMED_RUN may drive. STALL_PROTECT is a latched active-brake state. */
    return (state == (uint8_t)PROTO_FSM_ARMED_RUN) ? 1U : 0U;
}

/* ========================================================================== */
/* 1. Task_Safety                                                             */
/* ========================================================================== */

static uint8_t g_saf_can_was_off;
static uint8_t g_saf_can_try_now;
static uint32_t g_saf_can_last_try_ms;
static uint32_t g_saf_can_events;
static uint32_t g_saf_can_attempts;
static uint32_t g_saf_can_success;
static uint32_t g_saf_can_failure;

void app_task_safety_step(uint32_t now_ms)
{
    bsp_hmi_state_t hs;
    app_hmi_snapshot_t raw;
    bsp_power_adc_data_t adc;
    app_power_snapshot_t pwr;
    app_system_health_t health;
    app_safety_snapshot_t safe;
    uint8_t bus_off;
    uint8_t i;
    APP_PROF_BEGIN();

    app_shared_diag_add(APP_DIAG_SAFETY_STEP, 1U);

    /* --- HMI debounce / edge events (10 ms sampling) --- */
    bsp_hmi_poll();
    memset(&raw, 0, sizeof(raw));
    if (bsp_hmi_get_state(&hs) == BSP_OK) {
        raw.initialized = hs.initialized;
        raw.estop_active = hs.estop_active;
        raw.start_pressed = hs.start_pressed;
        raw.k1_pressed = hs.k1_pressed;
        raw.team_local_white = hs.team_is_white;
        raw.start_press_count = hs.start_press_count;
        raw.k1_press_count = hs.k1_press_count;
        raw.poll_count = hs.poll_count;
    } else {
        /* Conservative: HMI unavailable is treated as emergency stop. */
        raw.initialized = 0U;
        raw.estop_active = 1U;
    }
    raw.timestamp_ms = now_ms;
    app_shared_set_hmi(&raw);

    /* --- 3S battery / current snapshot --- */
    memset(&adc, 0, sizeof(adc));
    memset(&pwr, 0, sizeof(pwr));
    if (bsp_power_adc_get(&adc) == BSP_OK) {
        pwr.vbat_mv = adc.vbat_mv;
        pwr.vbat_volts = adc.vbat_volts;
        for (i = 0U; i < 4U; i++) {
            pwr.currents_a[i] = adc.currents_a[i];
        }
        pwr.sample_count = adc.sample_count;
        pwr.valid = adc.valid;
        pwr.low_voltage = adc.low_voltage;
    }
    pwr.timestamp_ms = now_ms;
    app_shared_set_power(&pwr);

    /* --- CAN1 Bus-Off detection and rate-limited automatic recovery --- */
    memset(&health, 0, sizeof(health));
    bus_off = bsp_can1_is_bus_off();
    if (bus_off != 0U) {
        if (g_saf_can_was_off == 0U) {
            g_saf_can_events++;
            g_saf_can_try_now = 1U;
            g_saf_can_was_off = 1U;
        }
        if ((g_saf_can_try_now != 0U) ||
            ((uint32_t)(now_ms - g_saf_can_last_try_ms) >= APP_CAN_RECOVERY_RETRY_MS)) {
            bsp_status_t rst;
            g_saf_can_try_now = 0U;
            g_saf_can_last_try_ms = now_ms;
            g_saf_can_attempts++;
            rst = bsp_can1_recover_bus_off();
            if ((rst == BSP_OK) && (bsp_can1_is_bus_off() == 0U)) {
                g_saf_can_success++;
            } else {
                g_saf_can_failure++;
            }
        }
    } else {
        g_saf_can_was_off = 0U;
    }
    health.can_busoff_events = g_saf_can_events;
    health.can_recovery_attempts = g_saf_can_attempts;
    health.can_recovery_successes = g_saf_can_success;
    health.can_recovery_failures = g_saf_can_failure;
    health.can_bus_off = bsp_can1_is_bus_off();
    app_shared_set_health(&health);

    /* --- Safety / execution FSM --- */
    app_safety_fsm_step(now_ms);

    /* --- Hard backstop: brake immediately in every non-driving state --- */
    app_shared_get_safety(&safe);
    if (task_motion_state_allows_drive(safe.fsm_state) == 0U) {
        (void)bsp_motor_brake_all();
    }
    APP_PROF_END(BSP_DWT_SLOT_SAFETY);
}

static void task_entry_loop_safety(void)
{
#ifdef USE_FREERTOS
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app_task_safety_step(app_rtos_now_ms());
        app_entry_note_stack_watermark(0U);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_SAFETY_MS));
    }
#endif
}

void app_task_entry_safety(void *argument)
{
    (void)argument;
    task_entry_loop_safety();
}

/* ========================================================================== */
/* 2. Task_Control                                                            */
/* ========================================================================== */

static chassis_ctrl_t g_ctrl;
static app_motion_snapshot_t g_motion;

static void control_publish_inactive(uint32_t now_ms)
{
    app_host_snapshot_t host;
    uint8_t stall_mask;
    uint8_t i;

    (void)chassis_ctrl_reset(&g_ctrl);
    (void)bsp_motor_brake_all();
    /* Keep the persistent confirmed-stall latch visible in the motion snapshot
     * while braking; it clears only when Task_Safety accepts CLEAR_FAULT. */
    app_shared_get_host(&host);
    stall_mask = (uint8_t)(host.stall_latched_mask & (uint8_t)PROTO_STALL_ALL);
    g_motion.timestamp_ms = now_ms;
    g_motion.update_count++;
    g_motion.tick_count = g_ctrl.tick_count;
    g_motion.active_ctrl_flags = 0U;
    g_motion.control_active = 0U;
    g_motion.yaw_lock_active = 0U;
    g_motion.stall_mask = stall_mask;
    g_motion.stall_derated = 0U;
    g_motion.stall_latched = (stall_mask != 0U) ? 1U : 0U;
    g_motion.vx_eff_m_s = 0.0f;
    g_motion.vy_eff_m_s = 0.0f;
    g_motion.wz_eff_rad_s = 0.0f;
    for (i = 0U; i < APP_WHEEL_COUNT; i++) {
        g_motion.rpm_target[i] = 0.0f;
        g_motion.pwm_out_pct[i] = 0.0f;
        g_motion.pwm_duty[i] = 0.0f;
    }
    app_shared_set_motion(&g_motion);
}

void app_task_control_step(uint32_t now_ms)
{
    app_encoder_snapshot_t enc;
    app_safety_snapshot_t safe;
    app_host_snapshot_t host;
    app_odom_snapshot_t odom;
    app_power_snapshot_t pwr;
    app_motion_snapshot_t out;
    chassis_ctrl_input_t in;
    bsp_status_t enc_st;
    uint32_t gen0;
    uint32_t cmd_age;
    uint8_t host_allows_drive;
    uint8_t i;
    APP_PROF_BEGIN();

    app_shared_diag_add(APP_DIAG_CONTROL_STEP, 1U);

    /* 1) Sample the four quadrature encoders at exactly 200 Hz. */
    memset(&enc, 0, sizeof(enc));
    enc_st = bsp_encoder_update_all(APP_CONTROL_DT_S);
    if (enc_st != BSP_OK) {
        g_motion.error_count++;
        app_shared_diag_add(APP_DIAG_CONTROL_ERROR, 1U);
    }
    enc.update_count++;
    enc.timestamp_ms = now_ms;
    for (i = 0U; i < APP_WHEEL_COUNT; i++) {
        bsp_encoder_wheel_t w;
        if (bsp_encoder_get_wheel(i, &w) == BSP_OK) {
            enc.rpm[i] = w.rpm;
            enc.omega_rad_s[i] = w.omega_rad_s;
            enc.valid_mask |= (uint8_t)(1U << i);
        }
    }
    app_shared_set_encoder(&enc);

    /* 2) Only ARMED_RUN may drive the power stage. STALL_PROTECT is a latched
     *    active-brake state; the host stall latch is owned by Task_Safety's
     *    CLEAR_FAULT path. */
    app_shared_get_safety(&safe);
    app_shared_get_host(&host);
    gen0 = host.brake_gen;
    if ((host.stall_latched_mask == 0U) && (g_ctrl.stall_latched != 0U)) {
        /* CLEAR_FAULT accepted by Safety cleared the persistent stall latch:
         * drop the controller's local trip so a later fresh enable is clean.
         * (While disarmed the gate below only calls control_publish_inactive,
         * which also resets the controller.) */
        (void)chassis_ctrl_reset(&g_ctrl);
    }
    host_allows_drive = ((host.have_cmd_base_vel != 0U) &&
                         (host.stop_latched == 0U) &&
                         (host.soft_estop_source == 0U) &&
                         (host.soft_estop_pending == 0U) &&
                         (host.stall_latched_mask == 0U) &&
                         (g_ctrl.stall_latched == 0U) &&
                         ((host.cmd_base_vel.ctrl_flags & (uint8_t)PROTO_CTRL_ENABLE) != 0U) &&
                         ((host.cmd_base_vel.ctrl_flags & (uint8_t)PROTO_CTRL_SOFT_ESTOP) == 0U)) ? 1U : 0U;
#if (APP_CMD_VEL_TIMEOUT_MS > 0U)
    cmd_age = (uint32_t)(now_ms - host.last_cmd_vel_ms);
    if ((host.cmd_vel_fresh_seen == 0U) ||
        (cmd_age >= 0x80000000UL) ||
        (cmd_age >= (uint32_t)APP_CMD_VEL_TIMEOUT_MS)) {
        host_allows_drive = 0U;
    }
#else
    cmd_age = 0U;
    (void)cmd_age;
#endif
    /* EXTRA-COAST + P0-1 dual-check: if FSM is non-driving OR a stop/estop/
     * timeout already occurred between Safety ticks (odd 5 ms Control tick),
     * reset controller and apply active BRAKE immediately instead of COAST. */
    if ((task_motion_state_allows_drive(safe.fsm_state) == 0U) || (host_allows_drive == 0U)) {
        control_publish_inactive(now_ms);
        APP_PROF_END(BSP_DWT_SLOT_CONTROL);
        return;
    }
    app_shared_get_odom(&odom);
    app_shared_get_power(&pwr);

    memset(&in, 0, sizeof(in));
    in.vx_cmd = (float)host.cmd_base_vel.vx_mm_s * 0.001f;
    in.vy_cmd = (float)host.cmd_base_vel.vy_mm_s * 0.001f;
    in.wz_cmd = (float)host.cmd_base_vel.wz_mrad_s * 0.001f;
    in.ctrl_flags = host.cmd_base_vel.ctrl_flags;
    /* 0x102 is an odometry correction (consumed by Task_IMU_Odom), so the
     * outer visual PID trim is intentionally left disengaged here. */
    in.vision_closed_loop = 0U;
    in.err_x = 0.0f;
    in.err_y = 0.0f;
    in.err_yaw = 0.0f;
    in.target_yaw = (host.have_yaw_param != 0U) ? ((float)host.yaw_param.target_yaw_mrad * 0.001f) : 0.0f;
    in.meas_yaw = odom.yaw_rad;
    in.max_pwm_pct = (host.have_yaw_param != 0U) ? (float)host.yaw_param.max_pwm_pct : 100.0f;
    in.accel_limit = (host.have_yaw_param != 0U) ? ((float)host.yaw_param.accel_limit_dm_s2 * 0.1f) : 0.0f;
    for (i = 0U; i < APP_WHEEL_COUNT; i++) {
        in.wheel_rpm[i] = ((enc.valid_mask & (uint8_t)(1U << i)) != 0U) ? enc.rpm[i] : 0.0f;
        in.phase_current_a[i] = (pwr.valid != 0U) ? pwr.currents_a[i] : 0.0f;
    }

    chassis_ctrl_step(&g_ctrl, &in);

    out = g_motion;
    out.timestamp_ms = now_ms;
    out.update_count++;
    out.tick_count = g_ctrl.tick_count;
    out.active_ctrl_flags = in.ctrl_flags;
    out.target_yaw_rad = in.target_yaw;
    out.max_pwm_pct = in.max_pwm_pct;
    out.accel_limit_m_s2 = in.accel_limit;
    out.yaw_lock_active = ((in.ctrl_flags & (uint8_t)PROTO_CTRL_YAW_LOCK) != 0U) ? 1U : 0U;
    out.vx_eff_m_s = g_ctrl.vx_eff;
    out.vy_eff_m_s = g_ctrl.vy_eff;
    out.wz_eff_rad_s = g_ctrl.wz_eff;
    out.stall_mask = g_ctrl.stall_mask;
    out.stall_derated = 0U;              /* legacy derate field: always 0 in strict mode */
    out.stall_latched = g_ctrl.stall_latched;
    out.control_active = (g_ctrl.stall_latched != 0U) ? 0U : 1U;

    for (i = 0U; i < APP_WHEEL_COUNT; i++) {
        float pct = g_ctrl.pwm_out[i];
        float duty;
        out.rpm_target[i] = g_ctrl.rpm_target[i];
        if (!(pct == pct)) {
            pct = 0.0f;
            out.error_count++;
            app_shared_diag_add(APP_DIAG_CONTROL_ERROR, 1U);
        }
        pct = task_clampf(pct, -100.0f, 100.0f);
        duty = pct * 0.01f;
        out.pwm_out_pct[i] = pct;
        out.pwm_duty[i] = duty;
    }

    if (g_ctrl.stall_latched != 0U) {
        /* Confirmed wheel stall: App-level persistent revoke + active BRAKE on
         * all four wheels (AT8236 BRAKE, IN1=IN2=1). Nothing is written to the
         * duty path. app_shared_latch_stall() atomically clears velocity,
         * ENABLE and the motion-fresh flag, sets stop_latched and bumps
         * brake_gen; only an accepted CLEAR_FAULT + pure-ENABLE handshake can
         * re-enable afterwards. */
        app_shared_latch_stall(g_ctrl.stall_mask);
        (void)bsp_motor_brake_all();
        app_shared_diag_add(APP_DIAG_STALL_BRAKE_LATCH, 1U);
        g_motion = out;
        app_shared_set_motion(&g_motion);
        APP_PROF_END(BSP_DWT_SLOT_CONTROL);
        return;
    }

    /* Terminal preemption guard (brake_gen + live FSM/host re-check inside a
     * short critical section): if Task_Safety or Comm_Rx commanded a stop/brake
     * while Task_Control was computing, abort PWM writes and actively brake. */
    {
        app_critical_state_t crit;
        app_safety_snapshot_t safe_now;
        app_host_snapshot_t host_now;
        uint8_t commit_ok = 1U;
        uint32_t commit_now_ms;
#ifdef USE_FREERTOS
        commit_now_ms = app_rtos_now_ms();
#else
        commit_now_ms = now_ms;
#endif
        crit = app_critical_enter();
        app_shared_get_safety(&safe_now);
        app_shared_get_host(&host_now);
        if ((host_now.brake_gen != gen0) ||
            (task_motion_state_allows_drive(safe_now.fsm_state) == 0U) ||
            (host_now.stop_latched != 0U) ||
            (host_now.soft_estop_source != 0U) ||
            (host_now.soft_estop_pending != 0U) ||
            ((host_now.cmd_base_vel.ctrl_flags & (uint8_t)PROTO_CTRL_ENABLE) == 0U) ||
            ((host_now.cmd_base_vel.ctrl_flags & (uint8_t)PROTO_CTRL_SOFT_ESTOP) != 0U)) {
            commit_ok = 0U;
        }
#if (APP_CMD_VEL_TIMEOUT_MS > 0U)
        else {
            uint32_t age_now = (uint32_t)(commit_now_ms - host_now.last_cmd_vel_ms);
            if ((host_now.cmd_vel_fresh_seen == 0U) ||
                (age_now >= 0x80000000UL) ||
                (age_now >= (uint32_t)APP_CMD_VEL_TIMEOUT_MS)) {
                commit_ok = 0U;
            }
        }
#endif
        if (commit_ok != 0U) {
            for (i = 0U; i < APP_WHEEL_COUNT; i++) {
                if (bsp_motor_set_duty(i, out.pwm_duty[i]) != BSP_OK) {
                    out.error_count++;
                    app_shared_diag_add(APP_DIAG_CONTROL_ERROR, 1U);
                }
            }
        } else {
            (void)bsp_motor_brake_all();
        }
        app_critical_exit(crit);

        if (commit_ok == 0U) {
            app_shared_diag_add(APP_DIAG_CONTROL_BRAKE_ABORT, 1U);
            control_publish_inactive(commit_now_ms);
            APP_PROF_END(BSP_DWT_SLOT_CONTROL);
            return;
        }
    }

    g_motion = out;
    app_shared_set_motion(&g_motion);
    APP_PROF_END(BSP_DWT_SLOT_CONTROL);
}

static void task_entry_loop_control(void)
{
#ifdef USE_FREERTOS
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app_task_control_step(app_rtos_now_ms());
        app_entry_note_stack_watermark(1U);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_CONTROL_MS));
    }
#endif
}

void app_task_entry_control(void *argument)
{
    (void)argument;
    task_entry_loop_control();
}

/* ========================================================================== */
/* 3. Task_IMU_Odom                                                           */
/* ========================================================================== */

static mecanum_model_t g_model;
static odom_t g_odom;
static app_odom_snapshot_t g_odom_snap;
static uint8_t g_imu_ever_valid;
static uint8_t g_imu_stale_tracking;
static uint32_t g_imu_stale_since_ms;
static uint8_t g_imu_fault;
static uint32_t g_odom_vision_count;
static uint32_t g_odom_reset_count;

#if (APP_IMU_BACKEND_ID == 2U)
static mahony_t g_mahony;
static uint8_t g_mahony_ready;
static uint32_t g_mahony_calib_count;
static float g_mahony_calib[APP_MAHONY_CALIB_SAMPLES * 3U];
static uint32_t g_mahony_last_sample_count;
#endif

void app_task_imu_odom_step(uint32_t now_ms)
{
    bsp_imu_data_t raw;
    bsp_status_t st;
    app_imu_snapshot_t isn;
    app_encoder_snapshot_t enc;
    app_odom_snapshot_t os;
    odom_input_t oi;
    proto_cmd_vision_trim_t vis;
    uint8_t raw_valid;
    uint8_t odom_yaw_valid = 0U;
    uint8_t odom_gz_valid = 0U;
    float odom_yaw = 0.0f;
    float odom_gz = 0.0f;
    uint8_t reset_evt;
    uint8_t vis_evt;
    uint8_t i;
    APP_PROF_BEGIN();

    app_shared_diag_add(APP_DIAG_IMU_STEP, 1U);

    memset(&raw, 0, sizeof(raw));
    st = bsp_imu_read(&raw);
    raw_valid = ((st == BSP_OK) && (raw.valid != 0U)) ? 1U : 0U;

    memset(&isn, 0, sizeof(isn));
    isn.backend = bsp_imu_backend_selected();
    isn.valid = raw_valid;
    isn.ax = raw.ax;
    isn.ay = raw.ay;
    isn.az = raw.az;
    isn.raw_gz_rad_s = raw.gz;
    isn.sample_count = raw.sample_count;
    isn.err_cnt = raw.err_cnt;
    isn.timestamp_ms = raw.timestamp_ms;

#if (APP_IMU_BACKEND_ID == 2U)
    /* ---- SPI2 ICM-42688-P: stationary gyro calibration + Mahony 6-axis ---- */
    if ((raw_valid != 0U) && (raw.sample_count != g_mahony_last_sample_count)) {
        g_mahony_last_sample_count = raw.sample_count;
        if (g_mahony_ready == 0U) {
            if (g_mahony_calib_count < APP_MAHONY_CALIB_SAMPLES) {
                g_mahony_calib[g_mahony_calib_count * 3U + 0U] = raw.gx;
                g_mahony_calib[g_mahony_calib_count * 3U + 1U] = raw.gy;
                g_mahony_calib[g_mahony_calib_count * 3U + 2U] = raw.gz;
                g_mahony_calib_count++;
            }
            if (g_mahony_calib_count >= APP_MAHONY_CALIB_SAMPLES) {
                mahony_calibrate_gyro(&g_mahony, g_mahony_calib, g_mahony_calib_count);
                g_mahony_ready = 1U;
            }
        } else {
            (void)mahony_update(&g_mahony, raw.ax, raw.ay, raw.az, raw.gx, raw.gy, raw.gz, APP_MAHONY_DT_S);
            app_shared_diag_add(APP_DIAG_IMU_SAMPLE, 1U);
        }
    }
    if (g_mahony_ready != 0U) {
        isn.mahony_active = 1U;
        isn.mahony_yaw_rad = g_mahony.yaw;
        isn.yaw_rad = g_mahony.yaw;
        isn.roll_rad = g_mahony.roll;
        isn.pitch_rad = g_mahony.pitch;
        isn.gx = g_mahony.gyro_corrected[0];
        isn.gy = g_mahony.gyro_corrected[1];
        isn.gz = g_mahony.gyro_corrected[2];
        isn.yaw_rate_rad_s = g_mahony.yaw_rate;
        if (raw_valid != 0U) {
            odom_yaw = g_mahony.yaw;
            odom_gz = g_mahony.yaw_rate;
            odom_yaw_valid = 1U;
            odom_gz_valid = 1U;
        }
    }
    isn.fused_valid = ((raw_valid != 0U) && (g_mahony_ready != 0U)) ? 1U : 0U;
#else
    /* ---- WIT WT901C/HWT101 UART module: angles already fused on module ---- */
    isn.mahony_active = 0U;
    isn.yaw_rad = raw.yaw_rad;
    isn.mahony_yaw_rad = raw.yaw_rad;
    isn.roll_rad = raw.roll_rad;
    isn.pitch_rad = raw.pitch_rad;
    isn.gx = raw.gx;
    isn.gy = raw.gy;
    isn.gz = raw.gz;
    isn.yaw_rate_rad_s = raw.gz;
    isn.fused_valid = raw_valid;
    if (raw_valid != 0U) {
        odom_yaw = raw.yaw_rad;
        odom_gz = raw.gz;
        odom_yaw_valid = 1U;
        odom_gz_valid = 1U;
    }
#endif

    /* Valid -> invalid persistence fault (never latches when no IMU is fitted yet). */
    if (raw_valid != 0U) {
        g_imu_ever_valid = 1U;
        g_imu_stale_tracking = 0U;
        g_imu_fault = 0U;
    } else if (g_imu_ever_valid != 0U) {
        if (g_imu_stale_tracking == 0U) {
            g_imu_stale_tracking = 1U;
            g_imu_stale_since_ms = now_ms;
        } else if ((uint32_t)(now_ms - g_imu_stale_since_ms) > APP_IMU_FAULT_TIMEOUT_MS) {
            g_imu_fault = 1U;
        }
    }
    isn.imu_fault = g_imu_fault;
    app_shared_set_imu(&isn);

    /* ---- Atomic one-shot odometry events ---- */
    reset_evt = app_shared_take_reset_odom_event();
    memset(&vis, 0, sizeof(vis));
    vis_evt = app_shared_take_vision_event(&vis);
    if (reset_evt != 0U) {
        odom_reset(&g_odom, 0.0f, 0.0f, 0.0f);
        g_odom_reset_count++;
    }
    if (vis_evt != 0U) {
        if ((vis.vis_mode == (uint8_t)PROTO_VIS_MODE_REL_ALIGN) ||
            (vis.vis_mode == (uint8_t)PROTO_VIS_MODE_ABS_ODOM_RESET)) {
            odom_apply_vision(&g_odom,
                              (float)vis.err_x_mm * 0.001f,
                              (float)vis.err_y_mm * 0.001f,
                              (float)vis.err_yaw_mrad * 0.001f,
                              vis.vis_mode);
            g_odom_vision_count++;
        }
    }

    /* ---- Four-wheel forward kinematics + IMU Yaw fused local odometry ---- */
    app_shared_get_encoder(&enc);
    memset(&oi, 0, sizeof(oi));
    for (i = 0U; i < APP_WHEEL_COUNT; i++) {
        oi.wheel_omega[i] = ((enc.valid_mask & (uint8_t)(1U << i)) != 0U) ? enc.omega_rad_s[i] : 0.0f;
    }
    oi.imu_yaw = odom_yaw;
    oi.imu_gz = odom_gz;
    oi.dt = APP_CONTROL_DT_S;
    oi.imu_yaw_valid = odom_yaw_valid;
    oi.imu_gz_valid = odom_gz_valid;
    odom_update(&g_odom, &g_model, &oi);

    os = g_odom_snap;
    os.x_m = g_odom.x;
    os.y_m = g_odom.y;
    os.yaw_rad = g_odom.yaw;
    os.vx_m_s = g_odom.vx;
    os.vy_m_s = g_odom.vy;
    os.wz_rad_s = g_odom.wz_wheel;
    os.vx_world_m_s = g_odom.vx_world;
    os.vy_world_m_s = g_odom.vy_world;
    os.imu_yaw_rad = odom_yaw;
    os.imu_gz_rad_s = odom_gz;
    os.last_vision_dx_m = g_odom.last_vision_dx;
    os.last_vision_dy_m = g_odom.last_vision_dy;
    os.last_vision_dyaw_rad = g_odom.last_vision_dyaw;
    os.odom_flags = g_odom.flags;
    os.imu_yaw_valid = odom_yaw_valid;
    os.imu_gz_valid = odom_gz_valid;
    os.valid = 1U;
    os.timestamp_ms = now_ms;
    os.update_count = g_odom.update_count;
    os.vision_applied_count = g_odom_vision_count;
    os.reset_count = g_odom_reset_count;
    g_odom_snap = os;
    app_shared_set_odom(&g_odom_snap);
    APP_PROF_END(BSP_DWT_SLOT_IMU_ODOM);
}

static void task_entry_loop_imu_odom(void)
{
#ifdef USE_FREERTOS
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app_task_imu_odom_step(app_rtos_now_ms());
        app_entry_note_stack_watermark(2U);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_IMU_MS));
    }
#endif
}

void app_task_entry_imu_odom(void *argument)
{
    (void)argument;
    task_entry_loop_imu_odom();
}

/* ========================================================================== */
/* 4. Task_Comm_Rx                                                            */
/* ========================================================================== */

static proto_uart_parser_t g_uart_parser;

/* Returns 1 only for a syntactically/semantically valid 0x101..0x104 frame.
 * Heartbeat timestamps are refreshed exclusively inside the 0x101/0x104
 * appliers, so invalid/other frames can never feed the watchdog. */
static uint8_t comm_rx_dispatch(uint16_t std_id, const uint8_t *data, uint8_t dlc,
                                uint32_t rx_ts_ms)
{
    if ((data == NULL) || (dlc != (uint8_t)PROTO_CAN_DLC)) {
        return 0U;
    }
    switch (std_id) {
    case PROTO_ID_CMD_BASE_VEL: {
        proto_cmd_base_vel_t msg;
        if (proto_can_unpack_cmd_base_vel(data, (size_t)dlc, &msg) == PROTO_OK) {
            /* All same-batch / cross-batch / cross-task precedence is persisted
             * in the shared host snapshot (app_shared_apply_cmd_base_vel). */
            app_shared_apply_cmd_base_vel(&msg, rx_ts_ms);
            app_shared_diag_add(APP_DIAG_RX_CMD_101, 1U);
            return 1U;
        }
        break;
    }
    case PROTO_ID_CMD_VISION_TRIM: {
        proto_cmd_vision_trim_t msg;
        if (proto_can_unpack_cmd_vision_trim(data, (size_t)dlc, &msg) == PROTO_OK) {
            app_shared_apply_vision_trim(&msg, rx_ts_ms);
            app_shared_diag_add(APP_DIAG_RX_VISION_102, 1U);
            return 1U;
        }
        break;
    }
    case PROTO_ID_CMD_YAW_PARAM: {
        proto_cmd_yaw_param_t msg;
        if (proto_can_unpack_cmd_yaw_param(data, (size_t)dlc, &msg) == PROTO_OK) {
            app_shared_apply_yaw_param(&msg, rx_ts_ms);
            app_shared_diag_add(APP_DIAG_RX_YAW_103, 1U);
            return 1U;
        }
        break;
    }
    case PROTO_ID_CMD_HOST_SYNC: {
        proto_cmd_host_sync_t msg;
        if (proto_can_unpack_cmd_host_sync(data, (size_t)dlc, &msg) == PROTO_OK) {
            app_shared_apply_host_sync(&msg, rx_ts_ms);
            app_shared_diag_add(APP_DIAG_RX_HOST_104, 1U);
            return 1U;
        }
        break;
    }
    default:
        break;
    }
    return 0U;
}

void app_task_comm_rx_step(uint32_t now_ms)
{
    bsp_can1_frame_t f;
    uint32_t guard = 0U;
    uint32_t valid_n = 0U;
    uint32_t invalid_n = 0U;
    uint8_t buf[32];
    uint32_t n;
    uint32_t i;
    APP_PROF_BEGIN();

    /* One drain call = one ingestion batch. Every frame below shares this
     * rx_batch_id; stop-revoke and pure-enable handshakes are accepted only
     * from strictly later batches, regardless of how Task_Safety preempts. */
    app_shared_begin_rx_batch();

    /* Primary channel: CAN1. Bound the work per activation so RX can never
     * starve Task_Control even under a flood. */
    while ((guard < 64U) && (bsp_can1_receive(&f) != 0U)) {
        /* Convert CAN ISR HAL_GetTick() (TIM6) age into the FreeRTOS now_ms
         * (SysTick) clock domain so TIM6/SysTick boot-time offset never causes
         * false timeout or future-timestamp rejection. */
        uint32_t hal_now = HAL_GetTick();
        uint32_t q_age = (uint32_t)(hal_now - f.timestamp_ms);
        uint32_t rx_ts = (q_age < 0x80000000UL) ? (uint32_t)(now_ms - q_age) : now_ms;
        guard++;
        app_shared_diag_add(APP_DIAG_RX_CAN_FRAME, 1U);
        if (comm_rx_dispatch(f.std_id, f.data, f.dlc, rx_ts) != 0U) {
            valid_n++;
        } else {
            invalid_n++;
        }
    }
    if (valid_n != 0U) {
        app_shared_diag_add(APP_DIAG_RX_CAN_VALID, valid_n);
    }
    if (invalid_n != 0U) {
        app_shared_diag_add(APP_DIAG_RX_CAN_INVALID, invalid_n);
    }

#if APP_ENABLE_UART1_BACKUP
    /* Optional backup channel: USART1 framed binary (same IDs/payloads + CRC). */
    n = bsp_uart1_read(buf, (uint32_t)sizeof(buf));
    if (n > (uint32_t)sizeof(buf)) {
        n = (uint32_t)sizeof(buf);
    }
    for (i = 0U; i < n; i++) {
        proto_uart_frame_t uf;
        if (proto_uart_parser_feed(&g_uart_parser, buf[i], &uf)) {
            if (comm_rx_dispatch(uf.id, uf.payload, uf.dlc, now_ms) != 0U) {
                app_shared_diag_add(APP_DIAG_RX_UART_VALID, 1U);
            } else {
                app_shared_diag_add(APP_DIAG_RX_UART_INVALID, 1U);
            }
        }
    }
#endif
    APP_PROF_END(BSP_DWT_SLOT_COMM_RX);
}

static void task_entry_loop_comm_rx(void)
{
#ifdef USE_FREERTOS
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app_task_comm_rx_step(app_rtos_now_ms());
        app_entry_note_stack_watermark(3U);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_COMM_RX_MS));
    }
#endif
}

void app_task_entry_comm_rx(void *argument)
{
    (void)argument;
    task_entry_loop_comm_rx();
}

/* ========================================================================== */
/* 5. Task_Comm_Tx                                                            */
/* ========================================================================== */

static uint8_t g_tx_fast_started;
static uint8_t g_tx_204_started;
static uint32_t g_tx_last_fast_ms;
static uint32_t g_tx_last_204_ms;
static uint32_t g_tx_last_event_seq;
static uint32_t g_tx_last_204_sig;
static uint8_t g_tx_seq_201;

static uint8_t comm_tx_send(uint16_t std_id, const uint8_t payload[PROTO_CAN_DLC])
{
    if (bsp_can1_send(std_id, payload, (uint8_t)PROTO_CAN_DLC) != BSP_OK) {
        app_shared_diag_add(APP_DIAG_TX_FAIL, 1U);
        return 0U;
    }
    return 1U;
}

static void comm_tx_send_odom(const app_odom_snapshot_t *odom, uint32_t now_ms)
{
    proto_fb_odom_t msg;
    uint8_t payload[PROTO_CAN_DLC];

    (void)now_ms;
    msg.x_mm = task_wrap_i16(odom->x_m * 1000.0f);
    msg.y_mm = task_wrap_i16(odom->y_m * 1000.0f);
    msg.yaw_mrad = task_sat_i16(odom->yaw_rad * 1000.0f);
    msg.odom_flags = odom->odom_flags;
    msg.seq = g_tx_seq_201;
    if ((proto_can_pack_fb_odom(&msg, payload) == PROTO_OK) && (comm_tx_send(PROTO_ID_FB_ODOM, payload) != 0U)) {
        g_tx_seq_201++;
        app_shared_diag_add(APP_DIAG_TX_201, 1U);
    }
}

static void comm_tx_send_meas_vel(const app_odom_snapshot_t *odom)
{
    proto_fb_meas_vel_t msg;
    uint8_t payload[PROTO_CAN_DLC];

    msg.vx_mm_s = task_sat_i16(odom->vx_m_s * 1000.0f);
    msg.vy_mm_s = task_sat_i16(odom->vy_m_s * 1000.0f);
    msg.wz_mrad_s = task_sat_i16(odom->wz_rad_s * 1000.0f);
    msg.imu_gz_mrad_s = task_sat_i16(odom->imu_gz_rad_s * 1000.0f);
    if ((proto_can_pack_fb_meas_vel(&msg, payload) == PROTO_OK) &&
        (comm_tx_send(PROTO_ID_FB_MEAS_VEL, payload) != 0U)) {
        app_shared_diag_add(APP_DIAG_TX_202, 1U);
    }
}

static void comm_tx_send_wheel_rpm(const app_encoder_snapshot_t *enc)
{
    proto_fb_wheel_rpm_t msg;
    uint8_t payload[PROTO_CAN_DLC];

    msg.fl_rpm_x10 = task_sat_i16(enc->rpm[0] * 10.0f);
    msg.fr_rpm_x10 = task_sat_i16(enc->rpm[1] * 10.0f);
    msg.rl_rpm_x10 = task_sat_i16(enc->rpm[2] * 10.0f);
    msg.rr_rpm_x10 = task_sat_i16(enc->rpm[3] * 10.0f);
    if ((proto_can_pack_fb_wheel_rpm(&msg, payload) == PROTO_OK) &&
        (comm_tx_send(PROTO_ID_FB_WHEEL_RPM, payload) != 0U)) {
        app_shared_diag_add(APP_DIAG_TX_203, 1U);
    }
}

static uint8_t comm_tx_send_safety(const app_power_snapshot_t *pwr,
                                   const app_safety_snapshot_t *safe,
                                   const app_hmi_ui_snapshot_t *ui,
                                   uint32_t now_ms,
                                   uint8_t is_event)
{
    proto_fb_safety_t msg;
    uint8_t payload[PROTO_CAN_DLC];

    msg.vbat_mv = pwr->vbat_mv;
    msg.fsm_state = safe->fsm_state;
    msg.fault_bits = safe->fault_bits;
    msg.stall_mask = safe->stall_mask;
    msg.hmi_bits = ui->hmi_bits;
    msg.uptime_100ms = (uint16_t)((now_ms / 100U) & 0xFFFFU);
    if ((proto_can_pack_fb_safety(&msg, payload) != PROTO_OK) ||
        (comm_tx_send(PROTO_ID_FB_SAFETY, payload) == 0U)) {
        return 0U;
    }
    if (is_event != 0U) {
        app_shared_diag_add(APP_DIAG_TX_204_EVENT, 1U);
    } else {
        app_shared_diag_add(APP_DIAG_TX_204_PERIODIC, 1U);
    }
    return 1U;
}

void app_task_comm_tx_step(uint32_t now_ms)
{
    app_odom_snapshot_t odom;
    app_encoder_snapshot_t enc;
    app_power_snapshot_t pwr;
    app_safety_snapshot_t safe;
    app_hmi_ui_snapshot_t ui;
    uint32_t sig;
    uint8_t event_now;
    uint8_t periodic_due;
    APP_PROF_BEGIN();

    app_shared_get_odom(&odom);
    app_shared_get_encoder(&enc);
    app_shared_get_power(&pwr);
    app_shared_get_safety(&safe);
    app_shared_get_hmi_ui(&ui);

    /* 50 Hz fast feedback group: local odometry, measured twist, wheel RPM. */
    if ((g_tx_fast_started == 0U) ||
        ((uint32_t)(now_ms - g_tx_last_fast_ms) >= APP_FB_FAST_PERIOD_MS)) {
        g_tx_fast_started = 1U;
        g_tx_last_fast_ms = now_ms;
        comm_tx_send_odom(&odom, now_ms);
        comm_tx_send_meas_vel(&odom);
        comm_tx_send_wheel_rpm(&enc);
    }

    /* 20 Hz safety feedback + immediate event frame on any meaningful change. */
    sig = ((uint32_t)safe.fsm_state) |
          ((uint32_t)safe.fault_bits << 8) |
          ((uint32_t)safe.stall_mask << 16) |
          ((uint32_t)ui.hmi_bits << 24);
    event_now = ((g_tx_204_started != 0U) &&
                 ((safe.event_seq != g_tx_last_event_seq) || (sig != g_tx_last_204_sig))) ? 1U : 0U;
    periodic_due = ((g_tx_204_started == 0U) ||
                    ((uint32_t)(now_ms - g_tx_last_204_ms) >= APP_FB_SAFETY_PERIOD_MS)) ? 1U : 0U;

    if ((event_now != 0U) || (periodic_due != 0U)) {
        if (comm_tx_send_safety(&pwr, &safe, &ui, now_ms, event_now) != 0U) {
            g_tx_204_started = 1U;
            g_tx_last_204_ms = now_ms;
            g_tx_last_event_seq = safe.event_seq;
            g_tx_last_204_sig = sig;
        }
    }
    APP_PROF_END(BSP_DWT_SLOT_COMM_TX);
}

static void task_entry_loop_comm_tx(void)
{
#ifdef USE_FREERTOS
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app_task_comm_tx_step(app_rtos_now_ms());
        app_entry_note_stack_watermark(4U);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_COMM_TX_MS));
    }
#endif
}

void app_task_entry_comm_tx(void *argument)
{
    (void)argument;
    task_entry_loop_comm_tx();
}

/* ========================================================================== */
/* 6. Task_Logic_FSM                                                          */
/* ========================================================================== */

static uint8_t g_logic_first;
static uint8_t g_logic_prev_state;
static uint8_t g_buzzer_mode;
static uint32_t g_uv_next_beep_ms;
static uint32_t g_stall_next_beep_ms;
static uint8_t g_status_led_cmd;
static uint32_t g_start_event_count;
static uint32_t g_k1_event_count;
static uint8_t g_k1_chirp_active;
static app_hmi_ui_snapshot_t g_ui;

static void logic_enter_buzzer_mode(uint8_t mode, uint32_t now_ms)
{
    switch (mode) {
    case APP_BUZZER_STARTUP_PING:
        (void)bsp_hmi_buzzer_play(80U, 80U, 2U);
        break;
    case APP_BUZZER_LOW_VOLT_SLOW:
        (void)bsp_hmi_buzzer_stop();
        g_uv_next_beep_ms = now_ms;
        break;
    case APP_BUZZER_ESTOP_LONG:
        (void)bsp_hmi_buzzer_play(1000U, 0U, 0U); /* count=0 with on>0: continuous */
        break;
    case APP_BUZZER_STALL_WARN:
        (void)bsp_hmi_buzzer_stop();
        g_stall_next_beep_ms = now_ms;
        break;
    case APP_BUZZER_SILENT:
    default:
        bsp_hmi_buzzer_stop();
        break;
    }
    g_buzzer_mode = mode;
}

void app_task_logic_fsm_step(uint32_t now_ms)
{
    app_hmi_snapshot_t raw;
    app_host_snapshot_t host;
    app_safety_snapshot_t safe;
    uint8_t team_white;
    uint8_t team_from_host;
    uint8_t bits;
    uint8_t desired_mode;
    uint8_t led;
    uint32_t state;
    uint32_t faults;
    uint8_t start_evt;
    uint8_t k1_evt;
    APP_PROF_BEGIN();

    app_shared_diag_add(APP_DIAG_LOGIC_STEP, 1U);
    app_shared_get_hmi(&raw);
    app_shared_get_host(&host);
    app_shared_get_safety(&safe);

    /* Consume latched press edges exactly once. They are reported diagnostics;
     * local keys never bypass the host 0x101.ENABLE + fresh-heartbeat contract. */
    start_evt = bsp_hmi_take_start_event();
    if (start_evt != 0U) {
        g_start_event_count++;
    }
    k1_evt = bsp_hmi_take_k1_event();
    if (k1_evt != 0U) {
        g_k1_event_count++;
    }

    /* Reported team follows latest valid 0x104 when present; otherwise the local dial. */
    team_from_host = (host.have_host_sync != 0U) ? 1U : 0U;
    if (team_from_host != 0U) {
        team_white = (host.host_sync.team_color == (uint8_t)PROTO_TEAM_COLOR_WHITE) ? 1U : 0U;
    } else {
        team_white = (raw.team_local_white != 0U) ? 1U : 0U;
    }
    bits = 0U;
    if (raw.start_pressed != 0U) {
        bits |= (uint8_t)PROTO_HMI_START_BTN;
    }
    if (team_white != 0U) {
        bits |= (uint8_t)PROTO_HMI_TEAM_IS_WHITE;
    }
    if (raw.k1_pressed != 0U) {
        bits |= (uint8_t)PROTO_HMI_K1_PRESSED;
    }

    state = safe.fsm_state;
    faults = safe.fault_bits;

    /* ------------------------- buzzer rhythm engine ----------------------- */
    if (((state == (uint32_t)PROTO_FSM_ESTOP_FAULT) && ((faults & (uint32_t)PROTO_FAULT_ESTOP) != 0U))) {
        desired_mode = APP_BUZZER_ESTOP_LONG;
    } else if ((faults & (uint32_t)PROTO_FAULT_LOW_VOLT) != 0U) {
        desired_mode = APP_BUZZER_LOW_VOLT_SLOW;
    } else if (state == (uint32_t)PROTO_FSM_ESTOP_FAULT) {
        desired_mode = APP_BUZZER_ESTOP_LONG;
    } else if (state == (uint32_t)PROTO_FSM_STALL_PROTECT) {
        desired_mode = APP_BUZZER_STALL_WARN;
    } else if (state == (uint32_t)PROTO_FSM_ARMED_RUN) {
        desired_mode = APP_BUZZER_SILENT;
    } else if ((g_logic_prev_state == (uint8_t)PROTO_FSM_BOOT_CHECK) &&
               (state == (uint32_t)PROTO_FSM_SAFE_IDLE)) {
        desired_mode = APP_BUZZER_STARTUP_PING;
    } else if ((g_buzzer_mode == APP_BUZZER_STARTUP_PING) && (bsp_hmi_buzzer_is_active() != 0U)) {
        desired_mode = APP_BUZZER_STARTUP_PING;
    } else {
        desired_mode = APP_BUZZER_SILENT;
    }

    if (desired_mode != g_buzzer_mode) {
        logic_enter_buzzer_mode(desired_mode, now_ms);
    }
    if (desired_mode == APP_BUZZER_LOW_VOLT_SLOW) {
        if ((bsp_hmi_buzzer_is_active() == 0U) &&
            ((int32_t)(now_ms - g_uv_next_beep_ms) >= 0)) {
            (void)bsp_hmi_buzzer_play(120U, 0U, 1U);
            g_uv_next_beep_ms = now_ms + 1000U;
        }
    } else if (desired_mode == APP_BUZZER_STALL_WARN) {
        if ((bsp_hmi_buzzer_is_active() == 0U) &&
            ((int32_t)(now_ms - g_stall_next_beep_ms) >= 0)) {
            (void)bsp_hmi_buzzer_play(100U, 0U, 1U);
            g_stall_next_beep_ms = now_ms + 300U;
        }
    } else if (desired_mode == APP_BUZZER_ESTOP_LONG) {
        if (bsp_hmi_buzzer_is_active() == 0U) {
            (void)bsp_hmi_buzzer_play(1000U, 0U, 0U);
        }
    } else if ((desired_mode == APP_BUZZER_SILENT) && (k1_evt != 0U) &&
               (state == (uint32_t)PROTO_FSM_SAFE_IDLE) && (bsp_hmi_buzzer_is_active() == 0U)) {
        /* K1 self-test chirp only while safely idle; never during ARMED_RUN. */
        (void)bsp_hmi_buzzer_play(60U, 0U, 1U);
        g_k1_chirp_active = 1U;
    }

    /* ARMED_RUN (and every other silent state except an idle K1 self-test) is
     * strictly silent, even if a previous self-test chirp is still in flight. */
    if (desired_mode == APP_BUZZER_SILENT) {
        if (g_k1_chirp_active != 0U) {
            if ((state != (uint32_t)PROTO_FSM_SAFE_IDLE) || (bsp_hmi_buzzer_is_active() == 0U)) {
                bsp_hmi_buzzer_stop();
                g_k1_chirp_active = 0U;
            }
        } else if (bsp_hmi_buzzer_is_active() != 0U) {
            bsp_hmi_buzzer_stop();
        }
    }

    /* --------------------------- external status LED ---------------------- */
    if (state == (uint32_t)PROTO_FSM_ESTOP_FAULT) {
        led = (((now_ms / 250U) & 1U) == 0U) ? 1U : 0U;
    } else if (state == (uint32_t)PROTO_FSM_STALL_PROTECT) {
        led = (((now_ms / 125U) & 1U) == 0U) ? 1U : 0U;
    } else if (state == (uint32_t)PROTO_FSM_ARMED_RUN) {
        led = 1U;
    } else {
        led = team_white;
    }
    if ((g_logic_first != 0U) || (led != g_status_led_cmd)) {
        (void)bsp_hmi_set_status_led(led);
        g_status_led_cmd = led;
    }

    g_ui.hmi_bits = bits;
    g_ui.team_is_white = team_white;
    g_ui.team_from_host = team_from_host;
    g_ui.buzzer_mode = g_buzzer_mode;
    g_ui.status_led_on = g_status_led_cmd;
    g_ui.k1_test_flash = (uint8_t)(g_k1_event_count & 0xFFU);
    g_ui.start_event_count = g_start_event_count;
    g_ui.k1_event_count = g_k1_event_count;
    g_ui.update_count++;
    g_ui.timestamp_ms = now_ms;
    app_shared_set_hmi_ui(&g_ui);

    g_logic_prev_state = (uint8_t)state;
    g_logic_first = 0U;
    APP_PROF_END(BSP_DWT_SLOT_LOGIC);
}

static void task_entry_loop_logic_fsm(void)
{
#ifdef USE_FREERTOS
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app_task_logic_fsm_step(app_rtos_now_ms());
        app_entry_note_stack_watermark(5U);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_LOGIC_MS));
    }
#endif
}

void app_task_entry_logic_fsm(void *argument)
{
    (void)argument;
    task_entry_loop_logic_fsm();
}

/* ========================================================================== */
/* 7. Task_HMI_Debug                                                          */
/* ========================================================================== */

static uint8_t g_d2_on;
static uint8_t g_d2_known;

void app_task_hmi_debug_step(uint32_t now_ms)
{
    uint8_t want_on;
    APP_PROF_BEGIN();

    app_shared_diag_add(APP_DIAG_HMI_STEP, 1U);

    /* D2 (PA1, active low): 2 Hz board heartbeat driven explicitly here. */
    want_on = (((now_ms / 250U) & 1U) != 0U) ? 1U : 0U;
    if ((g_d2_known == 0U) || (want_on != g_d2_on)) {
        (void)bsp_hmi_set_d2(want_on);
        g_d2_on = want_on;
        g_d2_known = 1U;
    }

#if APP_ENABLE_I2C_RECOVERY_CHECK
    /* Passive bus check: immediately returns BSP_OK when SDA/SCL are idle high;
     * otherwise performs the BSP 9-SCL release sequence in this task context. */
    (void)bsp_i2c_recovery_check();
#endif

#if APP_ENABLE_VOFA_STREAM
    {
        app_motion_snapshot_t motion;
        app_encoder_snapshot_t enc;
        app_odom_snapshot_t odom;
        app_power_snapshot_t pwr;
        float ch[10];
        uint8_t i;

        app_shared_get_motion(&motion);
        app_shared_get_encoder(&enc);
        app_shared_get_odom(&odom);
        app_shared_get_power(&pwr);

        /* Channel order: 4 target wheel rpm, 4 measured wheel rpm,
         * heading deg, battery voltage V. */
        for (i = 0U; i < 4U; i++) {
            ch[i] = motion.rpm_target[i];
            ch[4U + i] = enc.rpm[i];
        }
        ch[8] = odom.yaw_rad * CTRL_RAD_TO_DEG;
        ch[9] = (float)pwr.vbat_mv * 0.001f;

        if (bsp_uart3_write_justfloat(ch, 10U) == BSP_OK) {
            app_shared_diag_add(APP_DIAG_VOFA_TX_OK, 1U);
        } else {
            app_shared_diag_add(APP_DIAG_VOFA_TX_FAIL, 1U);
        }
    }
#endif
    APP_PROF_END(BSP_DWT_SLOT_HMI_DBG);
}

static void task_entry_loop_hmi_debug(void)
{
#ifdef USE_FREERTOS
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        app_task_hmi_debug_step(app_rtos_now_ms());
        app_entry_note_stack_watermark(6U);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_PERIOD_HMI_MS));
    }
#endif
}

void app_task_entry_hmi_debug(void *argument)
{
    (void)argument;
    task_entry_loop_hmi_debug();
}

/* ========================================================================== */
/* Initialisation                                                             */
/* ========================================================================== */

void app_tasks_init(void)
{
    /* Safety task context */
    g_saf_can_was_off = 0U;
    g_saf_can_try_now = 0U;
    g_saf_can_last_try_ms = 0U;
    g_saf_can_events = 0U;
    g_saf_can_attempts = 0U;
    g_saf_can_success = 0U;
    g_saf_can_failure = 0U;

    /* Control task context */
    chassis_ctrl_init(&g_ctrl, NULL);
    memset(&g_motion, 0, sizeof(g_motion));
    g_motion.max_pwm_pct = 100.0f;

    /* IMU/odometry task context */
    mecanum_model_default(&g_model);
    odom_init(&g_odom, &g_model);
    g_imu_ever_valid = 0U;
    g_imu_stale_tracking = 0U;
    g_imu_stale_since_ms = 0U;
    g_imu_fault = 0U;
    g_odom_vision_count = 0U;
    g_odom_reset_count = 0U;
    memset(&g_odom_snap, 0, sizeof(g_odom_snap));
    g_odom_snap.odom_flags = (uint8_t)PROTO_ODOM_FLAG_VALID;
    g_odom_snap.valid = 1U;
#if (APP_IMU_BACKEND_ID == 2U)
    mahony_init(&g_mahony, APP_MAHONY_KP, APP_MAHONY_KI, APP_MAHONY_DT_S);
    g_mahony_ready = 0U;
    g_mahony_calib_count = 0U;
    g_mahony_last_sample_count = 0U;
    memset(g_mahony_calib, 0, sizeof(g_mahony_calib));
#endif

    /* RX task context */
    proto_uart_parser_init(&g_uart_parser);

    /* TX task context */
    g_tx_fast_started = 0U;
    g_tx_204_started = 0U;
    g_tx_last_fast_ms = 0U;
    g_tx_last_204_ms = 0U;
    g_tx_last_event_seq = 0U;
    g_tx_last_204_sig = 0U;
    g_tx_seq_201 = 0U;

    /* Logic task context */
    memset(&g_ui, 0, sizeof(g_ui));
    g_logic_first = 1U;
    g_logic_prev_state = (uint8_t)PROTO_FSM_BOOT_CHECK;
    g_buzzer_mode = APP_BUZZER_SILENT;
    g_uv_next_beep_ms = 0U;
    g_stall_next_beep_ms = 0U;
    g_status_led_cmd = 0U;
    g_start_event_count = 0U;
    g_k1_event_count = 0U;
    g_k1_chirp_active = 0U;

    /* HMI debug task context */
    g_d2_on = 0U;
    g_d2_known = 0U;

    /* Publish initial snapshots */
    g_motion.timestamp_ms = 0U;
    {
        app_encoder_snapshot_t enc0;
        memset(&enc0, 0, sizeof(enc0));
        app_shared_set_encoder(&enc0);
        app_shared_set_motion(&g_motion);
        app_shared_set_odom(&g_odom_snap);
    }
    app_safety_fsm_init();
}
