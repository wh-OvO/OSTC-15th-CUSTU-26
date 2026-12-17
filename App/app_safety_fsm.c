/**
 * @file app_safety_fsm.c
 * @brief Safety/execution state machine implementation.
 */
#include "app_safety_fsm.h"

#include <string.h>

#include "app_config.h"
#include "app_shared_state.h"
#include "bsp_board.h"
#include "motor_driver/bsp_motor_at8236.h"

/* Latched fault bits (everything except the dynamic stall summary). */
#define FSM_LATCHED_ESTOP_CLASS (PROTO_FAULT_ESTOP | PROTO_FAULT_LOW_VOLT)
#define FSM_LATCHED_STOP_CLASS  (PROTO_FAULT_HB_TIMEOUT | PROTO_FAULT_CAN_ERR | PROTO_FAULT_IMU_ERR)

static uint8_t s_state;
static uint8_t s_latched;
static uint8_t s_stall_mask;
static uint8_t s_stall_fault;
static uint32_t s_last_can_events_seen;
static app_safety_snapshot_t s_snap;

/* PA15 (W25Q16 CS) must be configured and driven high before leaving self-test. */
static uint8_t fsm_boot_hw_ready(void)
{
    const bsp_handles_t *h = bsp_board_get_handles();

    if (h == NULL) {
        return 0U;
    }
    if (bsp_motor_is_initialized() == 0U) {
        return 0U;
    }
    if (((BSP_W25Q16_CS_GPIO_Port->ODR) & (uint32_t)BSP_W25Q16_CS_Pin) == 0U) {
        return 0U;
    }
    return 1U;
}

static void fsm_publish(uint8_t new_state, uint8_t new_fault, uint8_t new_stall,
                        uint8_t hw_estop, uint8_t sw_estop, uint8_t brake,
                        uint32_t now_ms, uint8_t force_event)
{
    uint8_t old_state = s_snap.fsm_state;
    uint8_t old_fault = s_snap.fault_bits;
    uint8_t old_stall = s_snap.stall_mask;
    uint8_t old_estop = s_snap.estop_active;
    uint8_t old_sw = s_snap.sw_estop_active;
    uint8_t new_estop = ((hw_estop != 0U) || (sw_estop != 0U)) ? 1U : 0U;

    if (new_state != old_state) {
        s_snap.state_enter_ms = now_ms;
        s_snap.state_enter_count++;
        if (new_state == (uint8_t)PROTO_FSM_STALL_PROTECT) {
            s_snap.stall_protect_count++;
        }
    }
    s_snap.fsm_state = new_state;
    s_snap.fault_bits = new_fault;
    s_snap.stall_mask = new_stall;
    s_snap.estop_active = new_estop;
    s_snap.hw_estop_active = (hw_estop != 0U) ? 1U : 0U;
    s_snap.sw_estop_active = (sw_estop != 0U) ? 1U : 0U;
    s_snap.motor_brake_commanded = (brake != 0U) ? 1U : 0U;

    if ((force_event != 0U) || (new_state != old_state) || (new_fault != old_fault) ||
        (new_stall != old_stall) || (new_estop != old_estop) || (s_snap.sw_estop_active != old_sw)) {
        s_snap.event_seq++;
    }
    app_shared_set_safety(&s_snap);
}

void app_safety_fsm_init(void)
{
    s_state = (uint8_t)PROTO_FSM_BOOT_CHECK;
    s_latched = 0U;
    s_stall_mask = 0U;
    s_stall_fault = 0U;
    s_last_can_events_seen = 0U;
    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.fsm_state = s_state;
    s_snap.fault_bits = 0U;
    s_snap.stall_mask = 0U;
    s_snap.motor_brake_commanded = 1U;
    app_shared_set_safety(&s_snap);
}

void app_safety_fsm_step(uint32_t now_ms)
{
    app_host_snapshot_t host;
    app_power_snapshot_t pwr;
    app_imu_snapshot_t imu;
    app_hmi_snapshot_t hmi;
    app_system_health_t health;
    uint8_t clear_req;
    uint8_t hw_estop;
    uint8_t soft_estop;
    uint8_t enable_req;
    uint8_t hb_fresh;
    uint8_t hb_timed_out;
    uint8_t cmd_vel_fresh;
    uint8_t cmd_vel_expired;
    uint8_t power_valid;
    uint8_t uv_active;
    uint8_t uv_recovered;
    uint8_t imu_fault_now;
    uint8_t can_event_new;
    uint8_t can_fault_now;
    uint8_t boot_ready;
    uint32_t hb_elapsed;
    uint32_t cmd_vel_elapsed;
    uint8_t new_state;
    uint8_t new_fault;
    uint8_t new_stall;
    uint8_t brake;
    uint8_t force_event = 0U;

    app_shared_get_host(&host);
    app_shared_get_power(&pwr);
    app_shared_get_imu(&imu);
    app_shared_get_hmi(&hmi);
    app_shared_get_health(&health);
    clear_req = app_shared_take_clear_fault_event();

    hw_estop = (hmi.initialized == 0U) ? 1U : ((hmi.estop_active != 0U) ? 1U : 0U);
    /* Soft-e-stop comes from persistent shared-state latches. Their ack/take
     * never clears the source; only a later-batch canonical stop does. */
    soft_estop = ((host.soft_estop_source != 0U) ||
                  (host.soft_estop_pending != 0U) ||
                  ((host.have_cmd_base_vel != 0U) &&
                   ((host.cmd_base_vel.ctrl_flags & (uint8_t)PROTO_CTRL_SOFT_ESTOP) != 0U))) ? 1U : 0U;
    enable_req = ((host.stop_latched == 0U) &&
                  (soft_estop == 0U) &&
                  (host.have_cmd_base_vel != 0U) &&
                  ((host.cmd_base_vel.ctrl_flags & (uint8_t)PROTO_CTRL_ENABLE) != 0U)) ? 1U : 0U;

    hb_elapsed = (uint32_t)(now_ms - host.last_hb_ms);
    hb_fresh = ((host.hb_seen != 0U) && (hb_elapsed <= (uint32_t)PROTO_HEARTBEAT_TIMEOUT_MS)) ? 1U : 0U;
    hb_timed_out = ((host.hb_seen != 0U) && (hb_elapsed > (uint32_t)PROTO_HEARTBEAT_TIMEOUT_MS)) ? 1U : 0U;

#if (APP_CMD_VEL_TIMEOUT_MS > 0U)
    cmd_vel_elapsed = (uint32_t)(now_ms - host.last_cmd_vel_ms);
    /* Half-range guard (< 0x80000000U) protects against out-of-order / future timestamps. */
    cmd_vel_fresh = ((host.cmd_vel_fresh_seen != 0U) &&
                     (cmd_vel_elapsed < 0x80000000UL) &&
                     (cmd_vel_elapsed < (uint32_t)APP_CMD_VEL_TIMEOUT_MS)) ? 1U : 0U;
    cmd_vel_expired = ((enable_req != 0U) && (cmd_vel_fresh == 0U)) ? 1U : 0U;
#else
    cmd_vel_elapsed = 0U;
    (void)cmd_vel_elapsed;
    cmd_vel_fresh = (host.have_cmd_base_vel != 0U) ? 1U : 0U;
    cmd_vel_expired = 0U;
#endif

    power_valid = (pwr.valid != 0U) ? 1U : 0U;
    uv_active = ((power_valid != 0U) &&
                 ((pwr.vbat_mv < (uint16_t)BSP_POWER_UV_TRIP_MV) || (pwr.low_voltage != 0U))) ? 1U : 0U;
    uv_recovered = ((power_valid != 0U) && (pwr.low_voltage == 0U) &&
                    (pwr.vbat_mv > (uint16_t)BSP_POWER_UV_RECOVER_MV)) ? 1U : 0U;
    imu_fault_now = (imu.imu_fault != 0U) ? 1U : 0U;
    can_event_new = (health.can_busoff_events > s_last_can_events_seen) ? 1U : 0U;
    s_last_can_events_seen = health.can_busoff_events;
    can_fault_now = (health.can_bus_off != 0U) ? 1U : 0U;
    boot_ready = fsm_boot_hw_ready();

    /* ----------------------------- BOOT_CHECK ----------------------------- */
    if (s_state == (uint8_t)PROTO_FSM_BOOT_CHECK) {
        brake = 1U;
        new_stall = 0U;
        if (boot_ready == 0U) {
            fsm_publish((uint8_t)PROTO_FSM_BOOT_CHECK, 0U, 0U, hw_estop, soft_estop, brake, now_ms, 0U);
            return;
        }

        /* Evaluate every live fault source simultaneously at power-on. */
        if ((hw_estop != 0U) || (soft_estop != 0U)) {
            if ((s_latched & (uint8_t)PROTO_FAULT_ESTOP) == 0U) {
                s_latched |= (uint8_t)PROTO_FAULT_ESTOP;
                s_snap.estop_count++;
            }
        }
        if (uv_active != 0U) {
            if ((s_latched & (uint8_t)PROTO_FAULT_LOW_VOLT) == 0U) {
                s_latched |= (uint8_t)PROTO_FAULT_LOW_VOLT;
                s_snap.low_voltage_count++;
            }
        }
        if (((can_event_new != 0U) || (can_fault_now != 0U)) &&
            ((s_latched & (uint8_t)PROTO_FAULT_CAN_ERR) == 0U)) {
            s_latched |= (uint8_t)PROTO_FAULT_CAN_ERR;
        }
        if ((imu_fault_now != 0U) && ((s_latched & (uint8_t)PROTO_FAULT_IMU_ERR) == 0U)) {
            s_latched |= (uint8_t)PROTO_FAULT_IMU_ERR;
        }
        if ((hb_timed_out != 0U) && ((s_latched & (uint8_t)PROTO_FAULT_HB_TIMEOUT) == 0U)) {
            s_latched |= (uint8_t)PROTO_FAULT_HB_TIMEOUT;
            s_snap.hb_timeout_count++;
            app_shared_clear_motion_enable();
        }
        if (host.soft_estop_pending != 0U) {
            /* Fault evidence consumed: the source latch (if still set) keeps
             * driving soft_estop=1 until a later-batch canonical stop. */
            app_shared_ack_soft_estop_pending();
        }

        if ((s_latched & (uint8_t)FSM_LATCHED_ESTOP_CLASS) != 0U) {
            (void)app_shared_bump_brake_gen();
            (void)bsp_motor_brake_all();
            fsm_publish((uint8_t)PROTO_FSM_ESTOP_FAULT, s_latched, 0U, hw_estop, soft_estop, 1U, now_ms, 1U);
            return;
        }
        if ((power_valid == 0U) && ((s_latched & (uint8_t)FSM_LATCHED_STOP_CLASS) == 0U)) {
            /* Wait for the first valid 3S ADC sample; keep power stage braked. */
            (void)bsp_motor_brake_all();
            fsm_publish((uint8_t)PROTO_FSM_BOOT_CHECK, s_latched, 0U, hw_estop, soft_estop, 1U, now_ms, 0U);
            return;
        }
        /* Normal power-on completion -> SAFE_IDLE (cannot jump straight to RUN).
         * A latched comm/IMU fault also lands in SAFE_IDLE and waits for CLEAR_FAULT. */
        (void)bsp_motor_brake_all();
        s_state = (uint8_t)PROTO_FSM_SAFE_IDLE;
        if ((s_latched & (uint8_t)FSM_LATCHED_STOP_CLASS) != 0U) {
            brake = 1U;
        }
        fsm_publish(s_state, s_latched, 0U, hw_estop, soft_estop, brake, now_ms, 1U);
        return;
    }

    /* --------------------------- latch live sources ---------------------- */
    if ((hw_estop != 0U) || (soft_estop != 0U)) {
        if ((s_latched & (uint8_t)PROTO_FAULT_ESTOP) == 0U) {
            s_latched |= (uint8_t)PROTO_FAULT_ESTOP;
            s_snap.estop_count++;
        }
    }
    if (uv_active != 0U) {
        if ((s_latched & (uint8_t)PROTO_FAULT_LOW_VOLT) == 0U) {
            s_latched |= (uint8_t)PROTO_FAULT_LOW_VOLT;
            s_snap.low_voltage_count++;
        }
    }
    if (((can_event_new != 0U) || (can_fault_now != 0U)) &&
        ((s_latched & (uint8_t)PROTO_FAULT_CAN_ERR) == 0U)) {
        s_latched |= (uint8_t)PROTO_FAULT_CAN_ERR;
    }
    if ((imu_fault_now != 0U) && ((s_latched & (uint8_t)PROTO_FAULT_IMU_ERR) == 0U)) {
        s_latched |= (uint8_t)PROTO_FAULT_IMU_ERR;
    }
    if (host.soft_estop_pending != 0U) {
        /* Fault evidence consumed only after the ESTOP latch above has been set. */
        app_shared_ack_soft_estop_pending();
    }

    /* Confirmed stall reported by Task_Control (persistent host latch): sticky
     * until an accepted CLEAR_FAULT. It is never derived from wheel recovery. */
    if (host.stall_latched_mask != 0U) {
        s_stall_fault = 1U;
        s_stall_mask |= (uint8_t)(host.stall_latched_mask & (uint8_t)PROTO_STALL_ALL);
    }

    /* Heartbeat timeout: strict >300 ms; zero targets, drop ENABLE, latch. */
    if (hb_timed_out != 0U) {
        if ((s_latched & (uint8_t)PROTO_FAULT_HB_TIMEOUT) == 0U) {
            s_latched |= (uint8_t)PROTO_FAULT_HB_TIMEOUT;
            s_snap.hb_timeout_count++;
            app_shared_clear_motion_enable();
            host.cmd_base_vel.vx_mm_s = 0;
            host.cmd_base_vel.vy_mm_s = 0;
            host.cmd_base_vel.wz_mrad_s = 0;
            host.cmd_base_vel.ctrl_flags = (uint8_t)(host.cmd_base_vel.ctrl_flags & (uint8_t)(~PROTO_CTRL_ENABLE));
            enable_req = 0U;
        }
    }

    /* P0-1 independent 0x101 motion expiration: 0x104 heartbeat alone cannot
     * keep an old 0x101 velocity command driving. Drops to SAFE_IDLE + BRAKE
     * without fabricating PROTO_FAULT_HB_TIMEOUT (bit1 stays link-only). */
    if (cmd_vel_expired != 0U) {
        s_snap.cmd_vel_timeout_count++;
        app_shared_diag_add(APP_DIAG_CMD_VEL_TIMEOUT, 1U);
        app_shared_clear_motion_enable();
        host.cmd_base_vel.vx_mm_s = 0;
        host.cmd_base_vel.vy_mm_s = 0;
        host.cmd_base_vel.wz_mrad_s = 0;
        host.cmd_base_vel.ctrl_flags = (uint8_t)(host.cmd_base_vel.ctrl_flags & (uint8_t)(~PROTO_CTRL_ENABLE));
        enable_req = 0U;
        force_event = 1U;
    }

    /* Explicit CLEAR_FAULT single-shot event (only from a valid 0x103). */
    if (clear_req != 0U) {
        uint8_t preconditions_ok = ((hb_fresh != 0U) && (hw_estop == 0U) && (soft_estop == 0U)) ? 1U : 0U;
        if (preconditions_ok != 0U) {
            uint8_t before = (uint8_t)(s_latched |
                                       ((s_stall_fault != 0U) ? (uint8_t)PROTO_FAULT_STALL_ANY : 0U));

            if ((s_latched & (uint8_t)PROTO_FAULT_ESTOP) != 0U) {
                s_latched &= (uint8_t)(~PROTO_FAULT_ESTOP);
            }
            if (((s_latched & (uint8_t)PROTO_FAULT_LOW_VOLT) != 0U) && (uv_recovered != 0U)) {
                s_latched &= (uint8_t)(~PROTO_FAULT_LOW_VOLT);
            }
            if (((s_latched & (uint8_t)PROTO_FAULT_HB_TIMEOUT) != 0U) && (hb_fresh != 0U)) {
                s_latched &= (uint8_t)(~PROTO_FAULT_HB_TIMEOUT);
            }
            if (((s_latched & (uint8_t)PROTO_FAULT_IMU_ERR) != 0U) && (imu_fault_now == 0U)) {
                s_latched &= (uint8_t)(~PROTO_FAULT_IMU_ERR);
            }
            if (((s_latched & (uint8_t)PROTO_FAULT_CAN_ERR) != 0U) && (can_fault_now == 0U)) {
                s_latched &= (uint8_t)(~PROTO_FAULT_CAN_ERR);
            }
            if (s_stall_fault != 0U) {
                s_stall_fault = 0U;
                s_stall_mask = 0U;
                app_shared_clear_stall_latch();
            }
            s_snap.last_fault_bits = before;
            s_snap.fault_clear_count++;
            force_event = 1U;

            /* Mandatory: after clear, ctrl_flags is zeroed; arming needs a NEW 0x101. */
            app_shared_force_disable_control();
            host.cmd_base_vel.vx_mm_s = 0;
            host.cmd_base_vel.vy_mm_s = 0;
            host.cmd_base_vel.wz_mrad_s = 0;
            host.cmd_base_vel.ctrl_flags = 0U;
            enable_req = 0U;
            soft_estop = 0U;
        } else {
            s_snap.clear_rejected_count++;
        }
    }

    /* ----------------------- state priority resolution ------------------- */
    if ((s_latched & (uint8_t)FSM_LATCHED_ESTOP_CLASS) != 0U) {
        new_state = (uint8_t)PROTO_FSM_ESTOP_FAULT;
    } else if ((s_latched & (uint8_t)FSM_LATCHED_STOP_CLASS) != 0U) {
        new_state = (uint8_t)PROTO_FSM_SAFE_IDLE;
    } else if (s_stall_fault != 0U) {
        /* STALL_PROTECT is now a LATCHED BRAKE state: drive revoked, old targets
         * cleared, all wheels actively braked, cleared only by CLEAR_FAULT. */
        new_state = (uint8_t)PROTO_FSM_STALL_PROTECT;
    } else {
        uint8_t run_request = ((enable_req != 0U) && (cmd_vel_fresh != 0U) && (hb_fresh != 0U) &&
                               (hw_estop == 0U) && (soft_estop == 0U)) ? 1U : 0U;

        new_state = (run_request != 0U) ? (uint8_t)PROTO_FSM_ARMED_RUN : (uint8_t)PROTO_FSM_SAFE_IDLE;
    }

    if (new_state == (uint8_t)PROTO_FSM_STALL_PROTECT) {
        if (s_stall_mask == 0U) {
            /* Defensive: cannot be in protection without a non-zero mask. */
            new_state = (uint8_t)PROTO_FSM_ARMED_RUN;
        }
    } else if (s_stall_fault == 0U) {
        s_stall_mask = 0U;
    }
    new_stall = (new_state == (uint8_t)PROTO_FSM_STALL_PROTECT) ? s_stall_mask : 0U;
    new_fault = (uint8_t)(s_latched |
                          ((s_stall_fault != 0U) ? (uint8_t)PROTO_FAULT_STALL_ANY : 0U));
    /* Every state except ARMED_RUN holds the motors with active BRAKE. */
    brake = (new_state == (uint8_t)PROTO_FSM_ARMED_RUN) ? 0U : 1U;

    s_state = new_state;
    if (brake != 0U) {
        if (s_snap.motor_brake_commanded == 0U) {
            (void)app_shared_bump_brake_gen();
        }
        (void)bsp_motor_brake_all();
    }
    fsm_publish(new_state, new_fault, new_stall, hw_estop, soft_estop, brake, now_ms, force_event);
}
