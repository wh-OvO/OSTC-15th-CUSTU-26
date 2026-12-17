/**
 * @file app_shared_state.c
 * @brief Critical-section protected snapshot blackboard (zero dynamic memory).
 */
#include "app_shared_state.h"

#include <string.h>

#include "app_rtos_port.h"

typedef struct {
    app_host_snapshot_t host;
    app_encoder_snapshot_t encoder;
    app_motion_snapshot_t motion;
    app_odom_snapshot_t odom;
    app_imu_snapshot_t imu;
    app_power_snapshot_t power;
    app_hmi_snapshot_t hmi;
    app_hmi_ui_snapshot_t hmi_ui;
    app_safety_snapshot_t safety;
    app_system_health_t health;
    app_diag_snapshot_t diag;
    /* One-shot event latches. */
    uint8_t vision_pending;
    uint8_t reset_odom_pending;
    uint8_t clear_fault_pending;
    uint8_t reserved;
} shared_internal_t;

static shared_internal_t g_shared;

void app_shared_init(void)
{
    app_critical_state_t crit = app_critical_enter();

    memset(&g_shared, 0, sizeof(g_shared));
    /* Safe power-on contents until the first real sample arrives. */
    g_shared.safety.fsm_state = (uint8_t)PROTO_FSM_BOOT_CHECK;
    g_shared.safety.motor_brake_commanded = 1U;
    g_shared.motion.max_pwm_pct = 100.0f;
    g_shared.hmi_ui.hmi_bits = 0U;
    g_shared.hmi_ui.buzzer_mode = APP_BUZZER_SILENT;
    /* Power-on is disarmed: the first accepted motion path is a later-batch
     * pure-ENABLE handshake (zero demand, no SOFT_ESTOP). */
    g_shared.host.stop_latched = 1U;

    app_critical_exit(crit);
}

/* -------------------------------------------------------------------------- */
/* Host snapshot                                                              */
/* -------------------------------------------------------------------------- */

static uint8_t cmd_base_vel_is_canonical_stop(const proto_cmd_base_vel_t *cmd)
{
    return ((cmd->vx_mm_s == 0) && (cmd->vy_mm_s == 0) && (cmd->wz_mrad_s == 0) &&
            (cmd->ctrl_flags == 0U)) ? 1U : 0U;
}

static uint8_t cmd_base_vel_is_pure_enable(const proto_cmd_base_vel_t *cmd)
{
    /* Exactly ENABLE, zero speeds: no YAW_LOCK/PUSH_TORQUE_LIM/other bits.
     * Allowing YAW_LOCK here would let the stale 0x103 heading target drive
     * the wheels during what must be a zero-demand arming handshake. */
    return ((cmd->vx_mm_s == 0) && (cmd->vy_mm_s == 0) && (cmd->wz_mrad_s == 0) &&
            (cmd->ctrl_flags == (uint8_t)PROTO_CTRL_ENABLE)) ? 1U : 0U;
}

void app_shared_begin_rx_batch(void)
{
    app_critical_state_t crit = app_critical_enter();
    g_shared.host.rx_batch_id++;
    app_critical_exit(crit);
}

static void host_store_zeroed_cmd_locked(const proto_cmd_base_vel_t *cmd, uint8_t flags)
{
    g_shared.host.cmd_base_vel = *cmd;
    g_shared.host.cmd_base_vel.vx_mm_s = 0;
    g_shared.host.cmd_base_vel.vy_mm_s = 0;
    g_shared.host.cmd_base_vel.wz_mrad_s = 0;
    g_shared.host.cmd_base_vel.ctrl_flags = flags;
    g_shared.host.have_cmd_base_vel = 1U;
}

static void host_disarm_locked(void)
{
    g_shared.host.stop_latched = 1U;
    g_shared.host.stop_batch_id = g_shared.host.rx_batch_id;
    g_shared.host.cmd_vel_fresh_seen = 0U;
    g_shared.host.brake_gen++;
}

void app_shared_apply_cmd_base_vel(const proto_cmd_base_vel_t *cmd, uint32_t rx_ts_ms)
{
    app_critical_state_t crit;
    uint8_t is_soft_estop;
    uint8_t is_enable;
    uint8_t is_canonical_stop;
    uint8_t flags;

    if (cmd == NULL) {
        return;
    }
    is_soft_estop = ((cmd->ctrl_flags & (uint8_t)PROTO_CTRL_SOFT_ESTOP) != 0U) ? 1U : 0U;
    is_enable = ((cmd->ctrl_flags & (uint8_t)PROTO_CTRL_ENABLE) != 0U) ? 1U : 0U;
    is_canonical_stop = cmd_base_vel_is_canonical_stop(cmd);

    crit = app_critical_enter();
    /* Any valid 0x101 refreshes the link-layer heartbeat watchdog, even when its
     * motion content is rejected by a latch below. */
    g_shared.host.last_hb_ms = rx_ts_ms;
    g_shared.host.hb_seen = 1U;
    g_shared.host.hb_frame_count++;

    if (is_soft_estop != 0U) {
        /* A soft e-stop always wins, regardless of ENABLE / speeds / seq. The
         * persisted source bit is the authority, not cmd_base_vel (which later
         * normal frames can never overwrite while the source is latched). */
        flags = (uint8_t)((cmd->ctrl_flags & (uint8_t)(~PROTO_CTRL_ENABLE)) |
                          (uint8_t)PROTO_CTRL_SOFT_ESTOP);
        host_store_zeroed_cmd_locked(cmd, flags);
        g_shared.host.soft_estop_source = 1U;
        g_shared.host.soft_estop_pending = 1U;
        g_shared.host.soft_estop_batch_id = g_shared.host.rx_batch_id;
        host_disarm_locked();
        app_critical_exit(crit);
        return;
    }

    if (g_shared.host.soft_estop_source != 0U) {
        /* Soft-e-stop source latched: every non-SOFT_ESTOP frame is heartbeat-only
         * except a canonical stop received in a strictly LATER RX batch, which is
         * the explicit fresh revoke. Same-batch stops and ordinary disables never
         * revoke the source. The ESTOP fault bit stays latched until CLEAR_FAULT. */
        if (!((is_canonical_stop != 0U) &&
              (g_shared.host.rx_batch_id != g_shared.host.soft_estop_batch_id))) {
            app_critical_exit(crit);
            return;
        }
        g_shared.host.soft_estop_source = 0U;
    }

    if (is_enable == 0U) {
        /* STOP / disable (canonical or not): zero targets immediately, disarm.
         * A non-canonical disable also disarms, but it never cleared a soft
         * source above and cannot serve as the fresh-enable handshake later. */
        host_store_zeroed_cmd_locked(cmd, (uint8_t)(cmd->ctrl_flags & (uint8_t)(~PROTO_CTRL_ENABLE)));
        host_disarm_locked();
        app_critical_exit(crit);
        return;
    }

    /* ENABLE=1 frame. */
    if (g_shared.host.stop_latched != 0U) {
        /* Disarmed: only a pure-ENABLE handshake (all three speeds zero and
         * ctrl_flags exactly ENABLE) from a strictly later batch may arm, and
         * it arms at zero demand. Old/replayed ENABLE+velocity frames and
         * ENABLE|YAW_LOCK frames are heartbeat-only. */
        if ((cmd_base_vel_is_pure_enable(cmd) != 0U) &&
            (g_shared.host.rx_batch_id != g_shared.host.stop_batch_id)) {
            host_store_zeroed_cmd_locked(cmd, cmd->ctrl_flags);
            g_shared.host.last_cmd_vel_ms = rx_ts_ms;
            g_shared.host.cmd_vel_fresh_seen = 1U;
            g_shared.host.stop_latched = 0U;
            g_shared.host.arm_batch_id = g_shared.host.rx_batch_id;
        }
        app_critical_exit(crit);
        return;
    }

    /* Armed: motion is accepted only in a batch strictly later than the arming
     * handshake (one RX drain cannot both arm and command motion). */
    if (g_shared.host.rx_batch_id == g_shared.host.arm_batch_id) {
        app_critical_exit(crit);
        return;
    }
    g_shared.host.cmd_base_vel = *cmd;
    g_shared.host.have_cmd_base_vel = 1U;
    g_shared.host.last_cmd_vel_ms = rx_ts_ms;
    g_shared.host.cmd_vel_fresh_seen = 1U;
    app_critical_exit(crit);
}

void app_shared_apply_vision_trim(const proto_cmd_vision_trim_t *cmd, uint32_t now_ms)
{
    app_critical_state_t crit;

    (void)now_ms;
    if (cmd == NULL) {
        return;
    }
    crit = app_critical_enter();
    g_shared.host.vision_trim = *cmd;
    g_shared.host.have_vision_trim = 1U;
    if ((cmd->vis_mode == (uint8_t)PROTO_VIS_MODE_REL_ALIGN) ||
        (cmd->vis_mode == (uint8_t)PROTO_VIS_MODE_ABS_ODOM_RESET)) {
        g_shared.vision_pending = 1U;
    }
    app_critical_exit(crit);
}

void app_shared_apply_yaw_param(const proto_cmd_yaw_param_t *cmd, uint32_t now_ms)
{
    app_critical_state_t crit;

    (void)now_ms;
    if (cmd == NULL) {
        return;
    }
    crit = app_critical_enter();
    g_shared.host.yaw_param = *cmd;
    g_shared.host.have_yaw_param = 1U;
    if ((cmd->cmd_flags & (uint8_t)PROTO_CMD_FLAG_RESET_ODOM) != 0U) {
        g_shared.reset_odom_pending = 1U;
    }
    if ((cmd->cmd_flags & (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT) != 0U) {
        g_shared.clear_fault_pending = 1U;
    }
    app_critical_exit(crit);
}

void app_shared_apply_host_sync(const proto_cmd_host_sync_t *cmd, uint32_t now_ms)
{
    app_critical_state_t crit;

    if (cmd == NULL) {
        return;
    }
    crit = app_critical_enter();
    g_shared.host.host_sync = *cmd;
    g_shared.host.have_host_sync = 1U;
    g_shared.host.last_hb_ms = now_ms;
    g_shared.host.hb_seen = 1U;
    g_shared.host.hb_frame_count++;
    app_critical_exit(crit);
}

void app_shared_get_host(app_host_snapshot_t *out)
{
    app_critical_state_t crit;

    if (out == NULL) {
        return;
    }
    crit = app_critical_enter();
    *out = g_shared.host;
    app_critical_exit(crit);
}

uint8_t app_shared_take_vision_event(proto_cmd_vision_trim_t *out_cmd)
{
    app_critical_state_t crit;
    uint8_t pending;

    crit = app_critical_enter();
    pending = g_shared.vision_pending;
    if ((pending != 0U) && (out_cmd != NULL)) {
        *out_cmd = g_shared.host.vision_trim;
    }
    g_shared.vision_pending = 0U;
    app_critical_exit(crit);
    return pending;
}

uint8_t app_shared_take_reset_odom_event(void)
{
    app_critical_state_t crit;
    uint8_t pending;

    crit = app_critical_enter();
    pending = g_shared.reset_odom_pending;
    g_shared.reset_odom_pending = 0U;
    app_critical_exit(crit);
    return pending;
}

uint8_t app_shared_take_clear_fault_event(void)
{
    app_critical_state_t crit;
    uint8_t pending;

    crit = app_critical_enter();
    pending = g_shared.clear_fault_pending;
    g_shared.clear_fault_pending = 0U;
    app_critical_exit(crit);
    return pending;
}

void app_shared_ack_soft_estop_pending(void)
{
    app_critical_state_t crit;

    crit = app_critical_enter();
    /* Acknowledge only the fault-evidence bit; soft_estop_source is a source
     * latch revoked exclusively by a later-batch canonical stop. */
    g_shared.host.soft_estop_pending = 0U;
    app_critical_exit(crit);
}

void app_shared_latch_stall(uint8_t wheel_mask)
{
    app_critical_state_t crit;
    uint8_t mask = (uint8_t)(wheel_mask & (uint8_t)PROTO_STALL_ALL);

    if (mask == 0U) {
        return;
    }
    crit = app_critical_enter();
    g_shared.host.stall_latched_mask |= mask;
    g_shared.host.cmd_base_vel.vx_mm_s = 0;
    g_shared.host.cmd_base_vel.vy_mm_s = 0;
    g_shared.host.cmd_base_vel.wz_mrad_s = 0;
    g_shared.host.cmd_base_vel.ctrl_flags =
        (uint8_t)(g_shared.host.cmd_base_vel.ctrl_flags & (uint8_t)(~PROTO_CTRL_ENABLE));
    g_shared.host.have_cmd_base_vel = 1U;
    host_disarm_locked();
    app_critical_exit(crit);
}

void app_shared_clear_stall_latch(void)
{
    app_critical_state_t crit;

    crit = app_critical_enter();
    g_shared.host.stall_latched_mask = 0U;
    app_critical_exit(crit);
}

uint32_t app_shared_get_brake_gen(void)
{
    app_critical_state_t crit;
    uint32_t gen;

    crit = app_critical_enter();
    gen = g_shared.host.brake_gen;
    app_critical_exit(crit);
    return gen;
}

uint32_t app_shared_bump_brake_gen(void)
{
    app_critical_state_t crit;
    uint32_t gen;

    crit = app_critical_enter();
    g_shared.host.brake_gen++;
    gen = g_shared.host.brake_gen;
    app_critical_exit(crit);
    return gen;
}

void app_shared_clear_motion_enable(void)
{
    app_critical_state_t crit;

    crit = app_critical_enter();
    g_shared.host.cmd_base_vel.vx_mm_s = 0;
    g_shared.host.cmd_base_vel.vy_mm_s = 0;
    g_shared.host.cmd_base_vel.wz_mrad_s = 0;
    g_shared.host.cmd_base_vel.ctrl_flags =
        (uint8_t)(g_shared.host.cmd_base_vel.ctrl_flags & (uint8_t)(~PROTO_CTRL_ENABLE));
    host_disarm_locked();
    app_critical_exit(crit);
}

void app_shared_force_disable_control(void)
{
    app_critical_state_t crit;

    crit = app_critical_enter();
    g_shared.host.cmd_base_vel.vx_mm_s = 0;
    g_shared.host.cmd_base_vel.vy_mm_s = 0;
    g_shared.host.cmd_base_vel.wz_mrad_s = 0;
    g_shared.host.cmd_base_vel.ctrl_flags = 0U;
    host_disarm_locked();
    app_critical_exit(crit);
}

/* -------------------------------------------------------------------------- */
/* Snapshot getters / setters                                                 */
/* -------------------------------------------------------------------------- */

#define APP_DEFINE_SNAPSHOT_ACCESSORS(name, type, field) \
    void app_shared_get_##name(type *out)                 \
    {                                                     \
        app_critical_state_t crit;                        \
        if (out == NULL) { return; }                      \
        crit = app_critical_enter();                      \
        *out = g_shared.field;                            \
        app_critical_exit(crit);                          \
    }                                                     \
    void app_shared_set_##name(const type *in)            \
    {                                                     \
        app_critical_state_t crit;                        \
        if (in == NULL) { return; }                       \
        crit = app_critical_enter();                      \
        g_shared.field = *in;                             \
        app_critical_exit(crit);                          \
    }

APP_DEFINE_SNAPSHOT_ACCESSORS(encoder, app_encoder_snapshot_t, encoder)
APP_DEFINE_SNAPSHOT_ACCESSORS(motion, app_motion_snapshot_t, motion)
APP_DEFINE_SNAPSHOT_ACCESSORS(odom, app_odom_snapshot_t, odom)
APP_DEFINE_SNAPSHOT_ACCESSORS(imu, app_imu_snapshot_t, imu)
APP_DEFINE_SNAPSHOT_ACCESSORS(power, app_power_snapshot_t, power)
APP_DEFINE_SNAPSHOT_ACCESSORS(hmi, app_hmi_snapshot_t, hmi)
APP_DEFINE_SNAPSHOT_ACCESSORS(hmi_ui, app_hmi_ui_snapshot_t, hmi_ui)
APP_DEFINE_SNAPSHOT_ACCESSORS(safety, app_safety_snapshot_t, safety)
APP_DEFINE_SNAPSHOT_ACCESSORS(health, app_system_health_t, health)

void app_shared_get_diag(app_diag_snapshot_t *out)
{
    app_critical_state_t crit;

    if (out == NULL) {
        return;
    }
    crit = app_critical_enter();
    *out = g_shared.diag;
    app_critical_exit(crit);
}

void app_shared_diag_add(app_diag_counter_t counter, uint32_t amount)
{
    app_critical_state_t crit;

    if ((unsigned)counter >= (unsigned)APP_DIAG_COUNT) {
        return;
    }
    crit = app_critical_enter();
    g_shared.diag.counter[(unsigned)counter] += amount;
    app_critical_exit(crit);
}

void app_shared_get_all(app_blackboard_t *out)
{
    app_critical_state_t crit;

    if (out == NULL) {
        return;
    }
    crit = app_critical_enter();
    out->host = g_shared.host;
    out->encoder = g_shared.encoder;
    out->motion = g_shared.motion;
    out->odom = g_shared.odom;
    out->imu = g_shared.imu;
    out->power = g_shared.power;
    out->hmi = g_shared.hmi;
    out->hmi_ui = g_shared.hmi_ui;
    out->safety = g_shared.safety;
    out->health = g_shared.health;
    out->diag = g_shared.diag;
    app_critical_exit(crit);
}
