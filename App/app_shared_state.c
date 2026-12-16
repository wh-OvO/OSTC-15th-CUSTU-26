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

    app_critical_exit(crit);
}

/* -------------------------------------------------------------------------- */
/* Host snapshot                                                              */
/* -------------------------------------------------------------------------- */

void app_shared_apply_cmd_base_vel(const proto_cmd_base_vel_t *cmd, uint32_t now_ms)
{
    app_critical_state_t crit;

    if (cmd == NULL) {
        return;
    }
    crit = app_critical_enter();
    g_shared.host.cmd_base_vel = *cmd;
    g_shared.host.have_cmd_base_vel = 1U;
    g_shared.host.last_hb_ms = now_ms;
    g_shared.host.hb_seen = 1U;
    g_shared.host.hb_frame_count++;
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

void app_shared_clear_motion_enable(void)
{
    app_critical_state_t crit;

    crit = app_critical_enter();
    g_shared.host.cmd_base_vel.vx_mm_s = 0;
    g_shared.host.cmd_base_vel.vy_mm_s = 0;
    g_shared.host.cmd_base_vel.wz_mrad_s = 0;
    g_shared.host.cmd_base_vel.ctrl_flags =
        (uint8_t)(g_shared.host.cmd_base_vel.ctrl_flags & (uint8_t)(~PROTO_CTRL_ENABLE));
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
