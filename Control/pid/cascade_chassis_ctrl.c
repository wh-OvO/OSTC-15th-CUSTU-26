/**
 * @file cascade_chassis_ctrl.c
 * @brief Cascaded chassis controller implementation.
 */
#include "cascade_chassis_ctrl.h"
#include <string.h>

static float clamp_pct(float value)
{
    return ctrl_clampf(value, 0.0f, 100.0f);
}

static void fill_pid_cfg(pid_config_t *p,
                         float kp, float ki, float kd,
                         float out_limit_sym,
                         float integral_limit,
                         float derivative_alpha,
                         float integral_separation,
                         uint8_t derivative_on_measurement)
{
    memset(p, 0, sizeof(*p));
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->dt = CTRL_DT_OUTER;
    p->out_min = -out_limit_sym;
    p->out_max = out_limit_sym;
    p->integral_min = -integral_limit;
    p->integral_max = integral_limit;
    p->derivative_alpha = derivative_alpha;
    p->integral_separation = integral_separation;
    p->derivative_on_measurement = derivative_on_measurement;
}

void chassis_ctrl_default_config(chassis_ctrl_config_t *config)
{
    if (config == NULL) {
        return;
    }
    memset(config, 0, sizeof(*config));
    mecanum_model_default(&config->model);

    fill_pid_cfg(&config->visual_x_pid,
                 CTRL_DEFAULT_VIS_KP, CTRL_DEFAULT_VIS_KI, CTRL_DEFAULT_VIS_KD,
                 CTRL_DEFAULT_VIS_OUT_LIMIT, 0.30f, 0.25f, 0.08f, 1U);
    config->visual_y_pid = config->visual_x_pid;

    fill_pid_cfg(&config->visual_yaw_pid,
                 CTRL_DEFAULT_VIS_YAW_KP, CTRL_DEFAULT_VIS_YAW_KI, CTRL_DEFAULT_VIS_YAW_KD,
                 CTRL_DEFAULT_VIS_YAW_LIMIT, 1.50f, 0.25f, 0.15f, 1U);

    fill_pid_cfg(&config->heading_pid,
                 CTRL_DEFAULT_HEADING_KP, CTRL_DEFAULT_HEADING_KI, CTRL_DEFAULT_HEADING_KD,
                 CTRL_DEFAULT_HEADING_OUT_LIMIT, 1.50f, 0.20f, 0.50f, 1U);

    config->speed_kp = CTRL_DEFAULT_SPEED_KP;
    config->speed_ki = CTRL_DEFAULT_SPEED_KI;
    config->speed_ff_deadzone_pct = CTRL_DEFAULT_SPEED_FF_PCT;
    config->speed_ff_min_rpm = CTRL_DEFAULT_SPEED_FF_MIN_RPM;
    config->max_wheel_rpm = CTRL_DEFAULT_MAX_WHEEL_RPM;

    config->slew_ax_max = CTRL_DEFAULT_SLEW_AX;
    config->slew_ay_max = CTRL_DEFAULT_SLEW_AY;
    config->slew_alpha_z_max = CTRL_DEFAULT_SLEW_ALPHA_Z;

    config->default_max_pwm_pct = CTRL_DEFAULT_MAX_PWM_PCT;
    config->push_pwm_pct = CTRL_DEFAULT_PUSH_PWM_PCT;

    config->stall_pwm_threshold_pct = CTRL_DEFAULT_STALL_PWM_PCT;
    config->stall_min_rpm = CTRL_DEFAULT_STALL_MIN_RPM;
    config->stall_hold_ms = CTRL_DEFAULT_STALL_HOLD_MS;
    config->stall_limit_ratio = CTRL_DEFAULT_STALL_LIMIT_RATIO;
    config->stall_target_min_rpm = CTRL_DEFAULT_STALL_TARGET_MIN_RPM;

    config->current_loop_enabled = 0U;
    config->current_full_scale_a = CTRL_DEFAULT_CURRENT_FULL_A;
    config->current_kp = CTRL_DEFAULT_CURRENT_KP;
    config->current_ki = CTRL_DEFAULT_CURRENT_KI;
    config->current_out_limit_pct = 100.0f;
}

void current_loop_pi_init(current_loop_pi_t *loop, float kp, float ki, float dt, float out_limit_pct)
{
    incremental_pi_init(loop, kp, ki, dt, 0.0f, 0.0f, out_limit_pct);
}

float current_loop_pi_step(current_loop_pi_t *loop, float current_ref_a, float current_meas_a, float limit_pct)
{
    return incremental_pi_step_limited(loop, current_ref_a, current_meas_a, limit_pct);
}

void current_loop_pi_clear(current_loop_pi_t *loop)
{
    incremental_pi_clear(loop);
}

void chassis_ctrl_reset(chassis_ctrl_t *ctrl)
{
    int i;
    if (ctrl == NULL) {
        return;
    }
    pid_reset(&ctrl->visual_x_pid);
    pid_reset(&ctrl->visual_y_pid);
    pid_reset(&ctrl->visual_yaw_pid);
    pid_reset(&ctrl->heading_pid);
    slew_limiter_reset(&ctrl->slew);
    for (i = 0; i < 4; ++i) {
        incremental_pi_clear(&ctrl->wheel_pi[i]);
        current_loop_pi_clear(&ctrl->current_loop[i]);
        stall_detector_reset(&ctrl->stall[i]);
        ctrl->omega_target[i] = 0.0f;
        ctrl->rpm_target[i] = 0.0f;
        ctrl->pwm_raw[i] = 0.0f;
        ctrl->pwm_out[i] = 0.0f;
    }
    ctrl->tick_count = 0U;
    ctrl->vx_des = 0.0f;
    ctrl->vy_des = 0.0f;
    ctrl->wz_des = 0.0f;
    ctrl->ax_applied = 0.0f;
    ctrl->ay_applied = 0.0f;
    ctrl->vx_limited = 0.0f;
    ctrl->vy_limited = 0.0f;
    ctrl->wz_limited = 0.0f;
    ctrl->vx_eff = 0.0f;
    ctrl->vy_eff = 0.0f;
    ctrl->wz_eff = 0.0f;
    ctrl->vx_meas = 0.0f;
    ctrl->vy_meas = 0.0f;
    ctrl->wz_meas = 0.0f;
    ctrl->ik_saturated = 0U;
    ctrl->stall_mask = 0U;
    ctrl->stall_latched = 0U;
}

/* Clear every demand-side state so no old target, slew-limited twist, PID
 * accumulator, current-loop hook or PWM candidate can leak into a later tick.
 * Configuration and the latched stall flag are owned by the caller. */
static void chassis_clear_drive_state(chassis_ctrl_t *ctrl)
{
    int i;

    pid_reset(&ctrl->visual_x_pid);
    pid_reset(&ctrl->visual_y_pid);
    pid_reset(&ctrl->visual_yaw_pid);
    pid_reset(&ctrl->heading_pid);
    slew_limiter_reset(&ctrl->slew);
    for (i = 0; i < 4; ++i) {
        incremental_pi_clear(&ctrl->wheel_pi[i]);
        current_loop_pi_clear(&ctrl->current_loop[i]);
        stall_detector_reset(&ctrl->stall[i]);
        ctrl->omega_target[i] = 0.0f;
        ctrl->rpm_target[i] = 0.0f;
        ctrl->pwm_raw[i] = 0.0f;
        ctrl->pwm_out[i] = 0.0f;
    }
    ctrl->vx_des = 0.0f;
    ctrl->vy_des = 0.0f;
    ctrl->wz_des = 0.0f;
    ctrl->vx_limited = 0.0f;
    ctrl->vy_limited = 0.0f;
    ctrl->wz_limited = 0.0f;
    ctrl->vx_eff = 0.0f;
    ctrl->vy_eff = 0.0f;
    ctrl->wz_eff = 0.0f;
}

void chassis_ctrl_init(chassis_ctrl_t *ctrl, const chassis_ctrl_config_t *config)
{
    chassis_ctrl_config_t defaults;
    const chassis_ctrl_config_t *cfg = config;
    int i;

    if (ctrl == NULL) {
        return;
    }
    if (cfg == NULL) {
        chassis_ctrl_default_config(&defaults);
        cfg = &defaults;
    }
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->model = cfg->model;
    pid_init(&ctrl->visual_x_pid, &cfg->visual_x_pid);
    pid_init(&ctrl->visual_y_pid, &cfg->visual_y_pid);
    pid_init(&ctrl->visual_yaw_pid, &cfg->visual_yaw_pid);
    pid_init(&ctrl->heading_pid, &cfg->heading_pid);

    ctrl->max_wheel_rad_s = fabsf(ctrl_finite_or(cfg->max_wheel_rpm, CTRL_DEFAULT_MAX_WHEEL_RPM)) * CTRL_RPM_TO_RAD_S;
    ctrl->slew_ax_max = fabsf(ctrl_finite_or(cfg->slew_ax_max, CTRL_DEFAULT_SLEW_AX));
    ctrl->slew_ay_max = fabsf(ctrl_finite_or(cfg->slew_ay_max, CTRL_DEFAULT_SLEW_AY));
    ctrl->slew_alpha_z_max = fabsf(ctrl_finite_or(cfg->slew_alpha_z_max, CTRL_DEFAULT_SLEW_ALPHA_Z));
    slew_limiter_init(&ctrl->slew, ctrl->slew_ax_max, ctrl->slew_ay_max, ctrl->slew_alpha_z_max);

    ctrl->push_pwm_pct = clamp_pct(fabsf(ctrl_finite_or(cfg->push_pwm_pct, CTRL_DEFAULT_PUSH_PWM_PCT)));
    {
        float ratio = ctrl_finite_or(cfg->stall_limit_ratio, CTRL_DEFAULT_STALL_LIMIT_RATIO);
        if (ratio <= 0.0f || ratio > 1.0f) {
            ratio = CTRL_DEFAULT_STALL_LIMIT_RATIO;
        }
        ctrl->stall_limit_ratio = ratio;
        ctrl->stall_target_min_rpm = fabsf(ctrl_finite_or(cfg->stall_target_min_rpm, CTRL_DEFAULT_STALL_TARGET_MIN_RPM));
    }
    ctrl->current_full_scale_a = fabsf(ctrl_finite_or(cfg->current_full_scale_a, CTRL_DEFAULT_CURRENT_FULL_A));
    ctrl->current_loop_enabled = (cfg->current_loop_enabled != 0U) ? 1U : 0U;

    {
        float speed_kp = ctrl_finite_or(cfg->speed_kp, CTRL_DEFAULT_SPEED_KP);
        float speed_ki = ctrl_finite_or(cfg->speed_ki, CTRL_DEFAULT_SPEED_KI);
        float ff = fabsf(ctrl_finite_or(cfg->speed_ff_deadzone_pct, CTRL_DEFAULT_SPEED_FF_PCT));
        float ff_min = ctrl_finite_or(cfg->speed_ff_min_rpm, CTRL_DEFAULT_SPEED_FF_MIN_RPM);
        float default_limit = clamp_pct(fabsf(ctrl_finite_or(cfg->default_max_pwm_pct, CTRL_DEFAULT_MAX_PWM_PCT)));
        float cur_kp = ctrl_finite_or(cfg->current_kp, CTRL_DEFAULT_CURRENT_KP);
        float cur_ki = ctrl_finite_or(cfg->current_ki, CTRL_DEFAULT_CURRENT_KI);
        float cur_limit = fabsf(ctrl_finite_or(cfg->current_out_limit_pct, 100.0f));
        float thr = fabsf(ctrl_finite_or(cfg->stall_pwm_threshold_pct, CTRL_DEFAULT_STALL_PWM_PCT));
        float min_rpm = fabsf(ctrl_finite_or(cfg->stall_min_rpm, CTRL_DEFAULT_STALL_MIN_RPM));
        float hold_ms = fabsf(ctrl_finite_or(cfg->stall_hold_ms, CTRL_DEFAULT_STALL_HOLD_MS));

        for (i = 0; i < 4; ++i) {
            incremental_pi_init(&ctrl->wheel_pi[i],
                                speed_kp, speed_ki, CTRL_DT_INNER,
                                ff, ff_min, default_limit);
            current_loop_pi_init(&ctrl->current_loop[i], cur_kp, cur_ki, CTRL_DT_INNER, cur_limit);
            stall_detector_init(&ctrl->stall[i], thr, min_rpm, hold_ms);
        }
    }
    chassis_ctrl_reset(ctrl);
}

void chassis_ctrl_step(chassis_ctrl_t *ctrl, const chassis_ctrl_input_t *input)
{
    float rpm_meas[4];
    float omega_meas[4];
    float current_meas[4];
    chassis_vel_t meas_body;
    mecanum_solution_t ik;
    float target_fwd;
    float target_left;
    float target_yaw_rate;
    float meas_yaw;
    float max_pwm;
    float base_limit;
    float candidates[4];
    uint8_t mask = 0U;
    uint8_t outer_now;
    uint8_t vis_on;
    uint8_t yaw_lock;
    int i;

    if (ctrl == NULL) {
        return;
    }
    if (input == NULL) {
        chassis_ctrl_reset(ctrl);
        return;
    }
    if ((input->ctrl_flags & (uint8_t)PROTO_CTRL_ENABLE) == 0U ||
        (input->ctrl_flags & (uint8_t)PROTO_CTRL_SOFT_ESTOP) != 0U) {
        chassis_ctrl_reset(ctrl);
        return;
    }
    if (ctrl->stall_latched != 0U) {
        /* Latched stall trip: no target, no integrator wind-up, no output. Wheel
         * recovery or a continued ENABLE command changes nothing here; only an
         * explicit chassis_ctrl_reset() (App revoke / CLEAR_FAULT path) clears it. */
        return;
    }

    for (i = 0; i < 4; ++i) {
        rpm_meas[i] = ctrl_finite_or(input->wheel_rpm[i], 0.0f);
        omega_meas[i] = mecanum_rpm_to_rad_s(rpm_meas[i]);
        current_meas[i] = ctrl_finite_or(input->phase_current_a[i], 0.0f);
    }
    mecanum_fk(&ctrl->model, omega_meas, &meas_body);
    ctrl->vx_meas = meas_body.vx;
    ctrl->vy_meas = meas_body.vy;
    ctrl->wz_meas = meas_body.wz;

    vis_on = (input->vision_closed_loop != 0U) ? 1U : 0U;
    yaw_lock = ((input->ctrl_flags & (uint8_t)PROTO_CTRL_YAW_LOCK) != 0U) ? 1U : 0U;
    meas_yaw = ctrl_finite_or(input->meas_yaw, 0.0f);

    outer_now = ((ctrl->tick_count % CTRL_OUTER_DIVIDER) == 0U) ? 1U : 0U;
    ctrl->tick_count++;

    if (outer_now != 0U) {
        float vx_ff = ctrl_finite_or(input->vx_cmd, 0.0f);
        float vy_ff = ctrl_finite_or(input->vy_cmd, 0.0f);
        float wz_ff = ctrl_finite_or(input->wz_cmd, 0.0f);
        float err_x = ctrl_finite_or(input->err_x, 0.0f);
        float err_y = ctrl_finite_or(input->err_y, 0.0f);
        float err_yaw = ctrl_finite_or(input->err_yaw, 0.0f);

        target_fwd = vx_ff;
        target_left = vy_ff;
        target_yaw_rate = wz_ff;

        if (vis_on != 0U) {
            /* PID error = 0 - (-err) = err; derivative-first tracks error changes. */
            target_fwd += pid_step(&ctrl->visual_x_pid, 0.0f, -err_x);
            target_left += pid_step(&ctrl->visual_y_pid, 0.0f, -err_y);
        } else {
            pid_reset(&ctrl->visual_x_pid);
            pid_reset(&ctrl->visual_y_pid);
        }

        if (yaw_lock != 0U) {
            float heading_ref = ctrl_finite_or(input->target_yaw, 0.0f);
            if (vis_on != 0U) {
                heading_ref += err_yaw;
            }
            target_yaw_rate = pid_step_angle(&ctrl->heading_pid, heading_ref, meas_yaw);
            pid_reset(&ctrl->visual_yaw_pid);
        } else {
            pid_reset(&ctrl->heading_pid);
            if (vis_on != 0U) {
                target_yaw_rate += pid_step(&ctrl->visual_yaw_pid, 0.0f, -err_yaw);
            } else {
                pid_reset(&ctrl->visual_yaw_pid);
            }
        }

        ctrl->vx_des = ctrl_finite_or(target_fwd, 0.0f);
        ctrl->vy_des = ctrl_finite_or(target_left, 0.0f);
        ctrl->wz_des = ctrl_finite_or(target_yaw_rate, 0.0f);

        {
            float ax = ctrl->slew_ax_max;
            float ay = ctrl->slew_ay_max;
            float dynamic_accel = ctrl_finite_or(input->accel_limit, 0.0f);
            float saved_ax = ctrl->slew.ax_max;
            float saved_ay = ctrl->slew.ay_max;
            float saved_alpha = ctrl->slew.alpha_z_max;

            if (dynamic_accel > 0.0f) {
                if (dynamic_accel < ax) {
                    ax = dynamic_accel;
                }
                if (dynamic_accel < ay) {
                    ay = dynamic_accel;
                }
            }
            ctrl->ax_applied = ax;
            ctrl->ay_applied = ay;
            ctrl->slew.ax_max = ax;
            ctrl->slew.ay_max = ay;
            ctrl->slew.alpha_z_max = ctrl->slew_alpha_z_max;
            slew_limiter_step(&ctrl->slew, ctrl->vx_des, ctrl->vy_des, ctrl->wz_des,
                              CTRL_DT_OUTER,
                              &ctrl->vx_limited, &ctrl->vy_limited, &ctrl->wz_limited);
            ctrl->slew.ax_max = saved_ax;
            ctrl->slew.ay_max = saved_ay;
            ctrl->slew.alpha_z_max = saved_alpha;
        }
    }

    /* Every inner tick re-solves IK from the currently slew-limited twist. */
    mecanum_ik(&ctrl->model, ctrl->vx_limited, ctrl->vy_limited, ctrl->wz_limited,
               ctrl->max_wheel_rad_s, &ik);
    ctrl->ik_saturated = ik.saturated;
    if (ik.valid != 0U) {
        for (i = 0; i < 4; ++i) {
            ctrl->omega_target[i] = ik.omega[i];
            ctrl->rpm_target[i] = ik.rpm[i];
        }
        ctrl->vx_eff = ik.vx_eff;
        ctrl->vy_eff = ik.vy_eff;
        ctrl->wz_eff = ik.wz_eff;
    } else {
        for (i = 0; i < 4; ++i) {
            ctrl->omega_target[i] = 0.0f;
            ctrl->rpm_target[i] = 0.0f;
            ctrl->pwm_raw[i] = 0.0f;
            ctrl->pwm_out[i] = 0.0f;
        }
        ctrl->vx_eff = 0.0f;
        ctrl->vy_eff = 0.0f;
        ctrl->wz_eff = 0.0f;
        return;
    }

    max_pwm = clamp_pct(ctrl_finite_or(input->max_pwm_pct, 0.0f));
    if ((input->ctrl_flags & (uint8_t)PROTO_CTRL_PUSH_TORQUE_LIM) != 0U) {
        if (ctrl->push_pwm_pct < max_pwm) {
            max_pwm = ctrl->push_pwm_pct;
        }
    }

    if (max_pwm <= 0.0f) {
        chassis_clear_drive_state(ctrl);
        ctrl->stall_mask = 0U;
        return;
    }

    base_limit = max_pwm;

    for (i = 0; i < 4; ++i) {
        float raw = incremental_pi_step_limited(&ctrl->wheel_pi[i],
                                                ctrl->rpm_target[i],
                                                rpm_meas[i],
                                                base_limit);
        ctrl->pwm_raw[i] = raw;
        if (ctrl->current_loop_enabled != 0U) {
            float current_ref_a = raw * ctrl->current_full_scale_a / 100.0f;
            candidates[i] = current_loop_pi_step(&ctrl->current_loop[i],
                                                 current_ref_a, current_meas[i],
                                                 base_limit);
        } else {
            if (ctrl->current_loop[i].output != 0.0f ||
                ctrl->current_loop[i].base_output != 0.0f ||
                ctrl->current_loop[i].prev_error != 0.0f) {
                current_loop_pi_clear(&ctrl->current_loop[i]);
            }
            candidates[i] = raw;
        }
    }

    for (i = 0; i < 4; ++i) {
        if (stall_detector_update_adaptive(&ctrl->stall[i],
                                           candidates[i],
                                           rpm_meas[i],
                                           ctrl->rpm_target[i],
                                           max_pwm,
                                           ctrl->stall_limit_ratio,
                                           ctrl->stall_target_min_rpm,
                                           CTRL_DT_INNER) != 0U) {
            mask |= (uint8_t)(1U << i);
        }
    }
    ctrl->stall_mask = mask;
    if (mask != 0U) {
        /* Confirmed wheel stall (uncalibrated bench detector): hard trip.
         * Never apply a 20 % "hold" torque and never auto-resume on wheel-speed
         * recovery. Clear all demand-side state, keep pwm_out at zero and latch
         * stall_latched until chassis_ctrl_reset(). The App layer maps this to
         * active BRAKE on all four wheels and a persistent fault latch. */
        chassis_clear_drive_state(ctrl);
        ctrl->stall_mask = mask;
        ctrl->stall_latched = 1U;
        return;
    }
    for (i = 0; i < 4; ++i) {
        ctrl->pwm_out[i] = ctrl_sym_clampf(candidates[i], max_pwm);
    }
}
