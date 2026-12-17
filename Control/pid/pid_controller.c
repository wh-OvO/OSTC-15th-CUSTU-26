/**
 * @file pid_controller.c
 * @brief Control primitives: incremental PI, positional PID, slew, stall guard.
 */
#include "pid_controller.h"
#include <string.h>

/* ------------------------------ incremental PI ----------------------------- */

void incremental_pi_init(incremental_pi_t *pi,
                         float kp, float ki, float dt,
                         float ff_deadzone, float ff_min_target,
                         float out_limit)
{
    if (pi == NULL) {
        return;
    }
    memset(pi, 0, sizeof(*pi));
    pi->kp = ctrl_finite_or(kp, 0.0f);
    pi->ki = ctrl_finite_or(ki, 0.0f);
    pi->dt = (isfinite(dt) && dt > 0.0f) ? dt : 0.0f;
    pi->ff_deadzone = fabsf(ctrl_finite_or(ff_deadzone, 0.0f));
    pi->ff_min_target = ctrl_finite_or(ff_min_target, 0.0f);
    pi->out_limit = fabsf(ctrl_finite_or(out_limit, 0.0f));
}

void incremental_pi_clear(incremental_pi_t *pi)
{
    if (pi == NULL) {
        return;
    }
    pi->base_output = 0.0f;
    pi->output = 0.0f;
    pi->prev_error = 0.0f;
    pi->prev_ff = 0.0f;
    pi->saturated = 0U;
}

void incremental_pi_bumpless_reset(incremental_pi_t *pi, float target, float measured)
{
    if (pi == NULL) {
        return;
    }
    pi->base_output = 0.0f;
    pi->output = 0.0f;
    pi->prev_ff = 0.0f;
    pi->saturated = 0U;
    pi->prev_error = ctrl_finite_or(target, 0.0f) - ctrl_finite_or(measured, 0.0f);
}

void incremental_pi_set_limit(incremental_pi_t *pi, float out_limit)
{
    if (pi == NULL) {
        return;
    }
    pi->out_limit = fabsf(ctrl_finite_or(out_limit, 0.0f));
}

float incremental_pi_step_limited(incremental_pi_t *pi,
                                  float target, float measured,
                                  float out_limit)
{
    float limit;
    float e;
    float delta_p;
    float delta_i;
    float ff = 0.0f;
    float base;
    float total;
    uint8_t sat = 0U;

    if (pi == NULL) {
        return 0.0f;
    }
    limit = fabsf(ctrl_finite_or(out_limit, 0.0f));
    target = ctrl_finite_or(target, 0.0f);
    measured = ctrl_finite_or(measured, 0.0f);
    e = target - measured;

    if (pi->ff_deadzone > 0.0f) {
        uint8_t apply_ff = 0U;
        if (pi->ff_min_target <= 0.0f) {
            apply_ff = (target != 0.0f) ? 1U : 0U;
        } else {
            apply_ff = (fabsf(target) > pi->ff_min_target) ? 1U : 0U;
        }
        if (apply_ff != 0U) {
            ff = (target > 0.0f) ? pi->ff_deadzone : -pi->ff_deadzone;
        }
    }
    /* Feed-forward by itself can never exceed the available ceiling. */
    ff = ctrl_sym_clampf(ff, limit);

    delta_p = pi->kp * (e - pi->prev_error);
    delta_i = pi->ki * pi->dt * e;

    base = pi->base_output + delta_p + delta_i;
    total = base + ff;

    if (total > limit) {
        sat = 1U;
        total = limit;
        /* Conditional integration / back-calculation: keep the PI base on
         * the reachable boundary instead of banking the excess delta_i. */
        base = total - ff;
    } else if (total < -limit) {
        sat = 1U;
        total = -limit;
        base = total - ff;
    }

    if (!isfinite(base) || !isfinite(total)) {
        base = 0.0f;
        total = 0.0f;
        sat = 1U;
    }
    pi->base_output = base;
    pi->output = total;
    pi->prev_error = e;
    pi->prev_ff = ff;
    pi->saturated = sat;
    return total;
}

float incremental_pi_step(incremental_pi_t *pi, float target, float measured)
{
    if (pi == NULL) {
        return 0.0f;
    }
    return incremental_pi_step_limited(pi, target, measured, pi->out_limit);
}

/* -------------------------------- positional PID --------------------------- */

static float pid_apply_limits(const pid_controller_t *pid, float value)
{
    return ctrl_clampf(value, pid->out_min, pid->out_max);
}

static float pid_scale_i(const pid_controller_t *pid, float value)
{
    return ctrl_clampf(value, pid->integral_min, pid->integral_max);
}

void pid_init(pid_controller_t *pid, const pid_config_t *config)
{
    float a;
    if (pid == NULL) {
        return;
    }
    memset(pid, 0, sizeof(*pid));
    if (config == NULL) {
        pid->derivative_alpha = 1.0f;
        pid->out_min = -1.0f;
        pid->out_max = 1.0f;
        pid->integral_min = -1.0f;
        pid->integral_max = 1.0f;
        pid->dt = 0.0f;
        return;
    }
    pid->kp = ctrl_finite_or(config->kp, 0.0f);
    pid->ki = ctrl_finite_or(config->ki, 0.0f);
    pid->kd = ctrl_finite_or(config->kd, 0.0f);
    pid->dt = (isfinite(config->dt) && config->dt > 0.0f) ? config->dt : 0.0f;
    pid->out_min = ctrl_finite_or(config->out_min, -1.0f);
    pid->out_max = ctrl_finite_or(config->out_max, 1.0f);
    if (pid->out_min > pid->out_max) {
        float t = pid->out_min;
        pid->out_min = pid->out_max;
        pid->out_max = t;
    }
    pid->integral_min = ctrl_finite_or(config->integral_min, pid->out_min);
    pid->integral_max = ctrl_finite_or(config->integral_max, pid->out_max);
    if (pid->integral_min > pid->integral_max) {
        float t = pid->integral_min;
        pid->integral_min = pid->integral_max;
        pid->integral_max = t;
    }
    a = ctrl_finite_or(config->derivative_alpha, 1.0f);
    pid->derivative_alpha = ctrl_clampf(a, 0.0f, 1.0f);
    pid->integral_separation = ctrl_finite_or(config->integral_separation, 0.0f);
    pid->derivative_on_measurement = (config->derivative_on_measurement != 0U) ? 1U : 0U;
}

void pid_reset(pid_controller_t *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->prev_derivative = 0.0f;
    pid->p_term = 0.0f;
    pid->i_term = 0.0f;
    pid->d_term = 0.0f;
    pid->output = 0.0f;
    pid->initialized = 0U;
    pid->saturated = 0U;
}

/* Shared positional core. raw_d is the unfiltered derivative contribution. */
static float pid_finish_step(pid_controller_t *pid, float e, float raw_d)
{
    float p = pid->kp * e;
    float i_candidate = pid->integral;
    float d = pid->derivative_alpha * raw_d +
              (1.0f - pid->derivative_alpha) * pid->prev_derivative;
    float raw_output;
    float output;
    uint8_t sat = 0U;

    if (pid->ki != 0.0f && pid->dt > 0.0f) {
        uint8_t integrate = 1U;
        if (pid->integral_separation > 0.0f &&
            fabsf(e) > pid->integral_separation) {
            integrate = 0U;
        }
        if (integrate != 0U) {
            i_candidate += pid->ki * pid->dt * e;
            i_candidate = pid_scale_i(pid, i_candidate);
        }
    }
    raw_output = p + i_candidate + d;
    output = pid_apply_limits(pid, raw_output);
    if (output != raw_output) {
        sat = 1U;
        if ((raw_output > pid->out_max && e > 0.0f) ||
            (raw_output < pid->out_min && e < 0.0f)) {
            /* Output is saturated in the direction the integrator would push:
             * do not commit this cycle's integral increment. */
            i_candidate = pid->integral;
            raw_output = p + i_candidate + d;
            output = pid_apply_limits(pid, raw_output);
        }
    }
    if (!isfinite(output) || !isfinite(i_candidate) || !isfinite(d)) {
        output = pid_apply_limits(pid, 0.0f);
        i_candidate = 0.0f;
        d = 0.0f;
        p = 0.0f;
        sat = 1U;
    }
    pid->integral = i_candidate;
    pid->p_term = p;
    pid->i_term = i_candidate;
    pid->d_term = d;
    pid->prev_derivative = d;
    pid->output = output;
    pid->saturated = sat;
    return output;
}

float pid_step(pid_controller_t *pid, float target, float measured)
{
    float e;
    float raw_d = 0.0f;
    uint8_t was_initialized;

    if (pid == NULL) {
        return 0.0f;
    }
    target = ctrl_finite_or(target, 0.0f);
    measured = ctrl_finite_or(measured, 0.0f);
    e = target - measured;
    was_initialized = pid->initialized;
    if (was_initialized == 0U) {
        pid->prev_error = e;
        pid->prev_measurement = measured;
        pid->prev_derivative = 0.0f;
        pid->initialized = 1U;
    } else if (pid->dt > 0.0f) {
        if (pid->derivative_on_measurement != 0U) {
            raw_d = -pid->kd * (measured - pid->prev_measurement) / pid->dt;
        } else {
            raw_d = pid->kd * (e - pid->prev_error) / pid->dt;
        }
    }
    pid->prev_error = e;
    pid->prev_measurement = measured;
    return pid_finish_step(pid, e, raw_d);
}

float pid_step_angle(pid_controller_t *pid, float target_rad, float measured_rad)
{
    float target;
    float measured;
    float e;
    float raw_d = 0.0f;
    uint8_t was_initialized;

    if (pid == NULL) {
        return 0.0f;
    }
    target = wrap_pi(target_rad);
    measured = wrap_pi(measured_rad);
    e = wrap_pi(target - measured);
    was_initialized = pid->initialized;
    if (was_initialized == 0U) {
        pid->prev_error = e;
        pid->prev_measurement = measured;
        pid->prev_derivative = 0.0f;
        pid->initialized = 1U;
    } else if (pid->dt > 0.0f) {
        if (pid->derivative_on_measurement != 0U) {
            raw_d = -pid->kd * wrap_pi(measured - pid->prev_measurement) / pid->dt;
        } else {
            raw_d = pid->kd * wrap_pi(e - pid->prev_error) / pid->dt;
        }
    }
    pid->prev_error = e;
    pid->prev_measurement = measured;
    return pid_finish_step(pid, e, raw_d);
}

/* --------------------------------- slew limiter ---------------------------- */

void slew_limiter_init(slew_limiter_t *limiter, float ax_max, float ay_max, float alpha_z_max)
{
    if (limiter == NULL) {
        return;
    }
    memset(limiter, 0, sizeof(*limiter));
    limiter->ax_max = fabsf(ctrl_finite_or(ax_max, 0.0f));
    limiter->ay_max = fabsf(ctrl_finite_or(ay_max, 0.0f));
    limiter->alpha_z_max = fabsf(ctrl_finite_or(alpha_z_max, 0.0f));
}

void slew_limiter_reset(slew_limiter_t *limiter)
{
    if (limiter == NULL) {
        return;
    }
    limiter->vx = 0.0f;
    limiter->vy = 0.0f;
    limiter->wz = 0.0f;
}

static float slew_axis(float current, float target, float max_rate, float dt)
{
    float step;
    float delta;
    target = ctrl_finite_or(target, 0.0f);
    if (!isfinite(dt) || dt <= 0.0f || !(max_rate > 0.0f) || !isfinite(max_rate)) {
        return current;
    }
    step = max_rate * dt;
    delta = target - current;
    if (delta > step) {
        delta = step;
    } else if (delta < -step) {
        delta = -step;
    }
    return current + delta;
}

void slew_limiter_step(slew_limiter_t *limiter,
                       float target_vx, float target_vy, float target_wz,
                       float dt,
                       float *out_vx, float *out_vy, float *out_wz)
{
    if (limiter == NULL) {
        return;
    }
    limiter->vx = slew_axis(limiter->vx, target_vx, limiter->ax_max, dt);
    limiter->vy = slew_axis(limiter->vy, target_vy, limiter->ay_max, dt);
    limiter->wz = slew_axis(limiter->wz, target_wz, limiter->alpha_z_max, dt);
    if (out_vx != NULL) {
        *out_vx = limiter->vx;
    }
    if (out_vy != NULL) {
        *out_vy = limiter->vy;
    }
    if (out_wz != NULL) {
        *out_wz = limiter->wz;
    }
}

/* -------------------------------- stall detector --------------------------- */

void stall_detector_init(stall_detector_t *det,
                         float pwm_threshold_pct, float min_rpm, float hold_ms)
{
    if (det == NULL) {
        return;
    }
    memset(det, 0, sizeof(*det));
    det->pwm_threshold = fabsf(ctrl_finite_or(pwm_threshold_pct, CTRL_DEFAULT_STALL_PWM_PCT));
    det->min_rpm = fabsf(ctrl_finite_or(min_rpm, CTRL_DEFAULT_STALL_MIN_RPM));
    det->hold_ms = fabsf(ctrl_finite_or(hold_ms, CTRL_DEFAULT_STALL_HOLD_MS));
}

void stall_detector_reset(stall_detector_t *det)
{
    if (det == NULL) {
        return;
    }
    det->timer_ms = 0.0f;
    det->triggered = 0U;
}

uint8_t stall_detector_update(stall_detector_t *det,
                              float pwm_pct, float meas_rpm, float dt_s)
{
    float pwm_abs;
    float rpm_abs;
    uint8_t stalled_condition;

    if (det == NULL) {
        return 0U;
    }
    pwm_pct = ctrl_finite_or(pwm_pct, 0.0f);
    meas_rpm = ctrl_finite_or(meas_rpm, 0.0f);
    pwm_abs = fabsf(pwm_pct);
    rpm_abs = fabsf(meas_rpm);
    stalled_condition = (pwm_abs > det->pwm_threshold && rpm_abs < det->min_rpm) ? 1U : 0U;

    if (det->triggered != 0U) {
        /* Latched protection: a reduced PWM is not evidence that the rotor
         * recovered. Clear only once real speed returns (or via reset). */
        if (rpm_abs >= det->min_rpm) {
            det->triggered = 0U;
            det->timer_ms = 0.0f;
        }
        return det->triggered;
    }

    if (stalled_condition != 0U) {
        if (isfinite(dt_s) && dt_s > 0.0f) {
            det->timer_ms += dt_s * 1000.0f;
        }
        if (det->timer_ms + 1.0e-4f >= det->hold_ms) {
            det->timer_ms = det->hold_ms;
            det->triggered = 1U;
        }
    } else {
        det->timer_ms = 0.0f;
    }
    return det->triggered;
}

uint8_t stall_detector_update_adaptive(stall_detector_t *det,
                                       float pwm_pct, float meas_rpm,
                                       float target_rpm, float active_limit_pct,
                                       float limit_ratio, float min_target_rpm,
                                       float dt_s)
{
    float pwm_abs;
    float rpm_abs;
    float tgt_abs;
    float eff_thr;
    uint8_t stalled_condition;

    if (det == NULL) {
        return 0U;
    }
    pwm_pct = ctrl_finite_or(pwm_pct, 0.0f);
    meas_rpm = ctrl_finite_or(meas_rpm, 0.0f);
    target_rpm = ctrl_finite_or(target_rpm, 0.0f);
    active_limit_pct = fabsf(ctrl_finite_or(active_limit_pct, 0.0f));
    limit_ratio = ctrl_finite_or(limit_ratio, CTRL_DEFAULT_STALL_LIMIT_RATIO);
    min_target_rpm = fabsf(ctrl_finite_or(min_target_rpm, CTRL_DEFAULT_STALL_TARGET_MIN_RPM));

    pwm_abs = fabsf(pwm_pct);
    rpm_abs = fabsf(meas_rpm);
    tgt_abs = fabsf(target_rpm);

    if (det->triggered != 0U) {
        if (rpm_abs >= det->min_rpm) {
            det->triggered = 0U;
            det->timer_ms = 0.0f;
        }
        return det->triggered;
    }

    eff_thr = det->pwm_threshold;
    if ((active_limit_pct > 0.0f) && (limit_ratio > 0.0f) && (limit_ratio <= 1.0f)) {
        float scaled = active_limit_pct * limit_ratio;
        if (scaled < eff_thr) {
            eff_thr = scaled;
        }
    }

    stalled_condition = ((tgt_abs > min_target_rpm) &&
                         (eff_thr > 0.0f) &&
                         (pwm_abs >= eff_thr) &&
                         (rpm_abs < det->min_rpm) &&
                         (rpm_abs < (0.5f * tgt_abs))) ? 1U : 0U;

    if (stalled_condition != 0U) {
        if (isfinite(dt_s) && dt_s > 0.0f) {
            det->timer_ms += dt_s * 1000.0f;
        }
        if (det->timer_ms + 1.0e-4f >= det->hold_ms) {
            det->timer_ms = det->hold_ms;
            det->triggered = 1U;
        }
    } else {
        det->timer_ms = 0.0f;
    }
    return det->triggered;
}
