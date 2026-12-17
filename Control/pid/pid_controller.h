/**
 * @file pid_controller.h
 * @brief Speed-loop incremental PI, outer-loop PID, slew limiter and stall guard.
 *
 * Pure C99, single precision, no HAL/RTOS/heap. The heading helpers operate on
 * radians in the right-handed chassis frame (CCW positive).
 */
#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "../control_config.h"
#include "../control_math.h"
#include "protocol_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 1. Incremental PI dedicated to the 200 Hz wheel-speed inner loop            */
/* ========================================================================== */

typedef struct {
    float kp;               /**< output units per rpm */
    float ki;               /**< output units per (rpm * s) */
    float dt;               /**< loop period, s */
    float ff_deadzone;      /**< signed static-friction feed-forward magnitude */
    float ff_min_target;    /**< apply feed-forward when |target| exceeds this (<=0: target != 0) */
    float out_limit;        /**< default symmetric output limit, >= 0 */
    float base_output;      /**< accumulated PI base (without feed-forward) */
    float output;           /**< last applied command, including feed-forward and limits */
    float prev_error;       /**< previous speed error, rpm */
    float prev_ff;          /**< last feed-forward value (diagnostic) */
    uint8_t saturated;      /**< 1 if last step was clamped */
} incremental_pi_t;

void incremental_pi_init(incremental_pi_t *pi,
                         float kp, float ki, float dt,
                         float ff_deadzone, float ff_min_target,
                         float out_limit);

/** Clear accumulator, previous error and output (full soft restart). */
void incremental_pi_clear(incremental_pi_t *pi);

/**
 * Bumpless restart: output and accumulator clear to zero, while the previous
 * error is seeded from the present target/measurement so the next step has no
 * proportional kick from history.
 */
void incremental_pi_bumpless_reset(incremental_pi_t *pi, float target, float measured);

/** Update the stored symmetric output limit. */
void incremental_pi_set_limit(incremental_pi_t *pi, float out_limit);

/** Step using the stored symmetric output limit. */
float incremental_pi_step(incremental_pi_t *pi, float target, float measured);

/**
 * Step with a dynamic symmetric PWM/torque ceiling (e.g. push mode). The
 * integral increment is suppressed when the candidate output is saturated
 * and the error would drive it farther into the limit. Non-finite inputs are
 * treated as zero; negative limits are folded to their magnitude.
 */
float incremental_pi_step_limited(incremental_pi_t *pi,
                                  float target, float measured,
                                  float out_limit);

/* ========================================================================== */
/* 2. Positional PID for outer vision/pose loops and angle locking            */
/* ========================================================================== */

typedef struct {
    float kp;                         /**< output per error unit */
    float ki;                         /**< output per (error unit * s) */
    float kd;                         /**< output per (error unit / s) */
    float dt;                         /**< loop period, s */
    float out_min;                    /**< minimum output */
    float out_max;                    /**< maximum output */
    float integral_min;               /**< integral anti-windup lower bound */
    float integral_max;               /**< integral anti-windup upper bound */
    float derivative_alpha;           /**< derivative LPF in [0,1]; 1 = unfiltered */
    float integral_separation;        /**< integrate only while |e| <= this; <=0 disables separation */
    uint8_t derivative_on_measurement;/**< 1 = derivative first on measurement (no target kick), 0 = on error */
} pid_config_t;

typedef struct {
    float kp;
    float ki;
    float kd;
    float dt;
    float out_min;
    float out_max;
    float integral_min;
    float integral_max;
    float derivative_alpha;
    float integral_separation;
    uint8_t derivative_on_measurement;
    float integral;             /**< integral state, output units */
    float prev_error;           /**< previous error (for D-on-error / diagnostics) */
    float prev_measurement;     /**< previous measurement (for derivative-first) */
    float prev_derivative;      /**< filtered derivative state */
    float p_term;               /**< last P contribution */
    float i_term;               /**< last I contribution */
    float d_term;               /**< last filtered D contribution */
    float output;               /**< last saturated output */
    uint8_t initialized;        /**< derivative history initialized */
    uint8_t saturated;          /**< 1 if last output was clamped */
} pid_controller_t;

void pid_init(pid_controller_t *pid, const pid_config_t *config);

/** Clear integral, derivative history and outputs; next step initializes history. */
void pid_reset(pid_controller_t *pid);

/** Linear positional PID: output drives target - measured toward zero. */
float pid_step(pid_controller_t *pid, float target, float measured);

/**
 * Angular positional PID: error = wrap_pi(target - measured); derivative uses
 * shortest wrapped increments, so crossing +179deg <-> -179deg never produces
 * a 2*pi derivative kick or a long-way rotation command.
 */
float pid_step_angle(pid_controller_t *pid, float target_rad, float measured_rad);

/* ========================================================================== */
/* 3. Per-axis acceleration slew limiter                                      */
/* ========================================================================== */

typedef struct {
    float ax_max;           /**< forward/back acceleration limit, m/s^2 */
    float ay_max;           /**< lateral acceleration limit, m/s^2 */
    float alpha_z_max;      /**< angular acceleration limit, rad/s^2 */
    float vx;               /**< limited output */
    float vy;
    float wz;
} slew_limiter_t;

void slew_limiter_init(slew_limiter_t *limiter, float ax_max, float ay_max, float alpha_z_max);
void slew_limiter_reset(slew_limiter_t *limiter);

/**
 * Move the limited output toward the target by at most limit*dt independently
 * on each axis. dt <= 0 or non-positive limits keep the affected axis still.
 * Output pointers are optional; internal states are always updated.
 */
void slew_limiter_step(slew_limiter_t *limiter,
                       float target_vx, float target_vy, float target_wz,
                       float dt,
                       float *out_vx, float *out_vy, float *out_wz);

/* ========================================================================== */
/* 4. Per-wheel encoder stall detector                                        */
/* ========================================================================== */

typedef struct {
    float pwm_threshold;    /**< |pwm_pct| must be strictly greater than this */
    float min_rpm;          /**< |meas_rpm| must be strictly less than this to count as stalled */
    float hold_ms;          /**< persistence required before latching, ms */
    float timer_ms;         /**< current persistence timer, ms */
    uint8_t triggered;      /**< latched while the wheel remains stalled */
} stall_detector_t;

void stall_detector_init(stall_detector_t *det,
                         float pwm_threshold_pct, float min_rpm, float hold_ms);
void stall_detector_reset(stall_detector_t *det);

/**
 * Update one wheel. While |pwm| > threshold and |rpm| < min_rpm, accumulate
 * time; reaching hold_ms latches triggered=1. Once latched, it stays latched
 * under a derated PWM (so the protection cannot chatter), and clears only
 * after speed recovers to |meas_rpm| >= min_rpm, or after reset/disable.
 * Returns the resulting triggered flag.
 */
uint8_t stall_detector_update(stall_detector_t *det,
                              float pwm_pct, float meas_rpm, float dt_s);

/**
 * Adaptive-ceiling variant of stall_detector_update() (P0-3 fix).
 * Computes effective threshold = min(det->pwm_threshold, ratio * active_limit_pct)
 * (when active_limit_pct > 0 and ratio in (0, 1]) and requires:
 *   |target_rpm| > min_target_rpm, |pwm_pct| >= effective_threshold,
 *   |meas_rpm| < det->min_rpm, and |meas_rpm| < 0.5 * |target_rpm|.
 * Solves the blind spot where PUSH_TORQUE_LIM (45%) or max_pwm_pct <= 65%
 * previously made |pwm| > 65% mathematically unreachable.
 *
 * NOTE: this primitive's own triggered flag still clears when wheel speed
 * returns. cascade_chassis_ctrl no longer uses that recovery to resume drive:
 * on any triggered wheel it latches stall_latched with zero target/output and
 * stays tripped until chassis_ctrl_reset() (App revokes + actively brakes).
 * All thresholds are uncalibrated bench initials, not vehicle-tuned values.
 */
uint8_t stall_detector_update_adaptive(stall_detector_t *det,
                                       float pwm_pct, float meas_rpm,
                                       float target_rpm, float active_limit_pct,
                                       float limit_ratio, float min_target_rpm,
                                       float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* PID_CONTROLLER_H */
