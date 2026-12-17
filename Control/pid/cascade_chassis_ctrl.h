/**
 * @file cascade_chassis_ctrl.h
 * @brief Full cascaded chassis controller for the four-wheel mecanum robot.
 *
 * Signal path:
 *   desired body twist + vision trim
 *     -> 100 Hz vision X/Y PID + heading-lock / vision-yaw PID
 *     -> per-axis acceleration slew limiter
 *     -> equal-ratio mecanum IK (rad/s and rpm targets)
 *     -> 200 Hz four-wheel incremental PI speed loops (with dead-zone FF)
 *     -> push-mode dynamic PWM ceiling [-> optional current-loop PI hook]
 *     -> per-wheel stall detection -> LATCHED trip: zero target/PWM, stall_mask,
 *        stall_latched; only chassis_ctrl_reset() clears it (App brakes actively)
 *
 * Pure C99, FPU-friendly float, zero HAL/RTOS/heap. The caller owns the
 * scheduling: invoke chassis_ctrl_step() every CTRL_DT_INNER (5 ms). The
 * outer loop runs automatically on every CTRL_OUTER_DIVIDER-th call (10 ms).
 * Units: SI (m, s, rad, m/s, rad/s, m/s^2) except wheel feedback in rpm,
 * PWM outputs in percent [-100,+100], and optional phase currents in A.
 */
#ifndef CASCADE_CHASSIS_CTRL_H
#define CASCADE_CHASSIS_CTRL_H

#include "pid_controller.h"
#include "../kinematics/mecanum_kinematics.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Optional innermost current-loop PI. It is the same incremental PI primitive
 * with output in PWM duty percent. When the hook is enabled, each speed PI's
 * percent output is interpreted as a torque/current reference scaled by
 * current_full_scale_a; the current loop then regulates measured phase
 * current to that reference. Default enabled=0 bypasses it entirely.
 */
typedef incremental_pi_t current_loop_pi_t;

typedef struct {
    mecanum_model_t model;               /**< kinematics model (default or custom) */

    pid_config_t visual_x_pid;           /**< position error X (m) -> velocity correction (m/s) */
    pid_config_t visual_y_pid;           /**< position error Y (m) -> velocity correction (m/s) */
    pid_config_t visual_yaw_pid;         /**< free-heading visual yaw error (rad) -> wz trim (rad/s) */
    pid_config_t heading_pid;            /**< yaw-lock angular PID: rad -> wz (rad/s) */

    float speed_kp;                      /**< PWM% per rpm */
    float speed_ki;                      /**< PWM% per (rpm*s) */
    float speed_ff_deadzone_pct;         /**< static-friction feed-forward, PWM% */
    float speed_ff_min_rpm;              /**< feed-forward only above this |target rpm| */

    float max_wheel_rpm;                 /**< IK equal-ratio speed ceiling for each wheel */
    float slew_ax_max;                   /**< m/s^2 */
    float slew_ay_max;                   /**< m/s^2 */
    float slew_alpha_z_max;              /**< rad/s^2 */

    float default_max_pwm_pct;           /**< default symmetric wheel PI ceiling, 0..100 */
    float push_pwm_pct;                  /**< additional ceiling when PUSH_TORQUE_LIM is set, 0..100 */

    float stall_pwm_threshold_pct;       /**< |PWM| must exceed this to count toward stall */
    float stall_min_rpm;                 /**< |rpm| below this counts as zero speed */
    float stall_hold_ms;                 /**< persistence before a wheel latches */
    float stall_limit_ratio;             /**< adaptive threshold ratio of active ceiling (default 0.80) */
    float stall_target_min_rpm;          /**< minimum |rpm_target| to allow stall detection (default 2.0) */

    uint8_t current_loop_enabled;        /**< 0 = bypass hook (default), 1 = engage */
    float current_full_scale_a;          /**< amps represented by 100% speed-PI output */
    float current_kp;                    /**< current PI: PWM% per A */
    float current_ki;                    /**< current PI: PWM% per (A*s) */
    float current_out_limit_pct;         /**< initial current PI symmetric limit, percent */
} chassis_ctrl_config_t;

/** One command/feedback sample for chassis_ctrl_step(). */
typedef struct {
    float vx_cmd;                        /**< desired body forward velocity, m/s */
    float vy_cmd;                        /**< desired body left velocity, m/s */
    float wz_cmd;                        /**< desired CCW yaw rate when not yaw-locked, rad/s */
    uint8_t ctrl_flags;                  /**< PROTO_CTRL_ENABLE / YAW_LOCK / PUSH_TORQUE_LIM / SOFT_ESTOP */

    float err_x;                         /**< visual X error (target - actual), m */
    float err_y;                         /**< visual Y error (target - actual), m */
    float err_yaw;                       /**< visual yaw error (target - actual), rad */
    uint8_t vision_closed_loop;          /**< nonzero: engage outer visual PID trim;
                                              with YAW_LOCK err_yaw shifts the heading reference,
                                              without YAW_LOCK it adds a wz trim via visual_yaw_pid */
    float target_yaw;                    /**< heading lock reference when YAW_LOCK is set, rad */
    float meas_yaw;                      /**< measured/fused heading for the heading PID, rad */

    float max_pwm_pct;                   /**< dynamic PWM ceiling 0..100 (NaN/out of range clamped) */
    float accel_limit;                   /**< >0 caps both linear slew limits (m/s^2); <=0 uses config */
    float wheel_rpm[4];                  /**< measured output-shaft speeds FL FR RL RR, rpm */
    float phase_current_a[4];            /**< optional measured phase currents, A (hook enabled only) */
} chassis_ctrl_input_t;

typedef struct {
    /* Configuration copied at init. */
    mecanum_model_t model;
    pid_controller_t visual_x_pid;
    pid_controller_t visual_y_pid;
    pid_controller_t visual_yaw_pid;
    pid_controller_t heading_pid;
    slew_limiter_t slew;
    incremental_pi_t wheel_pi[4];
    stall_detector_t stall[4];
    current_loop_pi_t current_loop[4];

    float max_wheel_rad_s;
    float slew_ax_max;
    float slew_ay_max;
    float slew_alpha_z_max;
    float push_pwm_pct;
    float stall_limit_ratio;
    float stall_target_min_rpm;
    float current_full_scale_a;
    uint8_t current_loop_enabled;

    /* Live command/telemetry. */
    uint32_t tick_count;                 /**< inner ticks since enable/reset */
    float vx_des;                        /**< outer-loop forward target before slew, m/s */
    float vy_des;                        /**< outer-loop lateral target before slew, m/s */
    float wz_des;                        /**< outer-loop yaw-rate target before slew, rad/s */
    float ax_applied;                    /**< linear X slew cap used this outer tick, m/s^2 */
    float ay_applied;                    /**< linear Y slew cap used this outer tick, m/s^2 */
    float vx_limited;                    /**< slew-limited body vx before IK, m/s */
    float vy_limited;                    /**< slew-limited body vy before IK, m/s */
    float wz_limited;                    /**< slew-limited body wz before IK, rad/s */
    float vx_eff;                        /**< effective vx actually sent to IK, m/s */
    float vy_eff;                        /**< effective vy actually sent to IK, m/s */
    float wz_eff;                        /**< effective wz actually sent to IK, rad/s */
    float omega_target[4];               /**< post-IK wheel target angular speed, rad/s */
    float rpm_target[4];                 /**< post-IK wheel target speed, rpm */
    float pwm_raw[4];                    /**< speed/current-PI candidate this tick (zero when tripped/latched) */
    float pwm_out[4];                    /**< final applied PWM command, percent, FL FR RL RR; zero on trip */
    float vx_meas;                       /**< wheel-FK measured body vx, m/s */
    float vy_meas;                       /**< wheel-FK measured body vy, m/s */
    float wz_meas;                       /**< wheel-FK measured yaw rate, rad/s */
    uint8_t ik_saturated;                /**< IK common-ratio limiting was active */
    uint8_t stall_mask;                  /**< bit0..3 = FL/FR/RL/RR, mirrored in protocol_types.h */
    uint8_t stall_latched;               /**< confirmed stall: zero output latched until chassis_ctrl_reset() */
} chassis_ctrl_t;

/** Populate a complete set of safe default tunings and the default kinematics. */
void chassis_ctrl_default_config(chassis_ctrl_config_t *config);

/** Initialize controller from config (NULL selects defaults). All states reset. */
void chassis_ctrl_init(chassis_ctrl_t *ctrl, const chassis_ctrl_config_t *config);

/** Disable outputs and clear every dynamic state; configuration is retained. */
void chassis_ctrl_reset(chassis_ctrl_t *ctrl);

/** Execute one 200 Hz tick using the configuration copied into ctrl. */
void chassis_ctrl_step(chassis_ctrl_t *ctrl, const chassis_ctrl_input_t *input);

/** Optional current-loop hook helpers (bypassed by default). */
void current_loop_pi_init(current_loop_pi_t *loop, float kp, float ki, float dt, float out_limit_pct);
float current_loop_pi_step(current_loop_pi_t *loop, float current_ref_a, float current_meas_a, float limit_pct);
void current_loop_pi_clear(current_loop_pi_t *loop);

#ifdef __cplusplus
}
#endif

#endif /* CASCADE_CHASSIS_CTRL_H */
