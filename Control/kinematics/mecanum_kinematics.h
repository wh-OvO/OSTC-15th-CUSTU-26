/**
 * @file mecanum_kinematics.h
 * @brief Four-wheel mecanum IK/FK and fused local odometry.
 *
 * Frame convention: +X forward, +Y left, +Z up, yaw CCW positive.
 * Wheel indices: 0=FL, 1=FR, 2=RL, 3=RR (identical to Protocol/protocol_types.h).
 * SI units throughout the public API: m, s, rad, rad/s, m/s.
 */
#ifndef MECANUM_KINEMATICS_H
#define MECANUM_KINEMATICS_H

#include "../control_config.h"
#include "../control_math.h"
#include "protocol_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MECANUM_LAYOUT_TOP_X = CTRL_MECANUM_LAYOUT_TOP_X,
    MECANUM_LAYOUT_CONTACT_X = CTRL_MECANUM_LAYOUT_CONTACT_X
} mecanum_layout_t;

/** Precomputed kinematics model. Both roller layouts can coexist at runtime. */
typedef struct {
    float radius;                    /**< wheel radius R, m */
    float lx;                        /**< half distance between front/rear axles, m */
    float ly;                        /**< half distance between left/right wheels, m */
    float yaw_arm;                   /**< active yaw lever arm, m (+k for TOP_X, lx-ly for CONTACT_X) */
    mecanum_layout_t layout;
    float inv[4][3];                 /**< omega_i = inv[i][0]*vx + inv[i][1]*vy + inv[i][2]*wz */
    float fwd[3][4];                 /**< [vx,vy,wz]^T = fwd * omega */
} mecanum_model_t;

/** Output of IK. omega/rpm are post-limiting and valid only when valid != 0. */
typedef struct {
    float omega[4];                  /**< wheel angular speed, rad/s, FL FR RL RR */
    float rpm[4];                    /**< wheel speed, rev/min, signed */
    float vx_eff;                    /**< effective body vx after common scaling, m/s */
    float vy_eff;                    /**< effective body vy after common scaling, m/s */
    float wz_eff;                    /**< effective body wz after common scaling, rad/s */
    float scale;                     /**< common scale in [0, 1] */
    uint8_t saturated;               /**< 1 when at least one wheel was above the limit */
    uint8_t valid;                   /**< 0 for invalid arguments / non-finite command */
} mecanum_solution_t;

/** Three-axis velocity in the right-handed chassis frame. */
typedef struct {
    float vx;                        /**< forward, m/s */
    float vy;                        /**< left, m/s */
    float wz;                        /**< CCW-positive yaw rate, rad/s */
} chassis_vel_t;

/** Inputs for one 200 Hz odometry step. */
typedef struct {
    float wheel_omega[4];            /**< signed measured wheel speeds, rad/s (FL FR RL RR) */
    float imu_yaw;                   /**< fused IMU heading, rad (used if imu_yaw_valid) */
    float imu_gz;                    /**< gyro Z after bias compensation, rad/s */
    float dt;                        /**< update period, s (normally CTRL_DT_INNER) */
    uint8_t imu_yaw_valid;           /**< nonzero: prefer IMU yaw for heading */
    uint8_t imu_gz_valid;            /**< nonzero: use imu_gz if no absolute IMU yaw is valid */
} odom_input_t;

/**
 * Local odometry state. flags uses PROTO_ODOM_FLAG_* from protocol_types.h.
 * x/y/yaw are in the fixed initial odometry frame; vx/vy are body-frame m/s.
 */
typedef struct {
    float x;                         /**< local X, m */
    float y;                         /**< local Y, m */
    float yaw;                       /**< heading, rad, normalized to [-pi, +pi) */
    float vx;                        /**< wheel-FK body forward velocity, m/s */
    float vy;                        /**< wheel-FK body left velocity, m/s */
    float wz_wheel;                  /**< wheel-FK yaw rate, rad/s */
    float wz_used;                   /**< yaw rate actually used for integration, rad/s */
    float vx_world;                  /**< midpoint world X velocity, m/s */
    float vy_world;                  /**< midpoint world Y velocity, m/s */
    float imu_gz;                    /**< last received gyro Z, rad/s */
    float imu_yaw_raw;               /**< last received raw IMU yaw, rad */
    float imu_yaw_offset;            /**< heading trim: odom_yaw = imu_yaw + offset */
    float last_imu_yaw;              /**< last valid absolute IMU yaw, rad */
    float last_vision_dx;            /**< cached visual trim X, m */
    float last_vision_dy;            /**< cached visual trim Y, m */
    float last_vision_dyaw;          /**< cached visual trim yaw, rad */
    uint32_t update_count;           /**< number of accepted integration steps */
    uint8_t has_imu_yaw;             /**< 1 once an absolute IMU yaw sample was accepted */
    uint8_t flags;                   /**< PROTO_ODOM_FLAG_VALID / VIS_CORRECT / IMU_FUSED */
    const mecanum_model_t *model;    /**< borrowed model pointer; must outlive odom */
} odom_t;

/* ------------------------------ model setup ------------------------------- */

/** Fill a model for an explicit roller layout using compile-time geometry. */
void mecanum_model_init(mecanum_model_t *model, mecanum_layout_t layout);

/** Fill the compile-time default model (CTRL_MECANUM_LAYOUT). */
void mecanum_model_default(mecanum_model_t *model);

/* --------------------------- forward / inverse ---------------------------- */

/**
 * Inverse kinematics with common equal-ratio saturation.
 *
 * omega_i = (vx + sigma_i*vy + c_i*wz) / R. If max_i |omega_i| exceeds
 * max_wheel_rad_s, every wheel is multiplied by the same scale in [0,1], so
 * the commanded twist direction is preserved. Non-finite commands become zero.
 */
void mecanum_ik(const mecanum_model_t *model,
                float vx, float vy, float wz,
                float max_wheel_rad_s,
                mecanum_solution_t *out);

/** Forward kinematics omega -> (vx, vy, wz). Non-finite wheel values count as zero. */
void mecanum_fk(const mecanum_model_t *model,
                const float omega[4],
                chassis_vel_t *out);

float mecanum_rpm_to_rad_s(float rpm);
float mecanum_rad_s_to_rpm(float omega);

/* ------------------------------- odometry --------------------------------- */

/** Initialize to pose (0,0,0), zero speed, VALID flag set. */
void odom_init(odom_t *odom, const mecanum_model_t *model);

/**
 * Reset pose to (x, y, yaw), zero velocities and correction flags. If an IMU
 * yaw has already been observed, the IMU offset is re-aligned so the next step
 * does not undo the reset.
 */
void odom_reset(odom_t *odom, float x, float y, float yaw);

/**
 * Integrate one sample with explicit midpoint / RK2 translation.
 *
 * Heading source priority:
 *   1) imu_yaw_valid && finite(imu_yaw): absolute fused heading
 *      (odom_yaw = wrap(imu_yaw + imu_yaw_offset));
 *   2) otherwise imu_gz_valid && finite(imu_gz): integrate IMU gyro Z;
 *   3) otherwise integrate wheel-FK wz.
 * The midpoint heading is theta_prev + 0.5*delta_theta. Body wheel velocity
 * is rotated by the midpoint heading and integrated over dt. A rejected
 * (dt <= 0 / non-finite) sample leaves the pose untouched.
 */
void odom_update(odom_t *odom, const mecanum_model_t *model, const odom_input_t *input);

/**
 * Apply a vision correction in SI units.
 *   PROTO_VIS_MODE_OFF            : cache only, no pose change.
 *   PROTO_VIS_MODE_REL_ALIGN      : x += dx; y += dy; yaw = wrap(yaw + dyaw).
 *   PROTO_VIS_MODE_ABS_ODOM_RESET : x = dx; y = dy; yaw = wrap(dyaw).
 * dx/dy are in the local odometry frame; dyaw is radians. Relative/absolute
 * corrections also re-align the IMU heading offset. Any other mode is ignored.
 */
void odom_apply_vision(odom_t *odom, float dx, float dy, float dyaw, uint8_t vis_mode);

#ifdef __cplusplus
}
#endif

#endif /* MECANUM_KINEMATICS_H */
