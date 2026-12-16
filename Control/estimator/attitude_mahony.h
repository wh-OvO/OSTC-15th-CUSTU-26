/**
 * @file attitude_mahony.h
 * @brief Lightweight 6-axis Mahony attitude estimator for Cortex-M4F.
 *
 * Quaternion q = [w,x,y,z] rotates body-frame vectors to the world frame.
 * World frame is right-handed with +Z up; stationary accelerometer specific
 * force points to world +Z. Body frames follow +X forward, +Y left, +Z up.
 * All physical quantities are SI (rad, rad/s, s); accelerometer units cancel
 * because measurements are normalized.
 *
 * Pure C99, single precision only, no HAL/RTOS/dynamic allocation.
 */
#ifndef ATTITUDE_MAHONY_H
#define ATTITUDE_MAHONY_H

#include "../control_config.h"
#include "../control_math.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float q[4];                 /**< unit quaternion w,x,y,z (body -> world) */
    float kp;                   /**< proportional accelerometer feedback gain */
    float ki;                   /**< integral feedback gain */
    float sample_dt;            /**< default sample period, s (used when update dt <= 0) */
    float integral[3];          /**< integral feedback state, rad/s */
    float integral_limit;       /**< symmetric saturation for each integral term, rad/s */
    float gyro_bias[3];         /**< boot-time static gyro zero-rate offset, rad/s (raw - bias = corrected body rate) */
    float gyro_corrected[3];    /**< last compensated body angular rates, rad/s */
    float yaw_rate;             /**< last compensated body-Z rate for odometry, rad/s */
    float roll;                 /**< last Euler roll, rad */
    float pitch;                /**< last Euler pitch, rad */
    float yaw;                  /**< last wrapped Euler yaw, rad, CCW positive */
    float accel_norm;           /**< last raw accelerometer norm */
    float accel_used;           /**< 1 if the last update applied accelerometer correction */
    uint32_t sample_count;      /**< number of accepted updates */
} mahony_t;

/** Initialize gains/sample period, identity quaternion and zero gyro bias. */
void mahony_init(mahony_t *est, float kp, float ki, float sample_dt);

/** Reset attitude/integrator/outputs but keep gains, dt and gyro bias. */
void mahony_reset(mahony_t *est);

/**
 * Boot-time stationary gyro calibration.
 * gyro_xyz is a packed array [gx0,gy0,gz0, gx1,gy1,gz1, ...], count samples.
 * The average raw reading becomes gyro_bias. Attitude is reset to identity and
 * the Mahony integrator is cleared; non-finite samples are skipped. If no
 * valid finite sample exists the previous bias is retained.
 */
void mahony_calibrate_gyro(mahony_t *est, const float *gyro_xyz, uint32_t count);

/**
 * Propagate and correct one 6-axis sample.
 * @param ax,ay,az accelerometer reading (any consistent unit; normalized here)
 * @param gx,gy,gz raw gyro body rates, rad/s (static bias removed internally)
 * @param dt sample interval, s; <= 0 or non-finite selects est->sample_dt
 * @return 1 when accelerometer feedback was used, 0 otherwise (gyro-only step,
 *         zero/non-finite accel or invalid dt).
 *
 * The gyro is corrected by raw - boot bias + integral feedback + kp*(a x v),
 * where v is the estimated world-up direction expressed in the body frame.
 * The quaternion is integrated with the corrected body rates and renormalized
 * on every accepted sample. gyro_corrected[] and yaw_rate contain the final
 * compensated rates used by the integrator.
 */
uint8_t mahony_update(mahony_t *est,
                      float ax, float ay, float az,
                      float gx, float gy, float gz,
                      float dt);

/** Extract ZYX Euler angles from the current quaternion (outputs optional). */
void mahony_get_euler(const mahony_t *est, float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif /* ATTITUDE_MAHONY_H */
