/**
 * @file attitude_mahony.c
 * @brief Six-axis Mahony complementary attitude estimator.
 */
#include "attitude_mahony.h"
#include <string.h>

static void mahony_update_euler(mahony_t *est)
{
    float w = est->q[0];
    float x = est->q[1];
    float y = est->q[2];
    float z = est->q[3];
    float sin_pitch;
    float roll;
    float pitch;
    float yaw;

    roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    sin_pitch = ctrl_clampf(2.0f * (w * y - z * x), -1.0f, 1.0f);
    pitch = asinf(sin_pitch);
    yaw = wrap_pi(atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)));

    est->roll = ctrl_finite_or(roll, 0.0f);
    est->pitch = ctrl_finite_or(pitch, 0.0f);
    est->yaw = ctrl_finite_or(yaw, 0.0f);
}

static void mahony_clear_attitude(mahony_t *est)
{
    est->q[0] = 1.0f;
    est->q[1] = 0.0f;
    est->q[2] = 0.0f;
    est->q[3] = 0.0f;
    est->integral[0] = 0.0f;
    est->integral[1] = 0.0f;
    est->integral[2] = 0.0f;
    est->gyro_corrected[0] = 0.0f;
    est->gyro_corrected[1] = 0.0f;
    est->gyro_corrected[2] = 0.0f;
    est->yaw_rate = 0.0f;
    est->roll = 0.0f;
    est->pitch = 0.0f;
    est->yaw = 0.0f;
    est->accel_norm = 0.0f;
    est->accel_used = 0.0f;
    est->sample_count = 0U;
}

void mahony_init(mahony_t *est, float kp, float ki, float sample_dt)
{
    if (est == NULL) {
        return;
    }
    memset(est, 0, sizeof(*est));
    est->kp = fabsf(ctrl_finite_or(kp, 0.0f));
    est->ki = fabsf(ctrl_finite_or(ki, 0.0f));
    est->sample_dt = (isfinite(sample_dt) && sample_dt > 0.0f) ? sample_dt : CTRL_DT_INNER;
    est->integral_limit = 0.5f;
    mahony_clear_attitude(est);
}

void mahony_reset(mahony_t *est)
{
    if (est == NULL) {
        return;
    }
    mahony_clear_attitude(est);
}

void mahony_calibrate_gyro(mahony_t *est, const float *gyro_xyz, uint32_t count)
{
    uint32_t i;
    uint32_t valid = 0U;
    float sum[3] = {0.0f, 0.0f, 0.0f};

    if (est == NULL) {
        return;
    }
    if (gyro_xyz != NULL) {
        for (i = 0U; i < count; ++i) {
            float gx = gyro_xyz[i * 3U + 0U];
            float gy = gyro_xyz[i * 3U + 1U];
            float gz = gyro_xyz[i * 3U + 2U];
            if (isfinite(gx) && isfinite(gy) && isfinite(gz)) {
                sum[0] += gx;
                sum[1] += gy;
                sum[2] += gz;
                valid++;
            }
        }
    }
    if (valid > 0U) {
        float inv = 1.0f / (float)valid;
        est->gyro_bias[0] = sum[0] * inv;
        est->gyro_bias[1] = sum[1] * inv;
        est->gyro_bias[2] = sum[2] * inv;
    }
    mahony_clear_attitude(est);
}

uint8_t mahony_update(mahony_t *est,
                      float ax, float ay, float az,
                      float gx, float gy, float gz,
                      float dt)
{
    float accel_norm = 0.0f;
    float error[3] = {0.0f, 0.0f, 0.0f};
    float w;
    float x;
    float y;
    float z;
    float q0;
    float q1;
    float q2;
    float q3;
    float norm_sq;
    float inv_norm;
    float half_dt;
    uint8_t accel_ok = 0U;

    if (est == NULL) {
        return 0U;
    }
    if (!isfinite(dt) || dt <= 0.0f) {
        dt = est->sample_dt;
    }
    if (!isfinite(dt) || dt <= 0.0f) {
        return 0U;
    }
    ax = ctrl_finite_or(ax, 0.0f);
    ay = ctrl_finite_or(ay, 0.0f);
    az = ctrl_finite_or(az, 0.0f);
    gx = ctrl_finite_or(gx, 0.0f) - est->gyro_bias[0];
    gy = ctrl_finite_or(gy, 0.0f) - est->gyro_bias[1];
    gz = ctrl_finite_or(gz, 0.0f) - est->gyro_bias[2];

    /* Guard against a corrupted quaternion from a prior bad write. */
    norm_sq = est->q[0] * est->q[0] + est->q[1] * est->q[1] +
              est->q[2] * est->q[2] + est->q[3] * est->q[3];
    if (!isfinite(norm_sq) || norm_sq < 1.0e-12f) {
        est->q[0] = 1.0f;
        est->q[1] = 0.0f;
        est->q[2] = 0.0f;
        est->q[3] = 0.0f;
    } else {
        inv_norm = 1.0f / sqrtf(norm_sq);
        est->q[0] *= inv_norm;
        est->q[1] *= inv_norm;
        est->q[2] *= inv_norm;
        est->q[3] *= inv_norm;
    }

    accel_norm = sqrtf(ax * ax + ay * ay + az * az);
    est->accel_norm = accel_norm;
    if (isfinite(accel_norm) && accel_norm > 1.0e-6f) {
        float inv_a = 1.0f / accel_norm;
        float axn = ax * inv_a;
        float ayn = ay * inv_a;
        float azn = az * inv_a;
        float vx;
        float vy;
        float vz;

        w = est->q[0];
        x = est->q[1];
        y = est->q[2];
        z = est->q[3];

        /* v = R(q)^T * [0,0,1]^T : expected world-up/specific-force in body. */
        vx = 2.0f * (x * z - w * y);
        vy = 2.0f * (w * x + y * z);
        vz = w * w - x * x - y * y + z * z;

        /* error = measured_accel x estimated_up. Positive feedback rotates
         * the estimated body frame toward measured gravity. */
        error[0] = ayn * vz - azn * vy;
        error[1] = azn * vx - axn * vz;
        error[2] = axn * vy - ayn * vx;
        accel_ok = 1U;

        est->integral[0] = ctrl_sym_clampf(est->integral[0] + est->ki * error[0] * dt, est->integral_limit);
        est->integral[1] = ctrl_sym_clampf(est->integral[1] + est->ki * error[1] * dt, est->integral_limit);
        est->integral[2] = ctrl_sym_clampf(est->integral[2] + est->ki * error[2] * dt, est->integral_limit);
    }

    gx += est->integral[0] + est->kp * error[0];
    gy += est->integral[1] + est->kp * error[1];
    gz += est->integral[2] + est->kp * error[2];
    gx = ctrl_finite_or(gx, 0.0f);
    gy = ctrl_finite_or(gy, 0.0f);
    gz = ctrl_finite_or(gz, 0.0f);
    est->gyro_corrected[0] = gx;
    est->gyro_corrected[1] = gy;
    est->gyro_corrected[2] = gz;
    est->yaw_rate = gz;

    /* q_dot = 0.5 * q (x) [0, gx, gy, gz] (body rates, q body->world). */
    w = est->q[0];
    x = est->q[1];
    y = est->q[2];
    z = est->q[3];
    half_dt = 0.5f * dt;
    q0 = w + half_dt * (-x * gx - y * gy - z * gz);
    q1 = x + half_dt * ( w * gx + y * gz - z * gy);
    q2 = y + half_dt * ( w * gy - x * gz + z * gx);
    q3 = z + half_dt * ( w * gz + x * gy - y * gx);

    norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (isfinite(norm_sq) && norm_sq > 1.0e-12f) {
        inv_norm = 1.0f / sqrtf(norm_sq);
        est->q[0] = q0 * inv_norm;
        est->q[1] = q1 * inv_norm;
        est->q[2] = q2 * inv_norm;
        est->q[3] = q3 * inv_norm;
    } else {
        est->q[0] = 1.0f;
        est->q[1] = 0.0f;
        est->q[2] = 0.0f;
        est->q[3] = 0.0f;
    }

    est->accel_used = (float)accel_ok;
    est->sample_count++;
    mahony_update_euler(est);
    return accel_ok;
}

void mahony_get_euler(const mahony_t *est, float *roll, float *pitch, float *yaw)
{
    float w;
    float x;
    float y;
    float z;
    float local_pitch;
    if (est == NULL) {
        if (roll != NULL) {
            *roll = 0.0f;
        }
        if (pitch != NULL) {
            *pitch = 0.0f;
        }
        if (yaw != NULL) {
            *yaw = 0.0f;
        }
        return;
    }
    w = est->q[0];
    x = est->q[1];
    y = est->q[2];
    z = est->q[3];
    local_pitch = asinf(ctrl_clampf(2.0f * (w * y - z * x), -1.0f, 1.0f));
    if (roll != NULL) {
        *roll = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    }
    if (pitch != NULL) {
        *pitch = local_pitch;
    }
    if (yaw != NULL) {
        *yaw = wrap_pi(atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)));
    }
}
