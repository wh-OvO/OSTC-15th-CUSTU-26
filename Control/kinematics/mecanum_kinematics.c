/**
 * @file mecanum_kinematics.c
 * @brief Mecanum IK/FK and fused local odometry implementation.
 */
#include "mecanum_kinematics.h"
#include <string.h>

static void zero_solution(mecanum_solution_t *out)
{
    memset(out, 0, sizeof(*out));
}

void mecanum_model_init(mecanum_model_t *model, mecanum_layout_t layout)
{
    float r = CTRL_MECANUM_R;
    float lx = CTRL_MECANUM_LX;
    float ly = CTRL_MECANUM_LY;
    float quarter_r = 0.25f * r;
    if (model == NULL) {
        return;
    }
    memset(model, 0, sizeof(*model));
    model->radius = r;
    model->lx = lx;
    model->ly = ly;
    if (layout != MECANUM_LAYOUT_CONTACT_X) {
        layout = MECANUM_LAYOUT_TOP_X;
    }
    model->layout = layout;

    if (layout == MECANUM_LAYOUT_TOP_X) {
        float k = lx + ly;
        float rk = r / (4.0f * k);
        model->yaw_arm = k;

        /* omega rows, FL FR RL RR: [vx, vy, wz] coefficients. */
        model->inv[0][0] = 1.0f / r;  model->inv[0][1] = -1.0f / r;  model->inv[0][2] = -k / r;
        model->inv[1][0] = 1.0f / r;  model->inv[1][1] =  1.0f / r;  model->inv[1][2] =  k / r;
        model->inv[2][0] = 1.0f / r;  model->inv[2][1] =  1.0f / r;  model->inv[2][2] = -k / r;
        model->inv[3][0] = 1.0f / r;  model->inv[3][1] = -1.0f / r;  model->inv[3][2] =  k / r;

        /* forward rows vx, vy, wz; columns FL FR RL RR. */
        model->fwd[0][0] = quarter_r; model->fwd[0][1] = quarter_r; model->fwd[0][2] = quarter_r; model->fwd[0][3] = quarter_r;
        model->fwd[1][0] = -quarter_r; model->fwd[1][1] = quarter_r; model->fwd[1][2] = quarter_r; model->fwd[1][3] = -quarter_r;
        model->fwd[2][0] = -rk; model->fwd[2][1] = rk; model->fwd[2][2] = -rk; model->fwd[2][3] = rk;
    } else {
        /*
         * Ground-view X == top-view O: all roller handedness signs are the
         * opposite of TOP_X. From the contact constraint
         *   R*omega_i = vx + sigma_i*vy + (sigma_i*x_i - y_i)*wz
         * with sigma=[+1,-1,-1,+1], the yaw arm becomes lx-ly.
         */
        float d = lx - ly;
        float rd = r / (4.0f * d);
        model->yaw_arm = d;

        model->inv[0][0] = 1.0f / r; model->inv[0][1] =  1.0f / r; model->inv[0][2] =  d / r;
        model->inv[1][0] = 1.0f / r; model->inv[1][1] = -1.0f / r; model->inv[1][2] = -d / r;
        model->inv[2][0] = 1.0f / r; model->inv[2][1] = -1.0f / r; model->inv[2][2] =  d / r;
        model->inv[3][0] = 1.0f / r; model->inv[3][1] =  1.0f / r; model->inv[3][2] = -d / r;

        model->fwd[0][0] = quarter_r; model->fwd[0][1] = quarter_r; model->fwd[0][2] = quarter_r; model->fwd[0][3] = quarter_r;
        model->fwd[1][0] = quarter_r; model->fwd[1][1] = -quarter_r; model->fwd[1][2] = -quarter_r; model->fwd[1][3] = quarter_r;
        model->fwd[2][0] = rd; model->fwd[2][1] = -rd; model->fwd[2][2] = rd; model->fwd[2][3] = -rd;
    }
}

void mecanum_model_default(mecanum_model_t *model)
{
#if CTRL_MECANUM_LAYOUT == CTRL_MECANUM_LAYOUT_CONTACT_X
    mecanum_model_init(model, MECANUM_LAYOUT_CONTACT_X);
#else
    mecanum_model_init(model, MECANUM_LAYOUT_TOP_X);
#endif
}

float mecanum_rpm_to_rad_s(float rpm)
{
    return rpm * CTRL_RPM_TO_RAD_S;
}

float mecanum_rad_s_to_rpm(float omega)
{
    return omega * CTRL_RAD_S_TO_RPM;
}

void mecanum_ik(const mecanum_model_t *model,
                float vx, float vy, float wz,
                float max_wheel_rad_s,
                mecanum_solution_t *out)
{
    float raw[4];
    float limit;
    float max_abs = 0.0f;
    float scale = 1.0f;
    int i;

    if (out == NULL) {
        return;
    }
    zero_solution(out);
    if (model == NULL) {
        return;
    }
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) {
        return;
    }

    for (i = 0; i < 4; ++i) {
        raw[i] = model->inv[i][0] * vx + model->inv[i][1] * vy + model->inv[i][2] * wz;
        if (fabsf(raw[i]) > max_abs) {
            max_abs = fabsf(raw[i]);
        }
    }

    limit = isfinite(max_wheel_rad_s) ? fabsf(max_wheel_rad_s) : 0.0f;
    if (max_abs > limit) {
        if (max_abs > 1.0e-12f) {
            scale = limit / max_abs;
        } else {
            scale = 0.0f;
        }
        out->saturated = 1;
    }
    if (!isfinite(scale)) {
        scale = 0.0f;
    }

    for (i = 0; i < 4; ++i) {
        out->omega[i] = raw[i] * scale;
        out->rpm[i] = mecanum_rad_s_to_rpm(out->omega[i]);
    }
    out->scale = scale;
    out->vx_eff = vx * scale;
    out->vy_eff = vy * scale;
    out->wz_eff = wz * scale;
    out->valid = 1;
}

void mecanum_fk(const mecanum_model_t *model,
                const float omega[4],
                chassis_vel_t *out)
{
    float w[4];
    int i;
    if (out == NULL) {
        return;
    }
    out->vx = 0.0f;
    out->vy = 0.0f;
    out->wz = 0.0f;
    if (model == NULL || omega == NULL) {
        return;
    }
    for (i = 0; i < 4; ++i) {
        w[i] = isfinite(omega[i]) ? omega[i] : 0.0f;
    }
    {
        float vx = 0.0f;
        float vy = 0.0f;
        float wz = 0.0f;
        for (i = 0; i < 4; ++i) {
            vx += model->fwd[0][i] * w[i];
            vy += model->fwd[1][i] * w[i];
            wz += model->fwd[2][i] * w[i];
        }
        out->vx = vx;
        out->vy = vy;
        out->wz = wz;
    }
}

void odom_init(odom_t *odom, const mecanum_model_t *model)
{
    if (odom == NULL) {
        return;
    }
    memset(odom, 0, sizeof(*odom));
    odom->model = model;
    odom->flags = (uint8_t)PROTO_ODOM_FLAG_VALID;
}

void odom_reset(odom_t *odom, float x, float y, float yaw)
{
    uint8_t has_imu;
    float last_imu;
    const mecanum_model_t *model;

    if (odom == NULL) {
        return;
    }
    has_imu = odom->has_imu_yaw;
    last_imu = odom->last_imu_yaw;
    model = odom->model;

    odom->x = ctrl_finite_or(x, 0.0f);
    odom->y = ctrl_finite_or(y, 0.0f);
    odom->yaw = wrap_pi(yaw);
    odom->vx = 0.0f;
    odom->vy = 0.0f;
    odom->wz_wheel = 0.0f;
    odom->wz_used = 0.0f;
    odom->vx_world = 0.0f;
    odom->vy_world = 0.0f;
    odom->last_vision_dx = 0.0f;
    odom->last_vision_dy = 0.0f;
    odom->last_vision_dyaw = 0.0f;
    odom->flags = (uint8_t)PROTO_ODOM_FLAG_VALID;
    odom->model = model;
    if (has_imu) {
        odom->imu_yaw_offset = wrap_pi(odom->yaw - last_imu);
    } else {
        odom->imu_yaw_offset = odom->yaw;
    }
}

void odom_update(odom_t *odom, const mecanum_model_t *model, const odom_input_t *input)
{
    const mecanum_model_t *m;
    chassis_vel_t body;
    float w[4];
    float dt;
    float prev_yaw;
    float yaw_delta;
    float yaw_mid;
    float c;
    float s;
    float vx_world;
    float vy_world;
    float imu_yaw;
    uint8_t imu_used = 0;
    int i;

    if (odom == NULL || input == NULL) {
        return;
    }
    m = (model != NULL) ? model : odom->model;
    if (m == NULL) {
        return;
    }
    odom->model = m;

    dt = input->dt;
    if (!isfinite(dt) || dt <= 0.0f) {
        return;
    }
    for (i = 0; i < 4; ++i) {
        w[i] = ctrl_finite_or(input->wheel_omega[i], 0.0f);
    }
    mecanum_fk(m, w, &body);

    prev_yaw = odom->yaw;
    imu_yaw = ctrl_finite_or(input->imu_yaw, 0.0f);
    if (input->imu_yaw_valid != 0U && isfinite(input->imu_yaw)) {
        float target;
        odom->last_imu_yaw = imu_yaw;
        odom->has_imu_yaw = 1U;
        target = wrap_pi(imu_yaw + odom->imu_yaw_offset);
        yaw_delta = wrap_pi(target - prev_yaw);
        imu_used = 1U;
    } else if (input->imu_gz_valid != 0U && isfinite(input->imu_gz)) {
        yaw_delta = input->imu_gz * dt;
        imu_used = 1U;
    } else {
        yaw_delta = body.wz * dt;
    }
    if (!isfinite(yaw_delta)) {
        yaw_delta = 0.0f;
    }

    if (isfinite(input->imu_gz)) {
        odom->imu_gz = input->imu_gz;
    } else {
        odom->imu_gz = 0.0f;
    }
    if (isfinite(input->imu_yaw)) {
        odom->imu_yaw_raw = input->imu_yaw;
    }

    yaw_mid = wrap_pi(prev_yaw + 0.5f * yaw_delta);
    c = cosf(yaw_mid);
    s = sinf(yaw_mid);
    vx_world = c * body.vx - s * body.vy;
    vy_world = s * body.vx + c * body.vy;

    odom->x += vx_world * dt;
    odom->y += vy_world * dt;
    odom->yaw = wrap_pi(prev_yaw + yaw_delta);
    if (!isfinite(odom->x)) {
        odom->x = 0.0f;
    }
    if (!isfinite(odom->y)) {
        odom->y = 0.0f;
    }

    odom->vx = body.vx;
    odom->vy = body.vy;
    odom->wz_wheel = body.wz;
    odom->wz_used = yaw_delta / dt;
    odom->vx_world = vx_world;
    odom->vy_world = vy_world;
    odom->update_count++;
    if (imu_used != 0U) {
        odom->flags |= (uint8_t)PROTO_ODOM_FLAG_IMU_FUSED;
    } else {
        odom->flags &= (uint8_t)(~PROTO_ODOM_FLAG_IMU_FUSED);
    }
    odom->flags |= (uint8_t)PROTO_ODOM_FLAG_VALID;
}

void odom_apply_vision(odom_t *odom, float dx, float dy, float dyaw, uint8_t vis_mode)
{
    if (odom == NULL) {
        return;
    }
    dx = ctrl_finite_or(dx, 0.0f);
    dy = ctrl_finite_or(dy, 0.0f);
    dyaw = ctrl_finite_or(dyaw, 0.0f);
    odom->last_vision_dx = dx;
    odom->last_vision_dy = dy;
    odom->last_vision_dyaw = dyaw;

    if (vis_mode == (uint8_t)PROTO_VIS_MODE_REL_ALIGN) {
        odom->x += dx;
        odom->y += dy;
        odom->yaw = wrap_pi(odom->yaw + dyaw);
        odom->imu_yaw_offset = wrap_pi(odom->imu_yaw_offset + dyaw);
        odom->flags |= (uint8_t)(PROTO_ODOM_FLAG_VIS_CORRECT | PROTO_ODOM_FLAG_VALID);
    } else if (vis_mode == (uint8_t)PROTO_VIS_MODE_ABS_ODOM_RESET) {
        odom->x = dx;
        odom->y = dy;
        odom->yaw = wrap_pi(dyaw);
        if (odom->has_imu_yaw != 0U) {
            odom->imu_yaw_offset = wrap_pi(odom->yaw - odom->last_imu_yaw);
        } else {
            odom->imu_yaw_offset = odom->yaw;
        }
        odom->flags |= (uint8_t)(PROTO_ODOM_FLAG_VIS_CORRECT | PROTO_ODOM_FLAG_VALID);
    }
}
