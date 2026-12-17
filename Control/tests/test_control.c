/**
 * @file test_control.c
 * @brief Standalone C99 unit tests for the whole Control/ library.
 *
 * Build on a host, run, and inspect the PASS/FAIL summary. No external test
 * framework, heap allocation, HAL or RTOS is required.
 */
#include "../control_config.h"
#include "../control_math.h"
#include "../kinematics/mecanum_kinematics.h"
#include "../pid/pid_controller.h"
#include "../pid/cascade_chassis_ctrl.h"
#include "../estimator/attitude_mahony.h"
#include "protocol_types.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_checks = 0;
static int g_failures = 0;
static const char *g_test = "";

static void begin_test(const char *name)
{
    g_test = name;
    printf("\n[TEST] %s\n", name);
}

static void check_true(int condition, const char *expr, int line)
{
    g_checks++;
    if (!condition) {
        g_failures++;
        printf("  FAIL %s:%d [%s] %s\n", __FILE__, line, g_test, expr);
    }
}

static void check_near(const char *expr, double actual, double expected, double tol, int line)
{
    g_checks++;
    if (!(fabs(actual - expected) <= tol)) {
        g_failures++;
        printf("  FAIL %s:%d [%s] %s: actual=%.9f expected=%.9f tol=%.3g diff=%.3g\n",
               __FILE__, line, g_test, expr, actual, expected, tol, fabs(actual - expected));
    }
}

#define CHECK(expr) check_true((expr) ? 1 : 0, #expr, __LINE__)
#define CHECK_NEAR(actual, expected, tol) check_near(#actual, (double)(actual), (double)(expected), (double)(tol), __LINE__)

static float deg(float d)
{
    return d * CTRL_DEG_TO_RAD;
}

static float wrap_err(float a, float b)
{
    return wrap_pi(a - b);
}

/* ========================================================================== */
/* 1. Mecanum kinematics                                                       */
/* ========================================================================== */

static void check_model_roundtrip(const mecanum_model_t *model, const char *label)
{
    static const float commands[4][3] = {
        {0.60f, 0.00f, 0.00f},
        {0.00f, 0.45f, 0.00f},
        {0.00f, 0.00f, 2.00f},
        {0.55f, -0.35f, 1.80f}
    };
    int c;
    int i;
    (void)label;

    for (c = 0; c < 4; ++c) {
        mecanum_solution_t sol;
        mecanum_ik(model, commands[c][0], commands[c][1], commands[c][2], 1000.0f, &sol);
        CHECK(sol.valid != 0U);
        CHECK(sol.saturated == 0U);
        CHECK_NEAR(sol.scale, 1.0f, 1.0e-7f);
        for (i = 0; i < 4; ++i) {
            CHECK_NEAR(sol.omega[i], sol.rpm[i] * CTRL_TWO_PI / 60.0f, 1.0e-5f);
        }
        {
            chassis_vel_t back;
            mecanum_fk(model, sol.omega, &back);
            CHECK_NEAR(back.vx, commands[c][0], 1.0e-4f);
            CHECK_NEAR(back.vy, commands[c][1], 1.0e-4f);
            CHECK_NEAR(back.wz, commands[c][2], 1.0e-4f);
        }
    }
}

static void test_kinematics(void)
{
    mecanum_model_t top;
    mecanum_model_t contact;
    mecanum_model_t def;
    mecanum_solution_t sol;
    mecanum_solution_t raw;
    int i;

    begin_test("mecanum kinematics: geometry, both layouts, roundtrip, saturation");
    mecanum_model_init(&top, MECANUM_LAYOUT_TOP_X);
    mecanum_model_init(&contact, MECANUM_LAYOUT_CONTACT_X);
    mecanum_model_default(&def);

    CHECK_NEAR(top.radius, 0.040f, 1e-7f);
    CHECK_NEAR(top.lx, 0.1002f, 1e-7f);
    CHECK_NEAR(top.ly, 0.0575f, 1e-7f);
    CHECK_NEAR(top.yaw_arm, 0.1577f, 1e-6f);
    CHECK_NEAR(contact.yaw_arm, top.lx - top.ly, 1e-7f);
    CHECK_NEAR(CTRL_COUNTS_PER_REV, 1320.0f, 1e-6f);
    CHECK_NEAR(CTRL_GEAR_RATIO * (float)CTRL_ENCODER_PPR * (float)CTRL_ENCODER_QUADRATURE,
               CTRL_COUNTS_PER_REV, 1e-6f);
    CHECK(def.layout == (mecanum_layout_t)CTRL_MECANUM_LAYOUT);
#if CTRL_MECANUM_LAYOUT == CTRL_MECANUM_LAYOUT_TOP_X
    CHECK(def.layout == MECANUM_LAYOUT_TOP_X);
#else
    CHECK(def.layout == MECANUM_LAYOUT_CONTACT_X);
#endif

    /* Default = top-view X polarity. */
    mecanum_ik(&top, 0.0f, 0.0f, 1.0f, 1000.0f, &sol);
    CHECK(sol.omega[0] < 0.0f && sol.omega[1] > 0.0f && sol.omega[2] < 0.0f && sol.omega[3] > 0.0f);
    CHECK_NEAR(sol.omega[1], (top.lx + top.ly) / top.radius, 1e-4f);
    mecanum_ik(&top, 0.0f, 0.30f, 0.0f, 1000.0f, &sol);
    CHECK(sol.omega[0] < 0.0f && sol.omega[1] > 0.0f && sol.omega[2] > 0.0f && sol.omega[3] < 0.0f);
    CHECK_NEAR(sol.omega[1], 0.30f / top.radius, 1e-4f);

    /* Contact-X / top-O reverses all roller-handedness signs versus TOP_X. */
    mecanum_ik(&contact, 0.0f, 0.30f, 0.0f, 1000.0f, &sol);
    CHECK(sol.omega[0] > 0.0f && sol.omega[1] < 0.0f && sol.omega[2] < 0.0f && sol.omega[3] > 0.0f);
    CHECK_NEAR(sol.omega[0], 0.30f / contact.radius, 1e-4f);
    mecanum_ik(&contact, 0.40f, 0.0f, 0.0f, 1000.0f, &sol);
    for (i = 0; i < 4; ++i) {
        CHECK_NEAR(sol.omega[i], 0.40f / contact.radius, 1e-4f);
    }
    mecanum_ik(&contact, 0.0f, 0.0f, 1.0f, 1000.0f, &sol);
    CHECK_NEAR(sol.omega[0], contact.yaw_arm / contact.radius, 1e-5f);
    CHECK_NEAR(sol.omega[1], -contact.yaw_arm / contact.radius, 1e-5f);

    CHECK_NEAR(mecanum_rpm_to_rad_s(60.0f), CTRL_TWO_PI, 1e-6f);
    CHECK_NEAR(mecanum_rad_s_to_rpm(CTRL_TWO_PI), 60.0f, 1e-4f);

    check_model_roundtrip(&top, "TOP_X");
    check_model_roundtrip(&contact, "CONTACT_X");

    /* Equal-ratio saturation must preserve wheel-speed ratios and twist. */
    {
        const float vx = 1.50f;
        const float vy = 0.80f;
        const float wz = 4.00f;
        const float limit = 20.0f;
        float max_raw = 0.0f;
        int hit_limit = 0;

        mecanum_ik(&top, vx, vy, wz, 100000.0f, &raw);
        CHECK(raw.saturated == 0U);
        for (i = 0; i < 4; ++i) {
            if (fabsf(raw.omega[i]) > max_raw) {
                max_raw = fabsf(raw.omega[i]);
            }
        }
        CHECK(max_raw > limit);
        mecanum_ik(&top, vx, vy, wz, limit, &sol);
        CHECK(sol.valid != 0U);
        CHECK(sol.saturated != 0U);
        CHECK_NEAR(sol.scale, limit / max_raw, 1e-5f);
        CHECK(sol.scale > 0.0f && sol.scale < 1.0f);
        for (i = 0; i < 4; ++i) {
            float expect_omega = raw.omega[i] * (limit / max_raw);
            CHECK_NEAR(sol.omega[i], expect_omega, 1e-4f);
            CHECK(fabsf(sol.omega[i]) <= limit + 1e-4f);
            CHECK_NEAR(sol.omega[i] * raw.omega[0], raw.omega[i] * sol.omega[0], 1e-2f);
            if (fabsf(fabsf(sol.omega[i]) - limit) < 1e-3f) {
                hit_limit = 1;
            }
        }
        CHECK(hit_limit == 1);
        CHECK_NEAR(sol.vx_eff, vx * sol.scale, 1e-5f);
        CHECK_NEAR(sol.vy_eff, vy * sol.scale, 1e-5f);
        CHECK_NEAR(sol.wz_eff, wz * sol.scale, 1e-5f);
        {
            chassis_vel_t back;
            mecanum_fk(&top, sol.omega, &back);
            CHECK_NEAR(back.vx, sol.vx_eff, 1e-4f);
            CHECK_NEAR(back.vy, sol.vy_eff, 1e-4f);
            CHECK_NEAR(back.wz, sol.wz_eff, 1e-4f);
        }
    }

    /* Contact-X still scales equally when over-speed. */
    mecanum_ik(&contact, 1.5f, -0.6f, 3.0f, 15.0f, &sol);
    CHECK(sol.saturated != 0U);
    for (i = 0; i < 4; ++i) {
        CHECK(fabsf(sol.omega[i]) <= 15.0f + 1e-4f);
    }
    CHECK(sol.vx_eff == 1.5f * sol.scale || fabsf(sol.vx_eff - 1.5f * sol.scale) < 1e-5f);

    /* Modest command under a realistic ceiling must remain unsaturated. */
    mecanum_ik(&top, 0.5f, 0.2f, 1.0f, CTRL_NOMINAL_MAX_WHEEL_RAD_S, &sol);
    CHECK(sol.saturated == 0U);
    CHECK_NEAR(sol.scale, 1.0f, 1e-7f);

    /* Invalid/non-finite commands produce a safe zero solution. */
    mecanum_ik(&top, NAN, 0.0f, 0.0f, 100.0f, &sol);
    CHECK(sol.valid == 0U && sol.omega[0] == 0.0f);
    mecanum_ik(NULL, 0.1f, 0.0f, 0.0f, 100.0f, &sol);
    CHECK(sol.valid == 0U);
}

/* ========================================================================== */
/* 2. Odometry                                                                 */
/* ========================================================================== */

static void odom_feed_body(odom_t *odom, const mecanum_model_t *model,
                           float vx, float vy, float wz, float seconds)
{
    mecanum_solution_t sol;
    odom_input_t in;
    int n;
    int steps;

    memset(&in, 0, sizeof(in));
    mecanum_ik(model, vx, vy, wz, 100000.0f, &sol);
    for (n = 0; n < 4; ++n) {
        in.wheel_omega[n] = sol.omega[n];
    }
    in.dt = CTRL_DT_INNER;
    steps = (int)(seconds / CTRL_DT_INNER + 0.5f);
    for (n = 0; n < steps; ++n) {
        odom_update(odom, model, &in);
    }
}

static void test_odometry(void)
{
    mecanum_model_t top;
    odom_t odom;
    odom_input_t in;
    int i;
    int continuity_ok = 1;
    float prev_wrapped;

    begin_test("odometry: rectangle, wrap continuity, RK2 IMU fusion, vision reset");
    mecanum_model_init(&top, MECANUM_LAYOUT_TOP_X);
    odom_init(&odom, &top);
    CHECK(odom.flags == (uint8_t)PROTO_ODOM_FLAG_VALID);

    /* Closed rectangle: forward, left, backward, right, 0.5 m each. */
    odom_feed_body(&odom, &top, 0.5f, 0.0f, 0.0f, 1.0f);
    CHECK_NEAR(odom.x, 0.5f, 1e-4f);
    CHECK_NEAR(odom.y, 0.0f, 1e-4f);
    CHECK_NEAR(odom.yaw, 0.0f, 1e-5f);
    odom_feed_body(&odom, &top, 0.0f, 0.5f, 0.0f, 1.0f);
    CHECK_NEAR(odom.x, 0.5f, 1e-4f);
    CHECK_NEAR(odom.y, 0.5f, 1e-4f);
    odom_feed_body(&odom, &top, -0.5f, 0.0f, 0.0f, 1.0f);
    CHECK_NEAR(odom.x, 0.0f, 2e-4f);
    CHECK_NEAR(odom.y, 0.5f, 2e-4f);
    odom_feed_body(&odom, &top, 0.0f, -0.5f, 0.0f, 1.0f);
    CHECK_NEAR(odom.x, 0.0f, 3e-4f);
    CHECK_NEAR(odom.y, 0.0f, 3e-4f);
    CHECK_NEAR(odom.yaw, 0.0f, 1e-4f);
    CHECK(odom.update_count == 800U);

    /* Crossing +pi with pure rotation: normalized, continuous, no jump. */
    odom_reset(&odom, 0.0f, 0.0f, deg(179.0f));
    {
        mecanum_solution_t sol;
        float prev_yaw = odom.yaw;
        mecanum_ik(&top, 0.0f, 0.0f, 0.5f, 100000.0f, &sol);
        memset(&in, 0, sizeof(in));
        for (i = 0; i < 4; ++i) {
            in.wheel_omega[i] = sol.omega[i];
        }
        in.dt = CTRL_DT_INNER;
        for (i = 0; i < 20; ++i) {
            float step_delta;
            odom_update(&odom, &top, &in);
            step_delta = wrap_pi(odom.yaw - prev_yaw);
            if (fabsf(step_delta - 0.5f * CTRL_DT_INNER) > 1e-4f) {
                continuity_ok = 0;
            }
            CHECK(odom.yaw >= -CTRL_PI - 1e-6f && odom.yaw < CTRL_PI + 1e-6f);
            prev_yaw = odom.yaw;
        }
        CHECK(continuity_ok == 1);
        CHECK(odom.yaw < 0.0f); /* 181.43 deg wrapped to -178.57 deg */
        CHECK_NEAR(odom.yaw, wrap_pi(deg(179.0f) + 0.5f * 20.0f * CTRL_DT_INNER), 2e-4f);
        CHECK_NEAR(odom.x, 0.0f, 1e-5f);
        CHECK_NEAR(odom.y, 0.0f, 1e-5f);
        CHECK((odom.flags & (uint8_t)PROTO_ODOM_FLAG_IMU_FUSED) == 0U);
    }

    /* Gyro-only heading plus wheel vx: RK2 midpoint matches analytic arc. */
    {
        mecanum_solution_t sol;
        const float T = 0.5f;
        const float omega = 1.0f;
        const float vx = 0.3f;
        int steps = (int)(T / CTRL_DT_INNER + 0.5f);
        float ex = (vx / omega) * sinf(omega * T);
        float ey = (vx / omega) * (1.0f - cosf(omega * T));
        odom_reset(&odom, 0.0f, 0.0f, 0.0f);
        mecanum_ik(&top, vx, 0.0f, 0.0f, 100000.0f, &sol);
        memset(&in, 0, sizeof(in));
        for (i = 0; i < 4; ++i) {
            in.wheel_omega[i] = sol.omega[i];
        }
        in.imu_gz = omega;
        in.imu_gz_valid = 1U;
        in.imu_yaw_valid = 0U;
        in.dt = CTRL_DT_INNER;
        for (i = 0; i < steps; ++i) {
            odom_update(&odom, &top, &in);
        }
        CHECK((odom.flags & (uint8_t)PROTO_ODOM_FLAG_IMU_FUSED) != 0U);
        CHECK_NEAR(odom.yaw, T, 1e-4f);
        CHECK_NEAR(odom.wz_used, omega, 1e-4f);
        CHECK_NEAR(odom.wz_wheel, 0.0f, 1e-4f);
        CHECK_NEAR(odom.x, ex, 1e-4f);
        CHECK_NEAR(odom.y, ey, 1e-4f);
    }

    /* Absolute IMU yaw with relative vision trim, then absolute pose reset. */
    odom_reset(&odom, 0.0f, 0.0f, 0.0f);
    memset(&in, 0, sizeof(in));
    in.dt = CTRL_DT_INNER;
    in.imu_yaw = 0.2f;
    in.imu_yaw_valid = 1U;
    odom_update(&odom, &top, &in);
    CHECK_NEAR(odom.yaw, 0.2f, 1e-6f);
    CHECK((odom.flags & (uint8_t)PROTO_ODOM_FLAG_IMU_FUSED) != 0U);

    odom_apply_vision(&odom, 1.0f, 2.0f, 0.3f, (uint8_t)PROTO_VIS_MODE_OFF);
    CHECK_NEAR(odom.x, 0.0f, 1e-7f);
    CHECK_NEAR(odom.y, 0.0f, 1e-7f);
    CHECK_NEAR(odom.yaw, 0.2f, 1e-6f);
    CHECK_NEAR(odom.last_vision_dx, 1.0f, 1e-7f);
    CHECK_NEAR(odom.last_vision_dy, 2.0f, 1e-7f);
    CHECK_NEAR(odom.last_vision_dyaw, 0.3f, 1e-7f);
    CHECK((odom.flags & (uint8_t)PROTO_ODOM_FLAG_VIS_CORRECT) == 0U);

    odom_apply_vision(&odom, 0.03f, -0.02f, 0.05f, (uint8_t)PROTO_VIS_MODE_REL_ALIGN);
    CHECK_NEAR(odom.x, 0.03f, 1e-6f);
    CHECK_NEAR(odom.y, -0.02f, 1e-6f);
    CHECK_NEAR(odom.yaw, 0.25f, 1e-6f);
    CHECK((odom.flags & (uint8_t)PROTO_ODOM_FLAG_VIS_CORRECT) != 0U);
    odom_update(&odom, &top, &in); /* same IMU yaw: trim must persist */
    CHECK_NEAR(odom.x, 0.03f, 1e-6f);
    CHECK_NEAR(odom.y, -0.02f, 1e-6f);
    CHECK_NEAR(odom.yaw, 0.25f, 1e-5f);
    in.imu_yaw = 0.21f;
    odom_update(&odom, &top, &in);
    CHECK_NEAR(odom.yaw, 0.26f, 1e-5f);

    odom_apply_vision(&odom, 1.2f, -0.4f, 3.1f, (uint8_t)PROTO_VIS_MODE_ABS_ODOM_RESET);
    CHECK_NEAR(odom.x, 1.2f, 1e-6f);
    CHECK_NEAR(odom.y, -0.4f, 1e-6f);
    CHECK_NEAR(odom.yaw, 3.1f, 1e-6f);
    odom_update(&odom, &top, &in); /* imu_yaw still 0.21: reset must persist */
    CHECK_NEAR(odom.x, 1.2f, 1e-6f);
    CHECK_NEAR(odom.y, -0.4f, 1e-6f);
    CHECK_NEAR(odom.yaw, 3.1f, 1e-5f);
    in.imu_yaw = 0.23f;
    odom_update(&odom, &top, &in);
    CHECK_NEAR(odom.yaw, 3.12f, 1e-5f);

    /* Explicit odom_reset re-aligns offset when IMU is already tracked. */
    odom_reset(&odom, 0.5f, 0.6f, 0.3f);
    CHECK_NEAR(odom.yaw, 0.3f, 1e-6f);
    odom_update(&odom, &top, &in); /* last imu_yaw=0.23, must stay 0.3 */
    CHECK_NEAR(odom.yaw, 0.3f, 1e-5f);
    CHECK_NEAR(odom.x, 0.5f, 1e-6f);
    CHECK_NEAR(odom.y, 0.6f, 1e-6f);

    /* Relative yaw correction across the -pi/+pi boundary takes short path. */
    odom_reset(&odom, 0.0f, 0.0f, deg(179.0f));
    odom_apply_vision(&odom, 0.0f, 0.0f, deg(3.0f), (uint8_t)PROTO_VIS_MODE_REL_ALIGN);
    CHECK_NEAR(odom.yaw, wrap_pi(deg(182.0f)), 1e-5f);
    CHECK(odom.yaw < 0.0f);

    /* Gyro-only boundary continuity. */
    odom_reset(&odom, 0.0f, 0.0f, CTRL_PI - 0.002f);
    memset(&in, 0, sizeof(in));
    in.dt = CTRL_DT_INNER;
    in.imu_gz = 0.5f;
    in.imu_gz_valid = 1U;
    prev_wrapped = odom.yaw;
    continuity_ok = 1;
    for (i = 0; i < 8; ++i) {
        float d;
        odom_update(&odom, &top, &in);
        d = wrap_pi(odom.yaw - prev_wrapped);
        if (fabsf(d - 0.5f * CTRL_DT_INNER) > 1e-4f) {
            continuity_ok = 0;
        }
        prev_wrapped = odom.yaw;
    }
    CHECK(continuity_ok == 1);
    CHECK_NEAR(odom.yaw, wrap_pi(CTRL_PI - 0.002f + 0.5f * 8.0f * CTRL_DT_INNER), 2e-4f);
    CHECK(odom.yaw < 0.0f);
    CHECK((odom.flags & (uint8_t)PROTO_ODOM_FLAG_IMU_FUSED) != 0U);

    /* Invalid dt leaves state untouched. */
    {
        float saved_x = odom.x;
        float saved_y = odom.y;
        float saved_yaw = odom.yaw;
        in.dt = 0.0f;
        odom_update(&odom, &top, &in);
        CHECK_NEAR(odom.x, saved_x, 1e-7f);
        CHECK_NEAR(odom.y, saved_y, 1e-7f);
        CHECK_NEAR(odom.yaw, saved_yaw, 1e-7f);
    }
}

/* ========================================================================== */
/* 3. Incremental PI, PID, slew limiter, stall detector                        */
/* ========================================================================== */

static void test_incremental_pi(void)
{
    incremental_pi_t pi;
    float rpm;
    float u;
    float max_pwm_seen = 0.0f;
    float peak_after_step = 0.0f;
    int i;

    begin_test("incremental speed PI: dead-zone FF, step convergence, anti-windup, bumpless reset");
    incremental_pi_init(&pi, 0.0f, 0.0f, CTRL_DT_INNER, 6.0f, 1.0f, 100.0f);
    CHECK_NEAR(incremental_pi_step(&pi, 10.0f, 0.0f), 6.0f, 1e-6f);
    CHECK_NEAR(incremental_pi_step(&pi, 0.0f, 0.0f), 0.0f, 1e-6f);
    CHECK_NEAR(incremental_pi_step(&pi, -10.0f, 0.0f), -6.0f, 1e-6f);
    CHECK_NEAR(incremental_pi_step(&pi, 0.5f, 0.0f), 0.0f, 1e-6f); /* inside FF dead band */

    /* First-order virtual motor: steady rpm = 2.5 * pwm%, tau=60 ms. */
    incremental_pi_init(&pi, 0.55f, 18.0f, CTRL_DT_INNER, 2.0f, 0.5f, 100.0f);
    rpm = 0.0f;
    for (i = 0; i < 600; ++i) {
        float drpm;
        u = incremental_pi_step(&pi, 120.0f, rpm);
        if (fabsf(u) > max_pwm_seen) {
            max_pwm_seen = fabsf(u);
        }
        drpm = (2.5f * u - rpm) / 0.06f;
        rpm += drpm * CTRL_DT_INNER;
    }
    CHECK_NEAR(rpm, 120.0f, 0.5f);
    CHECK(max_pwm_seen <= 100.0f + 1e-4f);
    CHECK(fabsf(pi.output) <= 100.0f + 1e-4f);
    CHECK_NEAR(pi.output, 120.0f / 2.5f, 2.0f);

    /* Anti-windup: plant cannot exceed 50 rpm at the 20% ceiling. */
    incremental_pi_init(&pi, 0.55f, 18.0f, CTRL_DT_INNER, 2.0f, 0.5f, 20.0f);
    rpm = 0.0f;
    max_pwm_seen = 0.0f;
    for (i = 0; i < 600; ++i) { /* 3 s trying to reach an impossible 120 rpm */
        float drpm;
        u = incremental_pi_step(&pi, 120.0f, rpm);
        if (fabsf(u) > max_pwm_seen) {
            max_pwm_seen = fabsf(u);
        }
        drpm = (2.5f * u - rpm) / 0.06f;
        rpm += drpm * CTRL_DT_INNER;
    }
    CHECK(max_pwm_seen <= 20.0f + 1e-4f);
    CHECK(fabsf(rpm - 50.0f) < 1.0f);
    CHECK(fabsf(pi.output - 20.0f) < 0.05f);
    CHECK(pi.saturated != 0U);

    /* Feasible target after deep saturation: must unwind promptly. */
    for (i = 0; i < 1000; ++i) { /* 5 s */
        float drpm;
        u = incremental_pi_step_limited(&pi, 30.0f, rpm, 20.0f);
        if (fabsf(u) > max_pwm_seen) {
            max_pwm_seen = fabsf(u);
        }
        if (fabsf(u) > peak_after_step) {
            peak_after_step = fabsf(u);
        }
        drpm = (2.5f * u - rpm) / 0.06f;
        rpm += drpm * CTRL_DT_INNER;
    }
    CHECK(max_pwm_seen <= 20.0f + 1e-4f);
    CHECK(peak_after_step <= 20.0f + 1e-4f);
    CHECK_NEAR(rpm, 30.0f, 0.5f);
    CHECK_NEAR(pi.output, 12.0f, 2.0f);

    /* Bumpless reset must suppress proportional kick for the same error. */
    incremental_pi_init(&pi, 1.0f, 10.0f, 0.05f, 0.0f, 0.0f, 100.0f);
    CHECK_NEAR(incremental_pi_step(&pi, 10.0f, 9.0f), 1.5f, 1e-4f);
    incremental_pi_bumpless_reset(&pi, 5.0f, 3.0f);
    CHECK_NEAR(pi.output, 0.0f, 1e-7f);
    CHECK_NEAR(incremental_pi_step(&pi, 5.0f, 3.0f), 1.0f, 1e-4f);
    incremental_pi_clear(&pi);
    CHECK_NEAR(pi.output, 0.0f, 1e-7f);
    CHECK_NEAR(incremental_pi_step(&pi, 5.0f, 3.0f), 3.0f, 1e-4f);
}

static void test_pid_and_slew(void)
{
    pid_config_t cfg;
    pid_controller_t pid;
    slew_limiter_t lim;
    float wz;
    int i;
    float yaw;

    begin_test("positional PID: +179/-179 boundary, shortest-path lock; slew limiter");
    memset(&cfg, 0, sizeof(cfg));
    cfg.kp = 3.0f;
    cfg.ki = 0.0f;
    cfg.kd = 0.0f;
    cfg.dt = CTRL_DT_OUTER;
    cfg.out_min = -5.0f;
    cfg.out_max = 5.0f;
    cfg.integral_min = -1.0f;
    cfg.integral_max = 1.0f;
    cfg.derivative_alpha = 1.0f;
    cfg.integral_separation = 0.0f;
    cfg.derivative_on_measurement = 1U;
    pid_init(&pid, &cfg);

    /* Target +179, measured -179: true short error is -2 deg, not +358 deg. */
    {
        float out = pid_step_angle(&pid, deg(179.0f), deg(-179.0f));
        CHECK_NEAR(out, -3.0f * deg(2.0f), 1e-5f);
        CHECK(out < 0.0f && out > -0.2f);
    }
    pid_reset(&pid);
    {
        float out = pid_step_angle(&pid, deg(-179.0f), deg(179.0f));
        CHECK_NEAR(out, 3.0f * deg(2.0f), 1e-5f);
        CHECK(out > 0.0f && out < 0.2f);
    }

    /* Angular derivative across the branch cut must also stay small. */
    pid_reset(&pid);
    {
        float o1 = pid_step_angle(&pid, deg(179.0f), deg(179.0f));
        float o2 = pid_step_angle(&pid, deg(179.0f), deg(-179.95f));
        CHECK_NEAR(o1, 0.0f, 1e-6f);
        CHECK(fabsf(o2) < 0.2f);
        CHECK(o2 < 0.0f); /* measured moved ~+0.95 deg beyond the cut */
    }

    /* Closed-loop shortest-path simulation from -171.9 deg to +177.6 deg:
     * must travel negative through -180 by only ~10.5 deg. */
    cfg.kp = 4.0f;
    cfg.ki = 0.30f;
    cfg.kd = 0.05f;
    cfg.dt = 0.01f;
    cfg.out_min = -8.0f;
    cfg.out_max = 8.0f;
    cfg.integral_min = -1.0f;
    cfg.integral_max = 1.0f;
    cfg.derivative_alpha = 0.3f;
    cfg.derivative_on_measurement = 1U;
    pid_init(&pid, &cfg);
    yaw = -3.0f;
    for (i = 0; i < 400; ++i) {
        wz = pid_step_angle(&pid, 3.10f, yaw);
        yaw += wz * 0.01f;
    }
    CHECK(fabsf(wrap_err(yaw, 3.10f)) < 0.01f);
    CHECK(yaw < -3.15f);                  /* went through the short negative route */
    CHECK(fabsf(yaw - (-3.0f)) < 0.5f);    /* not the 6.1 rad long route */

    /* Slew limiter independent axis bounds and convergence. */
    slew_limiter_init(&lim, 0.5f, 0.8f, 2.0f);
    wz = 0.0f;
    {
        float prev_x = 0.0f;
        float prev_y = 0.0f;
        float prev_w = 0.0f;
        int bounds_ok = 1;
        for (i = 0; i < 500; ++i) {
            float out_x;
            float out_y;
            float out_w;
            slew_limiter_step(&lim, 2.0f, -1.0f, 5.0f, 0.01f, &out_x, &out_y, &out_w);
            if (fabsf(out_x - prev_x) > 0.5f * 0.01f + 1e-4f ||
                fabsf(out_y - prev_y) > 0.8f * 0.01f + 1e-4f ||
                fabsf(out_w - prev_w) > 2.0f * 0.01f + 1e-4f) {
                bounds_ok = 0;
            }
            if (i == 0) {
                CHECK_NEAR(out_x, 0.005f, 1e-5f);
                CHECK_NEAR(out_y, -0.008f, 1e-5f);
                CHECK_NEAR(out_w, 0.02f, 1e-4f);
            }
            prev_x = out_x;
            prev_y = out_y;
            prev_w = out_w;
        }
        CHECK(bounds_ok == 1);
        CHECK_NEAR(lim.vx, 2.0f, 1e-5f);
        CHECK_NEAR(lim.vy, -1.0f, 1e-5f);
        CHECK_NEAR(lim.wz, 5.0f, 1e-4f);
        slew_limiter_reset(&lim);
        CHECK(lim.vx == 0.0f && lim.vy == 0.0f && lim.wz == 0.0f);
    }
}

static void test_stall_detector(void)
{
    stall_detector_t det;
    int i;
    uint8_t trig = 0U;

    begin_test("stall detector: persistence threshold, latch, recovery");
    stall_detector_init(&det, 60.0f, 15.0f, 100.0f);
    for (i = 0; i < 19; ++i) { /* 95 ms: still below 100 ms */
        trig = stall_detector_update(&det, 80.0f, 0.0f, 0.005f);
        CHECK(trig == 0U);
    }
    CHECK_NEAR(det.timer_ms, 95.0f, 1e-2f);
    trig = stall_detector_update(&det, 80.0f, 0.0f, 0.005f);
    CHECK(trig == 1U);
    CHECK(det.triggered != 0U);

    /* Derating PWM below threshold alone is not recovery: keep latched. */
    for (i = 0; i < 5; ++i) {
        trig = stall_detector_update(&det, 20.0f, 0.0f, 0.005f);
        CHECK(trig == 1U);
    }
    /* Real speed recovery clears. */
    trig = stall_detector_update(&det, 20.0f, 40.0f, 0.005f);
    CHECK(trig == 0U);
    CHECK(det.triggered == 0U);
    CHECK_NEAR(det.timer_ms, 0.0f, 1e-6f);

    /* Negative PWM uses magnitude; sufficient RPM or insufficient PWM resets timer. */
    stall_detector_reset(&det);
    CHECK(stall_detector_update(&det, -80.0f, 0.0f, 0.050f) == 0U);
    CHECK_NEAR(det.timer_ms, 50.0f, 1e-3f);
    CHECK(stall_detector_update(&det, -80.0f, 16.0f, 0.050f) == 0U);
    CHECK_NEAR(det.timer_ms, 0.0f, 1e-5f);
    CHECK(stall_detector_update(&det, 60.0f, 0.0f, 0.200f) == 0U); /* strict > threshold */
    CHECK_NEAR(det.timer_ms, 0.0f, 1e-5f);
    CHECK(stall_detector_update(&det, 61.0f, 0.0f, 0.120f) == 1U); /* one long step */

    /* Adaptive stall detector: reachable under PUSH 45% (eff_thr=36%) and max_pwm=65% (eff_thr=52%),
     * and suppressed when target_rpm <= 2 rpm or speed tracks >= 50% of target. */
    stall_detector_init(&det, 65.0f, 15.0f, 120.0f);
    CHECK(stall_detector_update_adaptive(&det, 45.0f, 0.0f, 0.0f, 45.0f, 0.80f, 2.0f, 0.200f) == 0U);
    CHECK(stall_detector_update_adaptive(&det, 45.0f, 12.0f, 20.0f, 45.0f, 0.80f, 2.0f, 0.200f) == 0U);
    CHECK(stall_detector_update_adaptive(&det, 35.9f, 0.0f, 100.0f, 45.0f, 0.80f, 2.0f, 0.200f) == 0U);
    CHECK(stall_detector_update_adaptive(&det, 36.0f, 0.0f, 100.0f, 45.0f, 0.80f, 2.0f, 0.120f) == 1U);
    stall_detector_reset(&det);
    CHECK(stall_detector_update_adaptive(&det, 52.0f, 0.0f, 100.0f, 65.0f, 0.80f, 2.0f, 0.120f) == 1U);
}

/* ========================================================================== */
/* 4. Complete cascaded chassis controller                                     */
/* ========================================================================== */

static void init_chassis_for_test(chassis_ctrl_t *ctrl, chassis_ctrl_config_t *cfg)
{
    chassis_ctrl_default_config(cfg);
    cfg->slew_ax_max = 1000.0f;
    cfg->slew_ay_max = 1000.0f;
    cfg->slew_alpha_z_max = 1000.0f;
    cfg->stall_hold_ms = 15.0f;
    cfg->stall_pwm_threshold_pct = 65.0f;
    cfg->stall_min_rpm = 15.0f;
    chassis_ctrl_init(ctrl, cfg);
}

static void test_chassis(int current_hook_enabled)
{
    chassis_ctrl_config_t cfg;
    chassis_ctrl_t ctrl;
    chassis_ctrl_input_t in;
    int i;

    if (current_hook_enabled == 0) {
        begin_test("cascade chassis: dynamic ceilings, selective stall mask, latched brake trip, reset, estop");
    } else {
        begin_test("cascade chassis: optional current-loop hook engaged");
    }

    if (current_hook_enabled != 0) {
        init_chassis_for_test(&ctrl, &cfg);
        ctrl.current_loop_enabled = 1U;
        ctrl.current_full_scale_a = 4.0f;
        memset(&in, 0, sizeof(in));
        in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
        in.vx_cmd = 0.3f;
        in.max_pwm_pct = 100.0f;
        chassis_ctrl_step(&ctrl, &in);
        for (i = 0; i < 4; ++i) {
            CHECK(isfinite(ctrl.pwm_out[i]));
            CHECK(fabsf(ctrl.pwm_out[i]) <= 100.0f + 1e-4f);
            CHECK(ctrl.current_loop[i].output == ctrl.pwm_out[i]);
        }
        CHECK(fabsf(ctrl.current_loop[0].output) > 0.0f);
        CHECK_NEAR(ctrl.rpm_target[0], 0.3f / CTRL_MECANUM_R * CTRL_RAD_S_TO_RPM, 1.0f);
        return;
    }

    /* Fresh enabled controller, no wheel feedback -> all four wheels stall. */
    init_chassis_for_test(&ctrl, &cfg);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    in.vx_cmd = 1.0f;
    in.max_pwm_pct = 100.0f;
    CHECK(ctrl.current_loop_enabled == 0U);
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.pwm_out[0] > 65.0f);
    CHECK_NEAR(ctrl.vx_eff, 1.0f, 1e-4f);
    CHECK_NEAR(ctrl.rpm_target[0], 1.0f / CTRL_MECANUM_R * CTRL_RAD_S_TO_RPM, 1.0f);
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.stall_mask == 0U);
    chassis_ctrl_step(&ctrl, &in); /* third 5 ms tick reaches the 15 ms hold */
    CHECK(ctrl.stall_mask == (uint8_t)PROTO_STALL_ALL);
    CHECK(ctrl.stall_latched != 0U);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
        CHECK(ctrl.pwm_raw[i] == 0.0f);
        CHECK(ctrl.rpm_target[i] == 0.0f);
        CHECK(ctrl.omega_target[i] == 0.0f);
    }
    CHECK(ctrl.vx_eff == 0.0f && ctrl.vy_eff == 0.0f && ctrl.wz_eff == 0.0f);

    /* Report real wheel speed recovery: the latched trip does NOT clear and no
     * drive output returns while the old ENABLE+command is still applied. */
    for (i = 0; i < 4; ++i) {
        in.wheel_rpm[i] = 100.0f;
    }
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.stall_mask == (uint8_t)PROTO_STALL_ALL);
    CHECK(ctrl.stall_latched != 0U);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
        CHECK(ctrl.rpm_target[i] == 0.0f);
    }
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.stall_mask == (uint8_t)PROTO_STALL_ALL);
    CHECK(ctrl.stall_latched != 0U);
    /* Only an explicit reset (App revoke path) clears the trip; fresh enable drives. */
    chassis_ctrl_reset(&ctrl);
    CHECK(ctrl.stall_mask == 0U && ctrl.stall_latched == 0U);
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.stall_mask == 0U && ctrl.stall_latched == 0U);
    CHECK(ctrl.pwm_out[0] > 20.0f);

    /* Selective stall: only RR has zero speed -> only bit3 set. */
    init_chassis_for_test(&ctrl, &cfg);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    in.vx_cmd = 1.0f;
    in.max_pwm_pct = 100.0f;
    for (i = 0; i < 3; ++i) {
        in.wheel_rpm[0] = 100.0f;
        in.wheel_rpm[1] = 100.0f;
        in.wheel_rpm[2] = 100.0f;
        in.wheel_rpm[3] = 0.0f;
        chassis_ctrl_step(&ctrl, &in);
    }
    CHECK(ctrl.stall_mask == (uint8_t)PROTO_STALL_RR);
    CHECK(ctrl.stall_latched != 0U);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
        CHECK(ctrl.rpm_target[i] == 0.0f);
    }
    CHECK((uint8_t)PROTO_STALL_RR == (uint8_t)(1U << 3));
    CHECK((uint8_t)PROTO_STALL_FL == (uint8_t)(1U << 0));
    CHECK((uint8_t)PROTO_STALL_FR == (uint8_t)(1U << 1));
    CHECK((uint8_t)PROTO_STALL_RL == (uint8_t)(1U << 2));

    /* Push-torque mode lowers the active PWM ceiling dynamically. */
    chassis_ctrl_init(&ctrl, &cfg);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_PUSH_TORQUE_LIM);
    in.vx_cmd = 1.0f;
    in.max_pwm_pct = 100.0f;
    for (i = 0; i < 6; ++i) {
        in.wheel_rpm[0] = 100.0f;
        in.wheel_rpm[1] = 100.0f;
        in.wheel_rpm[2] = 100.0f;
        in.wheel_rpm[3] = 100.0f;
        chassis_ctrl_step(&ctrl, &in);
        CHECK(fabsf(ctrl.pwm_out[0]) <= cfg.push_pwm_pct + 1e-4f);
    }
    CHECK(ctrl.pwm_out[0] <= 45.0f + 1e-4f);
    CHECK(ctrl.pwm_out[0] > 1.0f);

    /* Push-torque mode with FR mechanically blocked (0 rpm) MUST reach stall. */
    chassis_ctrl_init(&ctrl, &cfg);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_PUSH_TORQUE_LIM);
    in.vx_cmd = 1.0f;
    in.max_pwm_pct = 100.0f;
    for (i = 0; i < 6; ++i) {
        in.wheel_rpm[0] = 100.0f;
        in.wheel_rpm[1] = 0.0f;
        in.wheel_rpm[2] = 100.0f;
        in.wheel_rpm[3] = 100.0f;
        chassis_ctrl_step(&ctrl, &in);
    }
    CHECK(ctrl.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK(ctrl.stall_latched != 0U);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
    }

    /* Dynamic max_pwm_pct is an additional ceiling; zero gives zero drive. */
    chassis_ctrl_init(&ctrl, &cfg);
    in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    in.max_pwm_pct = 30.0f;
    for (i = 0; i < 2; ++i) { /* below the 15 ms bench hold: no stall trip yet */
        chassis_ctrl_step(&ctrl, &in);
        CHECK(fabsf(ctrl.pwm_out[0]) <= 30.0f + 1e-4f);
    }
    CHECK(ctrl.pwm_out[0] > 1.0f);
    CHECK(ctrl.stall_mask == 0U && ctrl.stall_latched == 0U);
    in.max_pwm_pct = 0.0f;
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.pwm_out[0] == 0.0f && ctrl.stall_mask == 0U);
    CHECK(ctrl.stall_latched == 0U);
    /* A zero PWM ceiling can never satisfy the stall PWM condition, even held
     * for a long time with zero wheel feedback: no false stall trip. */
    for (i = 0; i < 20; ++i) {
        chassis_ctrl_step(&ctrl, &in);
        CHECK(ctrl.stall_mask == 0U && ctrl.stall_latched == 0U);
        CHECK(ctrl.pwm_out[0] == 0.0f);
    }
    /* Zero ceiling must publish a consistent zero-demand snapshot: otherwise
     * telemetry/VOFA keep reporting the previous non-zero targets and twist
     * even though no PWM is being applied. */
    CHECK(ctrl.vx_eff == 0.0f && ctrl.vy_eff == 0.0f && ctrl.wz_eff == 0.0f);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.omega_target[i] == 0.0f);
        CHECK(ctrl.rpm_target[i] == 0.0f);
        CHECK(ctrl.pwm_raw[i] == 0.0f);
        CHECK(ctrl.pwm_out[i] == 0.0f);
    }

    /* Dynamic accel_limit caps linear slew: first outer tick vx <= 0.5*0.01. */
    chassis_ctrl_init(&ctrl, &cfg);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    in.vx_cmd = 1.0f;
    in.max_pwm_pct = 30.0f;
    in.accel_limit = 0.5f;
    chassis_ctrl_step(&ctrl, &in);
    CHECK_NEAR(ctrl.ax_applied, 0.5f, 1e-6f);
    CHECK_NEAR(ctrl.vx_limited, 0.005f, 1e-5f);
    CHECK_NEAR(ctrl.vy_limited, 0.0f, 1e-7f);
    CHECK_NEAR(ctrl.wz_limited, 0.0f, 1e-7f);
    CHECK_NEAR(ctrl.vx_eff, 0.005f, 1e-5f);

    /* Yaw lock across +179/-179: cascade commands a small negative turn. */
    chassis_ctrl_init(&ctrl, &cfg);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_YAW_LOCK);
    in.target_yaw = deg(179.0f);
    in.meas_yaw = deg(-179.0f);
    in.max_pwm_pct = 100.0f;
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.wz_des < 0.0f && ctrl.wz_des > -0.3f);
    CHECK(ctrl.wz_limited < 0.0f && ctrl.wz_limited > -0.3f);
    CHECK(ctrl.omega_target[0] > 0.0f);  /* clockwise / negative wz: left wheels forward */
    CHECK(ctrl.omega_target[1] < 0.0f);
    CHECK(ctrl.omega_target[2] > 0.0f);
    CHECK(ctrl.omega_target[3] < 0.0f);

    /* Vision outer loop: positive X/Y/yaw error yields positive trim. */
    chassis_ctrl_init(&ctrl, &cfg);
    in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    in.vision_closed_loop = 1U;
    in.err_x = 0.05f;
    in.err_y = 0.03f;
    in.err_yaw = 0.04f;
    in.target_yaw = 0.0f;
    in.meas_yaw = 0.0f;
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.vx_des > 0.0f);
    CHECK(ctrl.vy_des > 0.0f);
    CHECK(ctrl.wz_des > 0.0f);

    /* Soft e-stop and disabled state drop drive immediately and reset state. */
    in.ctrl_flags = (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_SOFT_ESTOP);
    chassis_ctrl_step(&ctrl, &in);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
    }
    CHECK(ctrl.stall_mask == 0U);
    CHECK(ctrl.tick_count == 0U);
    in.ctrl_flags = 0U;
    chassis_ctrl_step(&ctrl, &in);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
    }
}

/* ========================================================================== */
/* 5. Mahony six-axis attitude estimator                                       */
/* ========================================================================== */

typedef struct {
    float w;
    float x;
    float y;
    float z;
} quat_t;

static quat_t q_mul(quat_t a, quat_t b)
{
    quat_t r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}

static void test_mahony(void)
{
    mahony_t est;
    quat_t qx;
    quat_t qy;
    quat_t qt;
    float ax;
    float ay;
    float az;
    const float dt = 0.005f;
    const float omega = 1.2f;
    const float bias_x = 0.03f;
    const float bias_y = -0.02f;
    const float bias_z = 0.07f;
    int i;
    int norm_ok = 1;

    begin_test("Mahony 6-axis: static convergence, bias calibration, pure-yaw tracking");
    /* True attitude: roll=+0.3 rad, pitch=-0.2 rad, yaw=0. */
    qx.w = cosf(0.15f); qx.x = sinf(0.15f); qx.y = 0.0f; qx.z = 0.0f;
    qy.w = cosf(-0.10f); qy.x = 0.0f; qy.y = sinf(-0.10f); qy.z = 0.0f;
    {
        quat_t id = {1.0f, 0.0f, 0.0f, 0.0f};
        qt = q_mul(id, q_mul(qy, qx));
    }
    /* Expected stationary specific force in body = R(q)^T * [0,0,1]^T. */
    ax = 2.0f * (qt.x * qt.z - qt.w * qt.y);
    ay = 2.0f * (qt.w * qt.x + qt.y * qt.z);
    az = qt.w * qt.w - qt.x * qt.x - qt.y * qt.y + qt.z * qt.z;

    mahony_init(&est, 1.0f, 0.02f, dt);
    for (i = 0; i < 4000; ++i) { /* 20 s of static data from identity start */
        uint8_t used = mahony_update(&est, ax, ay, az, 0.0f, 0.0f, 0.0f, dt);
        float qn = sqrtf(est.q[0] * est.q[0] + est.q[1] * est.q[1] +
                         est.q[2] * est.q[2] + est.q[3] * est.q[3]);
        if (used == 0U || fabsf(qn - 1.0f) > 1e-5f) {
            norm_ok = 0;
        }
    }
    CHECK(norm_ok == 1);
    CHECK_NEAR(est.roll, 0.3f, 0.01f);
    CHECK_NEAR(est.pitch, -0.2f, 0.01f);
    /* Yaw is unobservable from gravity; correcting an initial tilt may couple
     * a small geometric yaw change, so static convergence checks roll/pitch. */
    CHECK(fabsf(est.yaw) < 0.05f);
    CHECK(est.accel_used != 0.0f);

    /* Static gyro-only step (zero accel) is accepted and keeps unit norm. */
    mahony_reset(&est);
    CHECK(mahony_update(&est, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, dt) == 0U);
    {
        float qn = sqrtf(est.q[0] * est.q[0] + est.q[1] * est.q[1] +
                         est.q[2] * est.q[2] + est.q[3] * est.q[3]);
        CHECK_NEAR(qn, 1.0f, 1e-6f);
    }

    /* Boot calibration with constant raw gyro biases. */
    {
        float samples[30 * 3];
        for (i = 0; i < 30; ++i) {
            samples[i * 3 + 0] = bias_x;
            samples[i * 3 + 1] = bias_y;
            samples[i * 3 + 2] = bias_z;
        }
        mahony_init(&est, 1.0f, 0.02f, dt);
        mahony_calibrate_gyro(&est, samples, 30U);
        CHECK_NEAR(est.gyro_bias[0], bias_x, 1e-6f);
        CHECK_NEAR(est.gyro_bias[1], bias_y, 1e-6f);
        CHECK_NEAR(est.gyro_bias[2], bias_z, 1e-6f);
        CHECK_NEAR(est.q[0], 1.0f, 1e-7f);
    }

    /* Pure constant yaw rate with flat accelerometer: unbiased yaw tracking
     * across the +pi branch cut and high-precision compensated yaw_rate. */
    norm_ok = 1;
    for (i = 0; i < 600; ++i) { /* 3.0 s -> 3.6 rad, wrapped to -2.683185 rad */
        uint8_t used = mahony_update(&est, 0.0f, 0.0f, 1.0f,
                                     bias_x, bias_y, omega + bias_z, dt);
        float qn = sqrtf(est.q[0] * est.q[0] + est.q[1] * est.q[1] +
                         est.q[2] * est.q[2] + est.q[3] * est.q[3]);
        if (used == 0U || fabsf(qn - 1.0f) > 1e-5f) {
            norm_ok = 0;
        }
    }
    CHECK(norm_ok == 1);
    CHECK_NEAR(est.yaw, wrap_pi(omega * 3.0f), 0.002f);
    CHECK(est.yaw < 0.0f);
    CHECK_NEAR(est.roll, 0.0f, 1e-4f);
    CHECK_NEAR(est.pitch, 0.0f, 1e-4f);
    CHECK_NEAR(est.gyro_corrected[2], omega, 1e-3f);
    CHECK_NEAR(est.yaw_rate, omega, 1e-3f);
    CHECK(est.roll >= -CTRL_PI && est.roll <= CTRL_PI);
    CHECK(est.yaw >= -CTRL_PI && est.yaw <= CTRL_PI);

    /* Wrong/absent accelerometer must not inject NaN into quaternion. */
    mahony_reset(&est);
    for (i = 0; i < 20; ++i) {
        (void)mahony_update(&est, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, dt);
    }
    CHECK(isfinite(est.q[0]) && isfinite(est.q[1]) && isfinite(est.q[2]) && isfinite(est.q[3]));
    CHECK(isfinite(est.yaw));
}

/* ========================================================================== */
/* 6. P0-3 strict stall safety: confirmed stall clears target/output and       */
/*    stays latched (brake is applied by the App layer; controller outputs 0)  */
/* ========================================================================== */

static void test_stall_brake_latch(void)
{
    chassis_ctrl_config_t cfg;
    chassis_ctrl_t ctrl;
    chassis_ctrl_input_t in;
    int i;

    begin_test("stall brake latch: confirmed stall zeroes target/output and stays latched after wheel recovery");

    init_chassis_for_test(&ctrl, &cfg);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    in.vx_cmd = 1.0f;
    in.max_pwm_pct = 100.0f;
    chassis_ctrl_step(&ctrl, &in);
    chassis_ctrl_step(&ctrl, &in);
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.stall_mask == (uint8_t)PROTO_STALL_ALL);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
        CHECK(ctrl.pwm_raw[i] == 0.0f);
        CHECK(ctrl.rpm_target[i] == 0.0f);
        CHECK(ctrl.omega_target[i] == 0.0f);
        CHECK(ctrl.wheel_pi[i].output == 0.0f);
    }
    CHECK(ctrl.vx_eff == 0.0f && ctrl.vy_eff == 0.0f && ctrl.wz_eff == 0.0f);

    /* Wheel speed comes back while the old ENABLE + 1 m/s command is still present:
     * strict policy must stay latched instead of resuming drive. */
    for (i = 0; i < 4; ++i) {
        in.wheel_rpm[i] = 100.0f;
    }
    for (i = 0; i < 4; ++i) {
        chassis_ctrl_step(&ctrl, &in);
    }
    CHECK(ctrl.stall_mask == (uint8_t)PROTO_STALL_ALL);
    for (i = 0; i < 4; ++i) {
        CHECK(ctrl.pwm_out[i] == 0.0f);
        CHECK(ctrl.rpm_target[i] == 0.0f);
    }
    CHECK(ctrl.vx_eff == 0.0f);

    /* Only an explicit reset (App revoke) clears the controller latch; a fresh enable then drives. */
    chassis_ctrl_reset(&ctrl);
    CHECK(ctrl.stall_mask == 0U);
    memset(&in, 0, sizeof(in));
    in.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    in.vx_cmd = 1.0f;
    in.max_pwm_pct = 100.0f;
    for (i = 0; i < 4; ++i) {
        in.wheel_rpm[i] = 100.0f;
    }
    chassis_ctrl_step(&ctrl, &in);
    CHECK(ctrl.stall_mask == 0U);
    CHECK(ctrl.pwm_out[0] != 0.0f);
}

int main(void)
{
    int failed_before_mahony;

    printf("=== Control/ C99 unit test suite ===\n");
    printf("geometry: D=%.4f R=%.4f lx=%.5f ly=%.5f k=%.5f beta=%.1f deg\n",
           (double)CTRL_MECANUM_D, (double)CTRL_MECANUM_R,
           (double)CTRL_MECANUM_LX, (double)CTRL_MECANUM_LY,
           (double)CTRL_MECANUM_LX_PLUS_LY, (double)(CTRL_MECANUM_BETA_RAD * CTRL_RAD_TO_DEG));
    printf("default layout macro = %d, dt_inner=%.4f s, dt_outer=%.4f s\n",
           (int)CTRL_MECANUM_LAYOUT, (double)CTRL_DT_INNER, (double)CTRL_DT_OUTER);

    test_kinematics();
    test_odometry();
    test_incremental_pi();
    test_pid_and_slew();
    test_stall_detector();
    test_chassis(0);
    test_chassis(1);
    test_stall_brake_latch();
    failed_before_mahony = g_failures;
    test_mahony();

    printf("\n=== SUMMARY ===\n");
    printf("checks=%d failures=%d (pre-Mahony failures=%d)\n", g_checks, g_failures, failed_before_mahony);
    if (g_failures == 0) {
        printf("ALL TESTS PASS\n");
    } else {
        printf("TESTS FAILED\n");
    }
    return (g_failures == 0) ? 0 : 1;
}
