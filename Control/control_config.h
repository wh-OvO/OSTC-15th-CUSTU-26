/**
 * @file control_config.h
 * @brief Compile-time mechanical/electrical constants for the chess chassis.
 *
 * C99, single precision, no HAL / RTOS / dynamic allocation.
 * Body frame (right handed): +X forward, +Y left, +Z up; yaw is CCW positive.
 * Wheel order is protocol order: 0=FL, 1=FR, 2=RL, 3=RR.
 */
#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

/* ----------------------------- math constants ----------------------------- */
#define CTRL_PI                         3.14159265358979323846f
#define CTRL_TWO_PI                     6.28318530717958647692f
#define CTRL_HALF_PI                    1.57079632679489661923f
#define CTRL_DEG_TO_RAD                 0.01745329251994329577f
#define CTRL_RAD_TO_DEG                 57.2957795130823208768f

/* ----------------------------- mecanum geometry --------------------------- */
#define CTRL_MECANUM_D                  0.080f      /* wheel diameter, m */
#define CTRL_MECANUM_R                  0.040f      /* wheel radius, m */
/* Measured chassis geometry: front-to-rear wheelbase 200.4 mm, left-right track 115 mm. */
#define CTRL_MECANUM_LX                 0.1002f     /* half wheelbase (X), m = 200.4 / 2 */
#define CTRL_MECANUM_LY                 0.0575f     /* half track (Y), m = 115 / 2 */
#define CTRL_MECANUM_LX_PLUS_LY         0.1577f     /* top-X yaw arm = LX + LY, m */
#define CTRL_MECANUM_BETA_RAD           (45.0f * CTRL_DEG_TO_RAD)
#define CTRL_MECANUM_TAN_BETA           1.0f        /* tan(45 deg) */

/*
 * Roller configurations (compiled-in default selected by CTRL_MECANUM_LAYOUT):
 *   CTRL_MECANUM_LAYOUT_TOP_X     : competition/default wiring. Four driven
 *       rollers form an X when viewed from above; active yaw arm = LX + LY.
 *   CTRL_MECANUM_LAYOUT_CONTACT_X : the from-the-ground X (O when viewed from
 *       above). All roller handedness signs are reversed versus TOP_X; its
 *       active yaw arm is LX - LY. This layout is intentionally supported for
 *       one-switch polarity bring-up, but on this narrow-track chassis its
 *       yaw arm is only LX - LY = 0.0427 m (27% of TOP_X), so it is not the
 *       recommended competition configuration.
 *
 * A runtime model is available for each layout through mecanum_model_init();
 * the default model is chosen at compile time by the macro below.
 */
#define CTRL_MECANUM_LAYOUT_TOP_X       0
#define CTRL_MECANUM_LAYOUT_CONTACT_X   1
#ifndef CTRL_MECANUM_LAYOUT
#define CTRL_MECANUM_LAYOUT             CTRL_MECANUM_LAYOUT_TOP_X
#endif
#if (CTRL_MECANUM_LAYOUT != CTRL_MECANUM_LAYOUT_TOP_X) && \
    (CTRL_MECANUM_LAYOUT != CTRL_MECANUM_LAYOUT_CONTACT_X)
#error "CTRL_MECANUM_LAYOUT must be TOP_X or CONTACT_X"
#endif

/* ------------------------- motor / encoder constants ---------------------- */
#define CTRL_GEAR_RATIO                 30.0f
#define CTRL_ENCODER_PPR                11U
#define CTRL_ENCODER_QUADRATURE         4U
#define CTRL_COUNTS_PER_REV             (1320.0f)  /* 11 * 4 * 30 */
#define CTRL_NOMINAL_NO_LOAD_RPM        320.0f
#define CTRL_NOMINAL_MAX_WHEEL_RAD_S    (CTRL_NOMINAL_NO_LOAD_RPM * CTRL_TWO_PI / 60.0f)
#define CTRL_NOMINAL_MAX_LINEAR_M_S     (CTRL_NOMINAL_MAX_WHEEL_RAD_S * CTRL_MECANUM_R)
#define CTRL_RPM_TO_RAD_S               (CTRL_TWO_PI / 60.0f)
#define CTRL_RAD_S_TO_RPM               (60.0f / CTRL_TWO_PI)

/* ------------------------------ timing ------------------------------------ */
#define CTRL_DT_INNER                   0.005f      /* 200 Hz speed/current loop */
#define CTRL_DT_OUTER                   0.010f      /* 100 Hz outer vision/yaw loop */
#define CTRL_OUTER_DIVIDER              2U          /* two inner ticks per outer tick */

/* ------------------------ default cascade tunings ------------------------- */
/* Gains are expressed in SI command units unless a name says pwm/rpm/a. */
#define CTRL_DEFAULT_MAX_WHEEL_RPM      CTRL_NOMINAL_NO_LOAD_RPM
#define CTRL_DEFAULT_VIS_KP             1.8f
#define CTRL_DEFAULT_VIS_KI             0.25f
#define CTRL_DEFAULT_VIS_KD             0.03f
#define CTRL_DEFAULT_VIS_OUT_LIMIT      1.0f        /* m/s */
#define CTRL_DEFAULT_VIS_YAW_KP         3.0f
#define CTRL_DEFAULT_VIS_YAW_KI         0.35f
#define CTRL_DEFAULT_VIS_YAW_KD         0.02f
#define CTRL_DEFAULT_VIS_YAW_LIMIT      4.0f        /* rad/s */
#define CTRL_DEFAULT_HEADING_KP         4.0f
#define CTRL_DEFAULT_HEADING_KI         0.25f
#define CTRL_DEFAULT_HEADING_KD         0.08f
#define CTRL_DEFAULT_HEADING_OUT_LIMIT  6.0f        /* rad/s */
#define CTRL_DEFAULT_SLEW_AX            1.8f        /* m/s^2 */
#define CTRL_DEFAULT_SLEW_AY            1.8f        /* m/s^2 */
#define CTRL_DEFAULT_SLEW_ALPHA_Z       5.0f        /* rad/s^2 */
#define CTRL_DEFAULT_SPEED_KP           0.40f       /* PWM% per rpm */
#define CTRL_DEFAULT_SPEED_KI           12.0f       /* PWM% per (rpm*s) */
#define CTRL_DEFAULT_SPEED_FF_PCT       4.0f        /* static friction feed-forward */
#define CTRL_DEFAULT_SPEED_FF_MIN_RPM   2.0f
#define CTRL_DEFAULT_MAX_PWM_PCT        100.0f
#define CTRL_DEFAULT_PUSH_PWM_PCT       45.0f       /* push mode ceiling */
#define CTRL_DEFAULT_STALL_PWM_PCT      65.0f
#define CTRL_DEFAULT_STALL_LIMIT_RATIO  0.80f       /* adaptive floor: min(STALL_PWM_PCT, ratio * C_eff) */
#define CTRL_DEFAULT_STALL_TARGET_MIN_RPM 2.0f      /* suppress stall trigger when |rpm_target| <= this */
#define CTRL_DEFAULT_STALL_MIN_RPM      15.0f
#define CTRL_DEFAULT_STALL_HOLD_MS      120.0f
/* Confirmed stall is a latched trip, not a torque ceiling: targets/PWM go to
 * zero and stay there until chassis_ctrl_reset(); the App layer applies active
 * BRAKE on all four motors. The numbers above are uncalibrated bench initials. */
#define CTRL_DEFAULT_CURRENT_FULL_A     4.0f
#define CTRL_DEFAULT_CURRENT_KP         2.0f
#define CTRL_DEFAULT_CURRENT_KI         40.0f

#endif /* CONTROL_CONFIG_H */
