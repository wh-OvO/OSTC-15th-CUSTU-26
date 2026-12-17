/**
 * @file app_shared_state.h
 * @brief Thread-safe zero-heap blackboard shared by the seven FreeRTOS tasks.
 *
 * Every getter/setter copies a whole snapshot struct inside a short critical
 * section (FreeRTOS taskENTER_CRITICAL / PRIMASK on bare metal), so readers
 * never observe a torn multi-field update. No dynamic allocation is used.
 */
#ifndef APP_SHARED_STATE_H
#define APP_SHARED_STATE_H

#include <stdint.h>

#include "protocol_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_WHEEL_COUNT 4U

/* -------------------------------------------------------------------------- */
/* 1. Host command / heartbeat snapshot (written by Task_Comm_Rx, read all)    */
/* -------------------------------------------------------------------------- */

typedef struct {
    proto_cmd_base_vel_t cmd_base_vel;   /* latest accepted 0x101 (zeroed/masked by the safety latches) */
    proto_cmd_vision_trim_t vision_trim; /* latest valid 0x102 */
    proto_cmd_yaw_param_t yaw_param;     /* latest valid 0x103 */
    proto_cmd_host_sync_t host_sync;     /* latest valid 0x104 */
    uint32_t last_hb_ms;                 /* timestamp of latest valid 0x101 or 0x104 */
    uint32_t last_cmd_vel_ms;            /* timestamp of latest ACCEPTED ENABLE=1 0x101 (arming or motion) */
    uint32_t hb_frame_count;             /* total valid heartbeat-feeding frames */
    uint32_t brake_gen;                  /* monotonic stop/fault generation (preemption guard for Control) */
    uint32_t rx_batch_id;                /* ++ at each Comm_Rx drain; frames of one drain share this id */
    uint32_t stop_batch_id;              /* batch id of the last disarm event (stop/soft-e-stop/clear/fault/timeout/stall) */
    uint32_t arm_batch_id;               /* batch id of the last accepted pure-ENABLE arming handshake */
    uint32_t soft_estop_batch_id;        /* batch id of the SOFT_ESTOP frame that set soft_estop_source */
    uint8_t hb_seen;                     /* 1 after first valid 0x101/0x104 */
    uint8_t have_cmd_base_vel;
    uint8_t have_vision_trim;
    uint8_t have_yaw_param;
    uint8_t have_host_sync;
    uint8_t cmd_vel_fresh_seen;          /* 1 while a valid ENABLE=1 0x101 is active */
    uint8_t soft_estop_source;           /* persistent soft-e-stop source latch: set by any SOFT_ESTOP 0x101;
                                          * cleared ONLY by a canonical stop (three speeds 0, flags 0) in a LATER batch */
    uint8_t soft_estop_pending;          /* soft-e-stop fault evidence not yet acknowledged by Task_Safety */
    uint8_t stop_latched;                /* disarmed latch: set by STOP/SOFT_ESTOP/CLEAR/timeout/fault/stall;
                                          * cleared ONLY by a pure-ENABLE 0x101 (ENABLE=1, all speeds 0, no SOFT_ESTOP)
                                          * received in a LATER batch than the disarm event */
    uint8_t stall_latched_mask;          /* persistent confirmed-stall wheel latch (PROTO_STALL_* bits);
                                          * cleared ONLY by an accepted CLEAR_FAULT */
} app_host_snapshot_t;

/* -------------------------------------------------------------------------- */
/* 2. Encoder / motion / odometry / IMU snapshots                             */
/* -------------------------------------------------------------------------- */

typedef struct {
    float rpm[APP_WHEEL_COUNT];          /* measured output-shaft speed, rev/min (FL FR RL RR) */
    float omega_rad_s[APP_WHEEL_COUNT];  /* same, rad/s */
    uint8_t valid_mask;                  /* bit i = wheel i sample valid this tick */
    uint8_t reserved[3];
    uint32_t timestamp_ms;
    uint32_t update_count;
} app_encoder_snapshot_t;

typedef struct {
    float rpm_target[APP_WHEEL_COUNT];   /* controller IK targets, rev/min */
    float pwm_out_pct[APP_WHEEL_COUNT];  /* final controller PWM %, [-100, +100] */
    float pwm_duty[APP_WHEEL_COUNT];     /* normalized duty actually written, [-1, +1] */
    float vx_eff_m_s;                    /* slew-limited / IK-scaled effective twist */
    float vy_eff_m_s;
    float wz_eff_rad_s;
    float target_yaw_rad;                /* from latest 0x103, rad */
    float max_pwm_pct;                   /* from latest 0x103 or default 100 */
    float accel_limit_m_s2;              /* from latest 0x103, m/s^2 (0 = config default) */
    uint32_t timestamp_ms;
    uint32_t tick_count;                 /* chassis_ctrl ticks since init/reset */
    uint32_t update_count;               /* Task_Control active steps */
    uint32_t error_count;                /* encoder/BSP/non-finite faults observed */
    uint8_t active_ctrl_flags;           /* flags actually fed to chassis_ctrl_step */
    uint8_t stall_mask;                  /* controller per-wheel stall mask bit0..3 */
    uint8_t stall_derated;               /* DEPRECATED: always 0 in strict stall-brake mode */
    uint8_t control_active;              /* 1 = controller writes PWM in ARMED_RUN (0 when braked/inactive) */
    uint8_t yaw_lock_active;
    uint8_t stall_latched;               /* controller confirmed a stall and latched zero-output protection */
    uint8_t reserved[2];
} app_motion_snapshot_t;

typedef struct {
    float x_m;                           /* local odometry X, m */
    float y_m;                           /* local odometry Y, m */
    float yaw_rad;                       /* local odometry heading, rad, [-pi, pi) */
    float vx_m_s;                        /* wheel-FK measured forward speed, m/s */
    float vy_m_s;                        /* wheel-FK measured left speed, m/s */
    float wz_rad_s;                      /* wheel-FK measured yaw rate, rad/s */
    float vx_world_m_s;
    float vy_world_m_s;
    float imu_yaw_rad;                   /* fused heading fed to odometry, rad */
    float imu_gz_rad_s;                  /* bias-compensated gyro Z reported to 0x202 */
    float last_vision_dx_m;
    float last_vision_dy_m;
    float last_vision_dyaw_rad;
    uint32_t timestamp_ms;
    uint32_t update_count;
    uint32_t vision_applied_count;
    uint32_t reset_count;
    uint8_t odom_flags;                  /* PROTO_ODOM_FLAG_* */
    uint8_t imu_yaw_valid;
    uint8_t imu_gz_valid;
    uint8_t valid;
} app_odom_snapshot_t;

typedef struct {
    float roll_rad;
    float pitch_rad;
    float yaw_rad;                       /* WIT absolute yaw or Mahony fused yaw */
    float gx;                            /* body rates, rad/s (compensated for SPI2) */
    float gy;
    float gz;
    float ax;                            /* accelerometer, m/s^2 (raw sensor axes) */
    float ay;
    float az;
    float mahony_yaw_rad;
    float yaw_rate_rad_s;                /* compensated gyro Z used for odometry */
    float raw_gz_rad_s;                  /* uncompensated gyro Z for diagnostics */
    uint32_t sample_count;
    uint32_t err_cnt;
    uint32_t timestamp_ms;
    uint8_t valid;                       /* raw backend sample currently fresh */
    uint8_t fused_valid;                 /* heading/rate usable by odometry */
    uint8_t mahony_active;               /* SPI2: gyro calibrated and estimator running */
    uint8_t backend;                     /* 1=WIT_UART, 2=SPI2_ICM42688 */
    uint8_t imu_fault;                   /* latched-by-persistence sensor fault indication */
    uint8_t reserved[3];
} app_imu_snapshot_t;

/* -------------------------------------------------------------------------- */
/* 3. Power / HMI / safety snapshots                                          */
/* -------------------------------------------------------------------------- */

typedef struct {
    uint16_t vbat_mv;
    float vbat_volts;
    float currents_a[4];
    uint32_t sample_count;
    uint32_t timestamp_ms;
    uint8_t valid;
    uint8_t low_voltage;                 /* BSP hysteresis (<10.5 V set, >10.8 V clear) */
    uint8_t reserved[2];
} app_power_snapshot_t;

typedef struct {
    uint32_t start_press_count;
    uint32_t k1_press_count;
    uint32_t poll_count;
    uint32_t timestamp_ms;
    uint8_t initialized;
    uint8_t estop_active;                /* debounced hardware PE0 */
    uint8_t start_pressed;               /* debounced level, 1 = pressed */
    uint8_t k1_pressed;                  /* debounced level, 1 = pressed */
    uint8_t team_local_white;            /* PE4 dial: 1 = white, 0 = red */
    uint8_t reserved[3];
} app_hmi_snapshot_t;

/* Buzzer rhythm requested from Task_Logic_FSM (diagnostic + test observable). */
#define APP_BUZZER_SILENT          0U
#define APP_BUZZER_STARTUP_PING    1U
#define APP_BUZZER_LOW_VOLT_SLOW   2U
#define APP_BUZZER_ESTOP_LONG      3U
#define APP_BUZZER_STALL_WARN      4U

typedef struct {
    uint8_t hmi_bits;                    /* PROTO_HMI_* assembled for 0x204 */
    uint8_t team_is_white;               /* effective/reported team */
    uint8_t team_from_host;              /* 1 = latest valid 0x104 supplied the team */
    uint8_t buzzer_mode;                 /* APP_BUZZER_* */
    uint8_t status_led_on;               /* PE1 commanded state */
    uint8_t k1_test_flash;               /* K1 test event counter low byte */
    uint8_t reserved[2];
    uint32_t start_event_count;          /* consumed PE3 press edges */
    uint32_t k1_event_count;             /* consumed K1 press edges */
    uint32_t update_count;
    uint32_t timestamp_ms;
} app_hmi_ui_snapshot_t;

typedef struct {
    uint8_t fsm_state;                   /* PROTO_FSM_* */
    uint8_t fault_bits;                  /* PROTO_FAULT_* (latched faults + dynamic STALL_ANY) */
    uint8_t stall_mask;                  /* PROTO_STALL_* valid in STALL_PROTECT, else 0 */
    uint8_t estop_active;                /* effective source now: hw PE0 or latched software request */
    uint8_t hw_estop_active;             /* debounced hardware PE0 source */
    uint8_t sw_estop_active;             /* latest ctrl_flags still carries SOFT_ESTOP */
    uint8_t motor_brake_commanded;       /* FSM has commanded active brake for this state */
    uint8_t reserved0;
    uint32_t event_seq;                  /* increments whenever 0x204 content must be pushed now */
    uint32_t state_enter_ms;
    uint32_t state_enter_count;
    uint32_t fault_clear_count;          /* accepted CLEAR_FAULT events */
    uint32_t clear_rejected_count;       /* invalid/rejected CLEAR_FAULT events */
    uint32_t hb_timeout_count;
    uint32_t cmd_vel_timeout_count;      /* 0x101 independent motion-freshness expirations (0x104 cannot keep alive) */
    uint32_t estop_count;
    uint32_t low_voltage_count;
    uint32_t stall_protect_count;
    uint32_t last_fault_bits;            /* faults present immediately before last clear */
} app_safety_snapshot_t;

typedef struct {
    uint32_t can_busoff_events;          /* number of entering-bus-off episodes observed */
    uint32_t can_recovery_attempts;
    uint32_t can_recovery_successes;
    uint32_t can_recovery_failures;
    uint8_t can_bus_off;                 /* 1 = Bus-Off currently active (after any recovery try) */
    uint8_t reserved[3];
} app_system_health_t;

/* Diagnostic counters (atomic increments under the blackboard critical section). */
typedef enum {
    APP_DIAG_RX_CAN_FRAME = 0,
    APP_DIAG_RX_CAN_VALID,
    APP_DIAG_RX_CAN_INVALID,
    APP_DIAG_RX_CMD_101,
    APP_DIAG_RX_VISION_102,
    APP_DIAG_RX_YAW_103,
    APP_DIAG_RX_HOST_104,
    APP_DIAG_RX_UART_VALID,
    APP_DIAG_RX_UART_INVALID,
    APP_DIAG_TX_201,
    APP_DIAG_TX_202,
    APP_DIAG_TX_203,
    APP_DIAG_TX_204_PERIODIC,
    APP_DIAG_TX_204_EVENT,
    APP_DIAG_TX_FAIL,
    APP_DIAG_CONTROL_STEP,
    APP_DIAG_CONTROL_ERROR,
    APP_DIAG_IMU_STEP,
    APP_DIAG_IMU_SAMPLE,
    APP_DIAG_SAFETY_STEP,
    APP_DIAG_LOGIC_STEP,
    APP_DIAG_HMI_STEP,
    APP_DIAG_VOFA_TX_OK,
    APP_DIAG_VOFA_TX_FAIL,
    APP_DIAG_CMD_VEL_TIMEOUT,
    APP_DIAG_CONTROL_BRAKE_ABORT,
    APP_DIAG_STALL_BRAKE_LATCH,
    APP_DIAG_COUNT
} app_diag_counter_t;

typedef struct {
    uint32_t counter[APP_DIAG_COUNT];
} app_diag_snapshot_t;

/* -------------------------------------------------------------------------- */
/* API                                                                        */
/* -------------------------------------------------------------------------- */

void app_shared_init(void);

/* Host input side (Task_Comm_Rx) */
/** Start a new Comm_Rx drain batch. Frames ingested before the next call share
 *  the new rx_batch_id; cross-batch checks (stop revoke, arming) use this id. */
void app_shared_begin_rx_batch(void);
void app_shared_apply_cmd_base_vel(const proto_cmd_base_vel_t *cmd, uint32_t now_ms);
/**
 * 0x101 ingestion with persistent, cross-batch safety latches (no wire change):
 *  - Any valid 0x101 refreshes the link heartbeat only.
 *  - SOFT_ESTOP sets `soft_estop_source` + `soft_estop_pending` + `stop_latched` and bumps
 *    `brake_gen`. While `soft_estop_source` is set every non-SOFT_ESTOP frame is
 *    heartbeat-only; the source is revoked ONLY by a canonical stop (vx=vy=wz=0,
 *    ctrl_flags==0) received in a strictly later batch.
 *  - ENABLE=0 sets `stop_latched` (disarmed) and bumps `brake_gen`; it never revokes a
 *    soft-e-stop source.
 *  - While `stop_latched`, ENABLE=1 frames are heartbeat-only unless they are a pure
 *    enable handshake (all three speeds zero, no SOFT_ESTOP) in a strictly later batch.
 *    That handshake arms at zero demand; motion ENABLE frames are accepted only in a
 *    batch strictly later than the handshake. This blocks old/replayed ENABLE+velocity
 *    frames after STOP/CLEAR/timeout/fault/stall until an explicit fresh enable.
 *  - `last_cmd_vel_ms` / `cmd_vel_fresh_seen` are refreshed ONLY for accepted
 *    ENABLE=1 frames (arming handshake or accepted motion).
 */
void app_shared_apply_vision_trim(const proto_cmd_vision_trim_t *cmd, uint32_t now_ms);
void app_shared_apply_yaw_param(const proto_cmd_yaw_param_t *cmd, uint32_t now_ms);
void app_shared_apply_host_sync(const proto_cmd_host_sync_t *cmd, uint32_t now_ms);
void app_shared_get_host(app_host_snapshot_t *out);

/* One-shot events atomically taken (consumed) by the owning task. Return 1 if present. */
uint8_t app_shared_take_vision_event(proto_cmd_vision_trim_t *out_cmd);
uint8_t app_shared_take_reset_odom_event(void);
uint8_t app_shared_take_clear_fault_event(void);
uint32_t app_shared_get_brake_gen(void);
uint32_t app_shared_bump_brake_gen(void);

/** Task_Safety acknowledges that it has latched the soft-e-stop fault. Clears
 *  only `soft_estop_pending`; the source latch stays until a fresh canonical stop. */
void app_shared_ack_soft_estop_pending(void);

/** Task_Control confirms a wheel stall: persistently latches `stall_latched_mask`,
 *  revokes motion authorization (speeds=0, ENABLE cleared, fresh_seen=0), sets
 *  `stop_latched` and bumps `brake_gen`. Only an accepted CLEAR_FAULT clears it. */
void app_shared_latch_stall(uint8_t wheel_mask);
/** Task_Safety clears the stall latch after accepting a valid CLEAR_FAULT. */
void app_shared_clear_stall_latch(void);

/* Safety FSM mutations of the command snapshot. */
void app_shared_clear_motion_enable(void);   /* speeds=0, clear ENABLE only (keeps SOFT_ESTOP), set stop_latched */
void app_shared_force_disable_control(void); /* speeds=0, ctrl_flags=0, set stop_latched */

/* Snapshot getters/setters. NULL is ignored by setters. */
void app_shared_get_encoder(app_encoder_snapshot_t *out);
void app_shared_set_encoder(const app_encoder_snapshot_t *in);
void app_shared_get_motion(app_motion_snapshot_t *out);
void app_shared_set_motion(const app_motion_snapshot_t *in);
void app_shared_get_odom(app_odom_snapshot_t *out);
void app_shared_set_odom(const app_odom_snapshot_t *in);
void app_shared_get_imu(app_imu_snapshot_t *out);
void app_shared_set_imu(const app_imu_snapshot_t *in);
void app_shared_get_power(app_power_snapshot_t *out);
void app_shared_set_power(const app_power_snapshot_t *in);
void app_shared_get_hmi(app_hmi_snapshot_t *out);
void app_shared_set_hmi(const app_hmi_snapshot_t *in);
void app_shared_get_hmi_ui(app_hmi_ui_snapshot_t *out);
void app_shared_set_hmi_ui(const app_hmi_ui_snapshot_t *in);
void app_shared_get_safety(app_safety_snapshot_t *out);
void app_shared_set_safety(const app_safety_snapshot_t *in);
void app_shared_get_health(app_system_health_t *out);
void app_shared_set_health(const app_system_health_t *in);
void app_shared_get_diag(app_diag_snapshot_t *out);
void app_shared_diag_add(app_diag_counter_t counter, uint32_t amount);

/* Whole-blackboard snapshot (diagnostics/tests only; still atomic). */
typedef struct {
    app_host_snapshot_t host;
    app_encoder_snapshot_t encoder;
    app_motion_snapshot_t motion;
    app_odom_snapshot_t odom;
    app_imu_snapshot_t imu;
    app_power_snapshot_t power;
    app_hmi_snapshot_t hmi;
    app_hmi_ui_snapshot_t hmi_ui;
    app_safety_snapshot_t safety;
    app_system_health_t health;
    app_diag_snapshot_t diag;
} app_blackboard_t;

void app_shared_get_all(app_blackboard_t *out);

#ifdef __cplusplus
}
#endif

#endif /* APP_SHARED_STATE_H */
