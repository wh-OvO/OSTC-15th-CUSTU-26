/**
 * @file test_app_integration.c
 * @brief End-to-end closed-loop integration test: real Protocol + Control +
 *        BSP drivers (instrumented HAL double at the HAL boundary) + App
 *        (7 task step cores + safety FSM + blackboard).
 *
 * Build/run is host-only (clang-cl on Windows or gcc/clang elsewhere):
 *   App/tests/hal_fake.c replaces BSP/bsp_hal_stub.c so CAN TX/RX, SPI2 ICM,
 *   USART3 DMA and ADC can be observed/injected; all BSP driver logic is real.
 * Compile once with default APP_IMU_BACKEND=WIT_UART and once with
 * -DAPP_IMU_BACKEND=SPI2_ICM42688 (and BSP_IMU_BACKEND_SPI2_ICM42688=1).
 */
#include "app_config.h"

#include <stdio.h>
#include <string.h>

#include "app_entry.h"
#include "app_shared_state.h"
#include "app_tasks.h"

#include "protocol_can.h"
#include "protocol_uart.h"
#include "protocol_vofa.h"

#include "bsp_board.h"
#include "diag/bsp_dwt_diag.h"
#include "comm_hal/bsp_can1.h"
#include "comm_hal/bsp_uart_comm.h"
#include "encoder/bsp_encoder.h"
#include "hmi/bsp_hmi.h"
#include "imu/bsp_imu.h"
#include "motor_driver/bsp_motor_at8236.h"
#include "power_adc/bsp_power_adc.h"

#include "hal_fake.h"

/* ========================================================================== */
/* Mini check framework                                                       */
/* ========================================================================== */

static unsigned g_checks;
static unsigned g_failed_checks;
static unsigned g_groups;
static unsigned g_failed_groups;
static unsigned g_group_checks;
static unsigned g_group_failed;

#define CHECK(cond) \
    do { \
        g_checks++; g_group_checks++; \
        if (!(cond)) { \
            g_failed_checks++; g_group_failed++; \
            printf("    [FAIL] line %d: %s\n", __LINE__, #cond); \
        } \
    } while (0)

#define CHECK_NEAR(actual, expected, tol) \
    do { \
        double _a = (double)(actual); \
        double _e = (double)(expected); \
        double _t = (double)(tol); \
        g_checks++; g_group_checks++; \
        if (!((_a == _a) && (_e == _e) && (_a - _e <= _t) && (_e - _a <= _t))) { \
            g_failed_checks++; g_group_failed++; \
            printf("    [FAIL] line %d: %s = %.6f, expected %.6f +/- %.6f\n", \
                   __LINE__, #actual, _a, _e, _t); \
        } \
    } while (0)

static void group_begin(const char *name)
{
    printf("[ RUN  ] %s\n", name);
    g_group_checks = 0U;
    g_group_failed = 0U;
}

static void group_end(const char *name)
{
    g_groups++;
    if (g_group_failed != 0U) {
        g_failed_groups++;
    }
    printf("[ %s ] %-58s checks=%u failed=%u\n",
           (g_group_failed == 0U) ? "PASS" : "FAIL", name, g_group_checks, g_group_failed);
}

/* ========================================================================== */
/* Peripherals + fake HAL setup                                               */
/* ========================================================================== */

static TIM_HandleTypeDef htim1;
static TIM_HandleTypeDef htim2;
static TIM_HandleTypeDef htim3;
static TIM_HandleTypeDef htim4;
static TIM_HandleTypeDef htim5;
static TIM_HandleTypeDef htim8;
static TIM_HandleTypeDef htim9;
static TIM_HandleTypeDef htim12;
static UART_HandleTypeDef huart1;
static UART_HandleTypeDef huart2;
static UART_HandleTypeDef huart3;
static SPI_HandleTypeDef hspi2;
static ADC_HandleTypeDef hadc1;
static CAN_HandleTypeDef hcan1;
static I2C_HandleTypeDef hi2c1;
static DMA_HandleTypeDef dma_rx1;
static DMA_HandleTypeDef dma_rx2;
static DMA_HandleTypeDef dma_tx3;
static DMA_HandleTypeDef dma_spi_tx;
static DMA_HandleTypeDef dma_spi_rx;
static DMA_HandleTypeDef dma_adc;
static DMA_Stream_TypeDef dma_stream_rx1;
static bsp_handles_t g_handles;

static void setup_peripherals(void)
{
    fake_hal_init();
    memset(&g_handles, 0, sizeof(g_handles));

    htim9.Instance = TIM9;
    htim9.Instance->ARR = 8399U;
    htim12.Instance = TIM12;
    htim12.Instance->ARR = 4199U;
    htim2.Instance = TIM2;
    htim2.Instance->ARR = 4199U;
    htim5.Instance = TIM5;
    htim5.Instance->ARR = 4199U;
    htim1.Instance = TIM1;
    htim3.Instance = TIM3;
    htim4.Instance = TIM4;
    htim8.Instance = TIM8;

    dma_rx1.Instance = &dma_stream_rx1;
    dma_stream_rx1.NDTR = 256U;
    huart1.Instance = USART1;
    huart1.hdmarx = &dma_rx1;
    huart2.Instance = USART2;
    huart2.hdmarx = &dma_rx2;
    huart3.Instance = USART3;
    huart3.hdmatx = &dma_tx3;

    hspi2.Instance = SPI2;
    hspi2.Init.Mode = SPI_MODE_MASTER;
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi2.Init.NSS = SPI_NSS_SOFT;
    hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi2.hdmatx = &dma_spi_tx;
    hspi2.hdmarx = &dma_spi_rx;

    hadc1.Instance = ADC1;
    hadc1.DMA_Handle = &dma_adc;

    hcan1.Instance = CAN1;
    hcan1.Init.Mode = CAN_MODE_NORMAL;
    hcan1.Init.Prescaler = BSP_CAN_PRESCALER;
    hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
    hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
    hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
    /* CubeMX MX_CAN1_Init() leaves the handle READY before our BSP starts it. */
    hcan1.State = HAL_CAN_STATE_READY;
    hcan1.ErrorCode = HAL_CAN_ERROR_NONE;

    hi2c1.Instance = I2C1;

    g_handles.htim_motor[0] = &htim9;
    g_handles.htim_motor[1] = &htim12;
    g_handles.htim_motor[2] = &htim2;
    g_handles.htim_motor[3] = &htim5;
    g_handles.htim_encoder[0] = &htim1;
    g_handles.htim_encoder[1] = &htim3;
    g_handles.htim_encoder[2] = &htim4;
    g_handles.htim_encoder[3] = &htim8;
    g_handles.huart_imu = &huart2;
    g_handles.hspi_imu = &hspi2;
    g_handles.hadc_power = &hadc1;
    g_handles.hcan = &hcan1;
    g_handles.huart_backup = &huart1;
    g_handles.huart_vofa = &huart3;
    g_handles.hi2c_hmi = &hi2c1;
}

/* ========================================================================== */
/* Shared test state + scheduler simulation                                   */
/* ========================================================================== */

static uint32_t g_now;
static app_blackboard_t g_bb;
static uint8_t g_auto_hb;
static uint32_t g_hb_cnt;
/* Optional 20 ms 0x101 motion refresher (emulates real 50 Hz K02 streaming
 * after P0-1 decoupled 0x101 motion freshness from 0x104 link heartbeat). */
static uint8_t g_auto_cmd_vel;
static proto_cmd_base_vel_t g_auto_cmd_vel_msg;
static uint8_t g_auto_cmd_seq;

static void refresh(void)
{
    app_shared_get_all(&g_bb);
}

static void set_now(uint32_t t)
{
    g_now = t;
    bsp_stub_tick_ms = t;
}

/* -------------------------- host CAN frame senders ----------------------- */

static void host_send_raw(uint16_t id, const uint8_t payload[PROTO_CAN_DLC], uint8_t dlc)
{
    bsp_stub_tick_ms = g_now;
    fake_can_inject(id, dlc, payload, 0U, 0U);
}

static void host_send_101(int16_t vx, int16_t vy, int16_t wz, uint8_t flags, uint8_t seq)
{
    proto_cmd_base_vel_t m;
    uint8_t p[PROTO_CAN_DLC];
    m.vx_mm_s = vx;
    m.vy_mm_s = vy;
    m.wz_mrad_s = wz;
    m.ctrl_flags = flags;
    m.seq = seq;
    if (proto_can_pack_cmd_base_vel(&m, p) == PROTO_OK) {
        host_send_raw(PROTO_ID_CMD_BASE_VEL, p, (uint8_t)PROTO_CAN_DLC);
    }
}

static void host_send_101_bad_dlc(int16_t vx, uint8_t dlc)
{
    proto_cmd_base_vel_t m;
    uint8_t p[PROTO_CAN_DLC];
    m.vx_mm_s = vx;
    m.vy_mm_s = 0;
    m.wz_mrad_s = 0;
    m.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    m.seq = 0x55U;
    if (proto_can_pack_cmd_base_vel(&m, p) == PROTO_OK) {
        host_send_raw(PROTO_ID_CMD_BASE_VEL, p, dlc);
    }
}

static void host_send_102(int16_t ex, int16_t ey, int16_t eyaw, uint8_t mode, uint8_t seq)
{
    proto_cmd_vision_trim_t m;
    uint8_t p[PROTO_CAN_DLC];
    m.err_x_mm = ex;
    m.err_y_mm = ey;
    m.err_yaw_mrad = eyaw;
    m.vis_mode = mode;
    m.seq = seq;
    if (proto_can_pack_cmd_vision_trim(&m, p) == PROTO_OK) {
        host_send_raw(PROTO_ID_CMD_VISION_TRIM, p, (uint8_t)PROTO_CAN_DLC);
    }
}

static void host_send_103(int16_t target_yaw, uint8_t max_pwm, uint8_t accel, uint8_t flags, uint8_t seq)
{
    proto_cmd_yaw_param_t m;
    uint8_t p[PROTO_CAN_DLC];
    m.target_yaw_mrad = target_yaw;
    m.max_pwm_pct = max_pwm;
    m.accel_limit_dm_s2 = accel;
    m.cmd_flags = flags;
    m.reserved = 0U;
    m.seq = seq;
    if (proto_can_pack_cmd_yaw_param(&m, p) == PROTO_OK) {
        host_send_raw(PROTO_ID_CMD_YAW_PARAM, p, (uint8_t)PROTO_CAN_DLC);
    }
}

static void host_send_104(uint8_t team, uint32_t hb_counter, uint8_t host_state, uint16_t remain_s)
{
    proto_cmd_host_sync_t m;
    uint8_t p[PROTO_CAN_DLC];
    m.host_state = host_state;
    m.match_sec_rem = remain_s;
    m.team_color = team;
    m.heartbeat_cnt = hb_counter;
    if (proto_can_pack_cmd_host_sync(&m, p) == PROTO_OK) {
        host_send_raw(PROTO_ID_CMD_HOST_SYNC, p, (uint8_t)PROTO_CAN_DLC);
    }
}

/* ------------------------------ ADC emulation ---------------------------- */

static void inject_battery_mv(uint32_t mv)
{
    uint32_t raw;
    uint32_t i;

    raw = (uint32_t)((((float)mv / BSP_POWER_VBAT_DIVIDER_DEFAULT) / 3300.0f) * 4095.0f + 0.5f);
    if (bsp_stub_adc_dma_buffer == NULL) {
        return;
    }
    bsp_stub_adc_dma_buffer[0] = raw;
    bsp_stub_adc_dma_buffer[1] = 2048U;
    bsp_stub_adc_dma_buffer[2] = 2048U;
    bsp_stub_adc_dma_buffer[3] = 2048U;
    bsp_stub_adc_dma_buffer[4] = 2048U;
    for (i = 0U; i < (uint32_t)BSP_POWER_ADC_AVERAGE_WINDOW; i++) {
        HAL_ADC_ConvCpltCallback(&hadc1);
    }
}

/* ------------------------------ wheel plant ------------------------------ */

static double g_sim_rpm[4];
static double g_sim_pos[4];
static int64_t g_sim_sent[4];
static uint8_t g_sim_override[4];

static void sim_wheels_reset(void)
{
    uint8_t i;
    for (i = 0U; i < 4U; i++) {
        g_sim_rpm[i] = 0.0;
        g_sim_pos[i] = 0.0;
        g_sim_sent[i] = 0;
        g_sim_override[i] = 0U;
    }
}

static TIM_TypeDef *sim_timer(uint8_t i)
{
    switch (i) {
    case 0U: return &bsp_stub_tim1;
    case 1U: return &bsp_stub_tim3;
    case 2U: return &bsp_stub_tim4;
    default: return &bsp_stub_tim8;
    }
}

/* Integrate simulated output-shaft rpm into TIM->CNT encoder counts.
 * counts per 5 ms = rpm * (1320 / 60) * 0.005 = rpm * 0.11. */
static void sim_encoder_advance(void)
{
    uint8_t i;
    for (i = 0U; i < 4U; i++) {
        int64_t total;
        int64_t delta;
        g_sim_pos[i] += g_sim_rpm[i] * 0.11;
        total = (g_sim_pos[i] >= 0.0) ? (int64_t)(g_sim_pos[i] + 0.5) : (int64_t)(g_sim_pos[i] - 0.5);
        delta = total - g_sim_sent[i];
        g_sim_sent[i] = total;
        sim_timer(i)->CNT = (uint32_t)(uint16_t)((uint16_t)sim_timer(i)->CNT + (uint16_t)(int16_t)delta);
    }
}

static void sim_update_from_motion(void)
{
    app_motion_snapshot_t m;
    uint8_t i;
    app_shared_get_motion(&m);
    for (i = 0U; i < 4U; i++) {
        if (g_sim_override[i] != 0U) {
            g_sim_rpm[i] = 0.0;
        } else if (m.control_active != 0U) {
            g_sim_rpm[i] = (double)m.rpm_target[i];
        } else {
            g_sim_rpm[i] = 0.0;
        }
    }
}

/* --------------------------- IMU backend injection ----------------------- */

#if (APP_IMU_BACKEND_ID == 1U)
static float g_wit_yaw_rad;
static float g_wit_gz_rad_s = 0.12f;

static int16_t wit_f_to_i16(float x)
{
    return (int16_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

static void wit_feed_11(uint8_t type, int16_t x, int16_t y, int16_t z)
{
    uint8_t f[11];
    uint8_t sum = 0U;
    uint8_t i;
    memset(f, 0, sizeof(f));
    f[0] = 0x55U;
    f[1] = type;
    f[2] = (uint8_t)((uint16_t)x & 0xFFU);
    f[3] = (uint8_t)((uint16_t)x >> 8);
    f[4] = (uint8_t)((uint16_t)y & 0xFFU);
    f[5] = (uint8_t)((uint16_t)y >> 8);
    f[6] = (uint8_t)((uint16_t)z & 0xFFU);
    f[7] = (uint8_t)((uint16_t)z >> 8);
    for (i = 0U; i < 10U; i++) {
        sum = (uint8_t)(sum + f[i]);
    }
    f[10] = sum;
    bsp_imu_wit_feed_bytes(f, 11U);
}

static void wit_feed_sample(void)
{
    /* WT901C defaults: gyro +/-2000 dps -> 0.00106526 rad/s per LSB,
     * angle +/-180 deg -> 9.58738e-5 rad per LSB. */
    wit_feed_11(0x52U, 0, 0, wit_f_to_i16(g_wit_gz_rad_s * 938.687f));
    wit_feed_11(0x53U, 0, 0, wit_f_to_i16(g_wit_yaw_rad * 10430.378f));
}
#endif

#if (APP_IMU_BACKEND_ID == 2U)
static int16_t g_icm_az_raw = 2048;
static int16_t g_icm_bias_gz_raw = 19;
static int16_t g_icm_motion_gz_raw = 0;

static void icm_feed_sample(void)
{
    fake_icm_set_raw(0, 0, g_icm_az_raw, 0, 0, (int16_t)(g_icm_bias_gz_raw + g_icm_motion_gz_raw));
    fake_icm_trigger();
}
#endif

/* ------------------------ 1 ms scheduler simulation ---------------------- */

static void pump_one_ms(void)
{
    g_now++;
    bsp_stub_tick_ms = g_now;

    if ((g_auto_cmd_vel != 0U) && ((g_now % 20U) == 0U)) {
        g_auto_cmd_seq++;
        host_send_101(g_auto_cmd_vel_msg.vx_mm_s,
                      g_auto_cmd_vel_msg.vy_mm_s,
                      g_auto_cmd_vel_msg.wz_mrad_s,
                      g_auto_cmd_vel_msg.ctrl_flags,
                      g_auto_cmd_seq);
    }
    if ((g_auto_hb != 0U) && ((g_now % 100U) == 0U)) {
        g_hb_cnt++;
        host_send_104((uint8_t)PROTO_TEAM_COLOR_WHITE, g_hb_cnt, (uint8_t)PROTO_HOST_STATE_RUN, 90U);
    }
#if (APP_IMU_BACKEND_ID == 1U)
    if ((g_now % 20U) == 0U) {
        wit_feed_sample();
    }
#endif
    if ((g_now % 5U) == 0U) {
        app_task_comm_rx_step(g_now);
    }
    if ((g_now % 10U) == 0U) {
        app_task_safety_step(g_now);
    }
    if ((g_now % 5U) == 0U) {
#if (APP_IMU_BACKEND_ID == 2U)
        icm_feed_sample();
#endif
        sim_encoder_advance();
        app_task_control_step(g_now);
        app_task_imu_odom_step(g_now);
        sim_update_from_motion();
    }
    if ((g_now % 10U) == 0U) {
        app_task_comm_tx_step(g_now);
    }
    if ((g_now % 20U) == 0U) {
        app_task_logic_fsm_step(g_now);
    }
    if ((g_now % 50U) == 0U) {
        app_task_hmi_debug_step(g_now);
        fake_uart3_complete();
    }
}

static void pump_until(uint32_t target_ms)
{
    while ((int32_t)(target_ms - g_now) > 0) {
        pump_one_ms();
    }
}

/* ------------------------------ TX inspection ---------------------------- */

static uint8_t tx_find_latest(uint16_t id, uint8_t out[PROTO_CAN_DLC], uint32_t *tick_out)
{
    size_t n = fake_can_tx_count();
    while (n > 0U) {
        const fake_can_tx_record_t *r = fake_can_tx_get(n - 1U);
        n--;
        if ((r != NULL) && (r->id == id)) {
            memcpy(out, r->data, PROTO_CAN_DLC);
            if (tick_out != NULL) {
                *tick_out = r->tick_ms;
            }
            return 1U;
        }
    }
    return 0U;
}

static int tx_first_tick_204(uint8_t fsm_state, uint8_t fault_contains, uint32_t *tick_out)
{
    size_t i;
    for (i = 0U; i < fake_can_tx_count(); i++) {
        const fake_can_tx_record_t *r = fake_can_tx_get(i);
        if ((r != NULL) && (r->id == PROTO_ID_FB_SAFETY)) {
            proto_fb_safety_t f;
            if ((proto_can_unpack_fb_safety(r->data, PROTO_CAN_DLC, &f) == PROTO_OK) &&
                (f.fsm_state == fsm_state) && ((f.fault_bits & fault_contains) == fault_contains)) {
                if (tick_out != NULL) {
                    *tick_out = r->tick_ms;
                }
                return 1;
            }
        }
    }
    return 0;
}

static int motor_is_braked(uint8_t i)
{
    bsp_motor_state_t s;
    if (bsp_motor_get_state(i, &s) != BSP_OK) {
        return 0;
    }
    return (s.mode == (uint8_t)BSP_MOTOR_MODE_BRAKE);
}

static int all_motors_braked(void)
{
    uint8_t i;
    for (i = 0U; i < 4U; i++) {
        if (motor_is_braked(i) == 0) {
            return 0;
        }
    }
    return 1;
}

static int all_motors_driving_positive(void)
{
    uint8_t i;
    for (i = 0U; i < 4U; i++) {
        bsp_motor_state_t s;
        if (bsp_motor_get_state(i, &s) != BSP_OK) {
            return 0;
        }
        if (!((s.mode == (uint8_t)BSP_MOTOR_MODE_FORWARD) && (s.duty_cmd > 0.01f))) {
            return 0;
        }
    }
    return 1;
}

static double abs_d(double x)
{
    return (x < 0.0) ? -x : x;
}

/* ========================================================================== */
/* Group 01: power-on BOOT_CHECK -> SAFE_IDLE                                 */
/* ========================================================================== */

static void test01_boot(void)
{
    uint8_t payload[8];
    uint8_t i;
    app_status_t st;
    uint32_t wm[APP_TASK_COUNT];
    proto_fb_safety_t fb;

    group_begin("T01 power-on BOOT_CHECK -> SAFE_IDLE, PA15 high, motors braked");
    setup_peripherals();
    sim_wheels_reset();
    set_now(0U);
    g_auto_hb = 0U;
    g_hb_cnt = 0U;
    g_auto_cmd_vel = 0U;
    g_auto_cmd_seq = 100U;
    memset(&g_auto_cmd_vel_msg, 0, sizeof(g_auto_cmd_vel_msg));

    st = App_Init(&g_handles);
    CHECK(st == APP_OK);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_15) != 0U);
    CHECK(bsp_motor_is_initialized() != 0U);
    CHECK(bsp_encoder_is_initialized() != 0U);
    CHECK(bsp_imu_backend_selected() == (uint8_t)APP_IMU_BACKEND_ID);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_BOOT_CHECK);
    for (i = 0U; i < 4U; i++) {
        bsp_motor_state_t ms;
        CHECK(bsp_motor_get_state(i, &ms) == BSP_OK);
        CHECK(ms.mode == (uint8_t)BSP_MOTOR_MODE_COAST); /* 0/0, no output */
        CHECK((ms.ccr_in1 == 0U) && (ms.ccr_in2 == 0U));
    }
    App_GetStackWatermarks(wm);
    for (i = 0U; i < APP_TASK_COUNT; i++) {
        CHECK(wm[i] == 0U); /* no FreeRTOS stacks in deterministic step build */
    }

    inject_battery_mv(12000U);
    /* Negative boot check: PA15 not high -> must stay BOOT_CHECK. */
    bsp_stub_gpioa.ODR &= ~(uint32_t)GPIO_PIN_15;
    app_task_safety_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_BOOT_CHECK);
    CHECK(g_bb.power.valid == 1U);
    CHECK(g_bb.power.vbat_mv > 11950U);
    CHECK(g_bb.power.vbat_mv < 12050U);

    bsp_stub_gpioa.ODR |= (uint32_t)GPIO_PIN_15;
    app_task_safety_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(all_motors_braked() != 0);
    CHECK(g_bb.hmi.initialized == 1U);
    CHECK(g_bb.hmi.estop_active == 0U);

    /* Startup prompt rhythm requested by Task_Logic_FSM on BOOT -> SAFE_IDLE. */
    app_task_logic_fsm_step(0U);
    refresh();
    CHECK(g_bb.hmi_ui.buzzer_mode == APP_BUZZER_STARTUP_PING);
    {
        bsp_hmi_state_t hs;
        CHECK(bsp_hmi_get_state(&hs) == BSP_OK);
        CHECK(hs.buzzer_on == 1U);
        CHECK(g_bb.hmi_ui.status_led_on == 0U); /* local red team steady off in idle */
    }

    /* First 0x204 periodic frame at t=0. */
    app_task_comm_tx_step(0U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_ODOM) == 1U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_MEAS_VEL) == 1U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_WHEEL_RPM) == 1U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_SAFETY) == 1U);
    CHECK(tx_find_latest(PROTO_ID_FB_SAFETY, payload, NULL) != 0U);
    CHECK(proto_can_unpack_fb_safety(payload, PROTO_CAN_DLC, &fb) == PROTO_OK);
    CHECK(fb.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(fb.fault_bits == 0U);
    CHECK(fb.stall_mask == 0U);
    CHECK(fb.vbat_mv > 11950U);
    group_end("T01 power-on BOOT_CHECK -> SAFE_IDLE");
}

/* ========================================================================== */
/* Group 02: local HMI, invalid frames, ARM and full telemetry                */
/* ========================================================================== */

static void test02_arm_and_telemetry(void)
{
    uint8_t payload[8];
    uint8_t i;
    uint32_t tick;
    proto_fb_odom_t od;
    proto_fb_meas_vel_t mv;
    proto_fb_wheel_rpm_t rpmfb;
    proto_fb_safety_t fb;
    bsp_hmi_state_t hs;

    group_begin("T02 HMI keys/team, invalid frames, ARM + 0x201..0x204 telemetry");

    /* ---- local HMI: team dial PE4 high = white before any host sync ---- */
    bsp_stub_gpioe.IDR |= (uint32_t)GPIO_PIN_4;
    for (i = 0U; i < 3U; i++) {
        app_task_safety_step(g_now);
    }
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi.team_local_white == 1U);
    CHECK(g_bb.hmi_ui.team_from_host == 0U);
    CHECK(g_bb.hmi_ui.team_is_white == 1U);
    CHECK((g_bb.hmi_ui.hmi_bits & PROTO_HMI_TEAM_IS_WHITE) != 0U);
    bsp_stub_gpioe.IDR &= ~(uint32_t)GPIO_PIN_4;

    /* ---- start key PE3 active low, 3-sample debounce ---- */
    bsp_stub_gpioe.IDR &= ~(uint32_t)GPIO_PIN_3;
    for (i = 0U; i < 3U; i++) {
        app_task_safety_step(g_now);
    }
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi.start_pressed == 1U);
    CHECK((g_bb.hmi_ui.hmi_bits & PROTO_HMI_START_BTN) != 0U);
    CHECK(g_bb.hmi_ui.start_event_count == 1U);
    bsp_stub_gpioe.IDR |= (uint32_t)GPIO_PIN_3;
    for (i = 0U; i < 3U; i++) {
        app_task_safety_step(g_now);
    }
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi.start_pressed == 0U);
    CHECK((g_bb.hmi_ui.hmi_bits & PROTO_HMI_START_BTN) == 0U);

    /* ---- board K1 PA0 active high ---- */
    bsp_stub_gpioa.IDR |= (uint32_t)GPIO_PIN_0;
    for (i = 0U; i < 3U; i++) {
        app_task_safety_step(g_now);
    }
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi.k1_pressed == 1U);
    CHECK((g_bb.hmi_ui.hmi_bits & PROTO_HMI_K1_PRESSED) != 0U);
    CHECK(g_bb.hmi_ui.k1_event_count == 1U);
    bsp_stub_gpioa.IDR &= ~(uint32_t)GPIO_PIN_0;
    for (i = 0U; i < 3U; i++) {
        app_task_safety_step(g_now);
    }
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi.k1_pressed == 0U);
    /* Local keys never arm the robot: still SAFE_IDLE. */
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);

    /* ---- invalid 0x101 DLC=7 and 0x102/0x103 must NOT feed heartbeat ---- */
    host_send_101_bad_dlc(300, 7U);
    host_send_102(0, 0, 0, PROTO_VIS_MODE_OFF, 1U);
    host_send_103(0, 65U, 12U, 0U, 2U);
    app_task_comm_rx_step(g_now);
    refresh();
    CHECK(g_bb.host.hb_seen == 0U);
    CHECK(g_bb.host.have_cmd_base_vel == 0U);
    CHECK(g_bb.host.have_vision_trim == 1U);
    CHECK(g_bb.host.have_yaw_param == 1U);
    CHECK(g_bb.host.yaw_param.max_pwm_pct == 65U);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);

    /* ---- valid 0x104 (white) + 0x101 pure ENABLE -> ARMED_RUN; motion in next batch ---- */
    host_send_104((uint8_t)PROTO_TEAM_COLOR_WHITE, 1U, (uint8_t)PROTO_HOST_STATE_IDLE, 95U);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 3U);
    app_task_comm_rx_step(g_now);
    refresh();
    CHECK(g_bb.host.hb_seen == 1U);
    CHECK(g_bb.host.last_hb_ms == g_now);
    CHECK(g_bb.host.have_host_sync == 1U);
    CHECK(g_bb.host.have_cmd_base_vel == 1U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(all_motors_driving_positive() == 0); /* armed at zero demand only */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 4U);
    app_task_comm_rx_step(g_now);
    refresh();
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 300);
    CHECK(g_bb.host.last_cmd_vel_ms == g_now);

    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi_ui.team_from_host == 1U);
    CHECK(g_bb.hmi_ui.team_is_white == 1U);
    CHECK(g_bb.hmi_ui.hmi_bits == (uint8_t)PROTO_HMI_TEAM_IS_WHITE);
    CHECK(g_bb.hmi_ui.status_led_on == 1U);
    CHECK(g_bb.hmi_ui.buzzer_mode == APP_BUZZER_SILENT);
    CHECK(bsp_hmi_get_state(&hs) == BSP_OK);
    CHECK(hs.buzzer_on == 0U); /* ARMED_RUN is silent */

    app_task_control_step(g_now);
    app_task_imu_odom_step(g_now);
    app_task_comm_tx_step(g_now);
    refresh();
    CHECK(g_bb.motion.control_active == 1U);
    CHECK(g_bb.motion.yaw_lock_active == 0U);
    CHECK(g_bb.motion.rpm_target[0] > 1.0f); /* slew-limited first tick */
    CHECK(all_motors_driving_positive() != 0);

    /* ---- closed-loop run for 300 ms with ideal virtual wheel speeds ---- */
    fake_can_tx_clear();
    g_hb_cnt = 1U;
    g_auto_hb = 1U;
    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    sim_update_from_motion();
    pump_until(300U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_now == 300U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.motion.control_active == 1U);
    CHECK(all_motors_driving_positive() != 0);
    CHECK(g_bb.encoder.rpm[0] > 66.0f);
    CHECK(g_bb.encoder.rpm[0] < 77.0f);
    CHECK(g_bb.odom.x_m > 0.025f);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_VALID) != 0U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_IMU_FUSED) != 0U);

    CHECK(fake_can_tx_count_id(PROTO_ID_FB_ODOM) > 0U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_MEAS_VEL) > 0U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_WHEEL_RPM) > 0U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_SAFETY) > 0U);

    CHECK(tx_find_latest(PROTO_ID_FB_ODOM, payload, &tick) != 0U);
    CHECK(proto_can_unpack_fb_odom(payload, PROTO_CAN_DLC, &od) == PROTO_OK);
    CHECK(od.x_mm > 25);
    CHECK((od.odom_flags & PROTO_ODOM_FLAG_VALID) != 0U);
    CHECK((od.odom_flags & PROTO_ODOM_FLAG_IMU_FUSED) != 0U);
    CHECK(abs_d((double)od.yaw_mrad) < 15.0);

    CHECK(tx_find_latest(PROTO_ID_FB_MEAS_VEL, payload, &tick) != 0U);
    CHECK(proto_can_unpack_fb_meas_vel(payload, PROTO_CAN_DLC, &mv) == PROTO_OK);
    CHECK(mv.vx_mm_s > 270);
    CHECK(mv.vx_mm_s < 325);
    CHECK(abs_d((double)mv.vy_mm_s) < 20.0);
    CHECK(abs_d((double)mv.wz_mrad_s) < 30.0);
#if (APP_IMU_BACKEND_ID == 1U)
    CHECK(mv.imu_gz_mrad_s > 112);
    CHECK(mv.imu_gz_mrad_s < 128);
#else
    CHECK(abs_d((double)mv.imu_gz_mrad_s) < 8.0);
#endif

    CHECK(tx_find_latest(PROTO_ID_FB_WHEEL_RPM, payload, &tick) != 0U);
    CHECK(proto_can_unpack_fb_wheel_rpm(payload, PROTO_CAN_DLC, &rpmfb) == PROTO_OK);
    for (i = 0U; i < 4U; i++) {
        int16_t v = (i == 0U) ? rpmfb.fl_rpm_x10 : (i == 1U) ? rpmfb.fr_rpm_x10 :
                     (i == 2U) ? rpmfb.rl_rpm_x10 : rpmfb.rr_rpm_x10;
        CHECK(v > 680);
        CHECK(v < 900);
    }

    CHECK(tx_find_latest(PROTO_ID_FB_SAFETY, payload, &tick) != 0U);
    CHECK(proto_can_unpack_fb_safety(payload, PROTO_CAN_DLC, &fb) == PROTO_OK);
    CHECK(fb.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(fb.fault_bits == 0U);
    CHECK(fb.stall_mask == 0U);
    CHECK(fb.vbat_mv > 11950U);
    CHECK(fb.vbat_mv < 12050U);
    CHECK((fb.hmi_bits & PROTO_HMI_TEAM_IS_WHITE) != 0U);
    CHECK(fb.uptime_100ms == 3U);
    CHECK(tick == 300U);

    /* Backup USART1 binary channel: a valid 0x102 frame reaches the same applier. */
    {
        proto_cmd_vision_trim_t vm;
        uint8_t up[PROTO_UART_MAX_FRAME_LEN];
        size_t ulen = 0U;
        vm.err_x_mm = 0;
        vm.err_y_mm = 0;
        vm.err_yaw_mrad = 0;
        vm.vis_mode = (uint8_t)PROTO_VIS_MODE_OFF;
        vm.seq = 0x77U;
        if ((proto_can_pack_cmd_vision_trim(&vm, payload) == PROTO_OK) &&
            (proto_uart_pack_raw(PROTO_ID_CMD_VISION_TRIM, (uint8_t)PROTO_CAN_DLC, payload,
                                 up, sizeof(up), &ulen) == PROTO_OK)) {
            fake_uart1_inject(up, (uint32_t)ulen);
            app_task_comm_rx_step(g_now);
            refresh();
            CHECK(g_bb.host.vision_trim.seq == 0x77U);
        } else {
            CHECK(0);
        }
    }
    group_end("T02 HMI keys/team, invalid frames, ARM + 0x201..0x204 telemetry");
}

/* ========================================================================== */
/* Group 03: vision trim, yaw-lock, absolute reset, odom reset                */
/* ========================================================================== */

static double wrap_pi_d(double a)
{
    while (a > 3.14159265358979323846) {
        a -= 6.28318530717958647692;
    }
    while (a <= -3.14159265358979323846) {
        a += 6.28318530717958647692;
    }
    return a;
}

static void test03_vision_and_yaw_lock(void)
{
    float x0;
    float y0;
    float yaw0;
    uint8_t i;

    group_begin("T03 0x102 REL/ABS, 0x103 YAW_LOCK/RESET_ODOM, odom corrections");

    /* ---- target yaw + max_pwm/accel from 0x103, YAW_LOCK from 0x101 flags ---- */
    host_send_103(300, 65U, 12U, 0U, 10U);
    host_send_101(300, 0, 0, (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_YAW_LOCK), 20U);
    app_task_comm_rx_step(g_now);
    pump_until(g_now + 120U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.host.have_yaw_param == 1U);
    CHECK(g_bb.host.yaw_param.max_pwm_pct == 65U);
    CHECK(g_bb.motion.yaw_lock_active == 1U);
    CHECK((g_bb.motion.active_ctrl_flags & PROTO_CTRL_YAW_LOCK) != 0U);
    CHECK_NEAR(g_bb.motion.target_yaw_rad, 0.300, 1e-4);
    CHECK_NEAR(g_bb.motion.max_pwm_pct, 65.0, 1e-3);
    CHECK_NEAR(g_bb.motion.accel_limit_m_s2, 1.2, 1e-4);
    CHECK(g_bb.motion.wz_eff_rad_s > 0.05f); /* positive heading error 0.3 rad -> steer CCW */
    CHECK(g_bb.motion.rpm_target[1] > g_bb.motion.rpm_target[0] + 5.0f);
    for (i = 0U; i < 4U; i++) {
        CHECK(g_bb.motion.pwm_out_pct[i] <= 65.001f);
        CHECK(g_bb.motion.pwm_out_pct[i] >= -65.001f);
    }

    /* ---- disable yaw lock, ramp speed to zero, hold still for trim checks ---- */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 21U);
    app_task_comm_rx_step(g_now);
    g_auto_cmd_vel_msg.vx_mm_s = 0;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 260U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.motion.yaw_lock_active == 0U);
    CHECK_NEAR(g_bb.motion.wz_eff_rad_s, 0.0, 0.02);
    for (i = 0U; i < 4U; i++) {
        CHECK(abs_d((double)g_bb.encoder.rpm[i]) < 1.0);
    }

    /* ---- 0x102 REL_ALIGN: x += 100 mm, y += -50 mm, yaw += 20 mrad ---- */
    x0 = g_bb.odom.x_m;
    y0 = g_bb.odom.y_m;
    yaw0 = g_bb.odom.yaw_rad;
    host_send_102(100, -50, 20, (uint8_t)PROTO_VIS_MODE_REL_ALIGN, 31U);
    app_task_comm_rx_step(g_now);
    pump_until(g_now + 5U);
    refresh();
    CHECK_NEAR(g_bb.odom.x_m - x0, 0.100, 0.002);
    CHECK_NEAR(g_bb.odom.y_m - y0, -0.050, 0.002);
    CHECK_NEAR(wrap_pi_d((double)g_bb.odom.yaw_rad - (double)yaw0), 0.020, 0.002);
    CHECK(g_bb.odom.vision_applied_count == 1U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_VALID) != 0U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_VIS_CORRECT) != 0U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_IMU_FUSED) != 0U);

    /* ---- 0x102 ABS_ODOM_RESET: pose becomes exactly (500, -300) mm, 250 mrad ---- */
    host_send_102(500, -300, 250, (uint8_t)PROTO_VIS_MODE_ABS_ODOM_RESET, 32U);
    app_task_comm_rx_step(g_now);
    pump_until(g_now + 5U);
    refresh();
    CHECK_NEAR(g_bb.odom.x_m, 0.500, 1e-3);
    CHECK_NEAR(g_bb.odom.y_m, -0.300, 1e-3);
    CHECK_NEAR(g_bb.odom.yaw_rad, 0.250, 2e-3);
    CHECK(g_bb.odom.vision_applied_count == 2U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_VIS_CORRECT) != 0U);

    /* ---- 0x103 RESET_ODOM: pose cleared, correction flags cleared ---- */
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_RESET_ODOM, 33U);
    app_task_comm_rx_step(g_now);
    pump_until(g_now + 5U);
    refresh();
    CHECK_NEAR(g_bb.odom.x_m, 0.0, 1e-4);
    CHECK_NEAR(g_bb.odom.y_m, 0.0, 1e-4);
    CHECK_NEAR(g_bb.odom.yaw_rad, 0.0, 2e-3);
    CHECK(g_bb.odom.reset_count == 1U);
    CHECK(g_bb.odom.vision_applied_count == 2U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_VALID) != 0U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_VIS_CORRECT) == 0U);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_IMU_FUSED) != 0U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN); /* odom events never alter FSM */

    /* Resume forward drive for heartbeat-timeout / stall / E-stop drills. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 34U);
    app_task_comm_rx_step(g_now);
    pump_until(g_now + 120U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);
    group_end("T03 0x102 REL/ABS, 0x103 YAW_LOCK/RESET_ODOM, odom corrections");
}

/* ========================================================================== */
/* Group 04: strict >300 ms heartbeat timeout                                 */
/* ========================================================================== */

static uint32_t g_last_hb_before_timeout;

static void test04_heartbeat_timeout(void)
{
    uint8_t payload[8];
    uint32_t last_hb;
    uint32_t t_trigger;
    uint32_t t_tx;
    proto_fb_safety_t fb;

    group_begin("T04 heartbeat: 300 ms OK, 301 ms -> HB_TIMEOUT + brake + immediate 0x204");

    g_auto_hb = 0U;
    /* Refresh 0x101 right before stopping all host traffic so link HB (300 ms)
     * and motion timeout (250 ms) start cleanly from the same reference tick. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 35U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    last_hb = g_bb.host.last_hb_ms;
    g_last_hb_before_timeout = last_hb;
    CHECK(g_bb.host.hb_seen == 1U);
    CHECK(g_now - last_hb <= 100U);

    /* Before motion timeout (<250 ms), robot stays ARMED_RUN and driving. */
    pump_until(last_hb + 240U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.motion.control_active == 1U);
    CHECK(all_motors_driving_positive() != 0);

    /* At +250..+300 ms: P0-1 motion timeout drops to SAFE_IDLE + BRAKE, while
     * link heartbeat <=300 ms still has NOT latched FAULT_HB_TIMEOUT. */
    pump_until(last_hb + 300U);
    refresh();
    CHECK(g_now == last_hb + 300U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* Evaluate at exactly +301 ms. */
    t_trigger = last_hb + 301U;
    set_now(t_trigger);
    fake_can_tx_clear();
    app_task_safety_step(t_trigger);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_HB_TIMEOUT);
    CHECK(g_bb.safety.stall_mask == 0U);
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(all_motors_braked() != 0); /* FSM brakes directly, before Task_Control runs */
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK(g_bb.host.cmd_base_vel.vy_mm_s == 0);
    CHECK(g_bb.host.cmd_base_vel.wz_mrad_s == 0);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.safety.hb_timeout_count == 1U);

    /* Event 0x204 must go out on the next 10 ms Comm_Tx opportunity, not the 50 ms slot. */
    CHECK(fake_can_tx_count() == 0U);
    app_task_comm_tx_step(t_trigger);
    refresh();
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_SAFETY) == 1U);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_ODOM) == 0U);
    CHECK(tx_find_latest(PROTO_ID_FB_SAFETY, payload, &t_tx) != 0U);
    CHECK(t_tx == t_trigger);
    CHECK(proto_can_unpack_fb_safety(payload, PROTO_CAN_DLC, &fb) == PROTO_OK);
    CHECK(fb.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(fb.fault_bits == (uint8_t)PROTO_FAULT_HB_TIMEOUT);
    CHECK(g_bb.diag.counter[APP_DIAG_TX_204_EVENT] > 0U);
    group_end("T04 heartbeat: 300 ms OK, 301 ms -> HB_TIMEOUT + brake + immediate 0x204");
}

/* ========================================================================== */
/* Group 05: strict CLEAR_FAULT recovery                                      */
/* ========================================================================== */

static void test05_clear_fault_recovery(void)
{
    uint32_t clear_before;

    group_begin("T05 latched fault: ENABLE alone ignored; fresh HB + CLEAR_FAULT -> SAFE_IDLE");

    clear_before = 0U;
    refresh();
    CHECK(g_bb.host.have_cmd_base_vel == 1U);

    /* Only a fresh 0x101 with ENABLE+velocity arrives: it is a heartbeat, but
     * cannot bypass the latched fault and cannot re-arm from the disarmed state. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 40U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_HB_TIMEOUT);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK(g_bb.host.last_hb_ms == g_now);
    CHECK(all_motors_braked() != 0);
    app_task_control_step(g_now); /* still idle: must stay braked */
    CHECK(all_motors_braked() != 0);

    /* Fresh heartbeat + CLEAR_FAULT clears the latch, forces ctrl_flags=0. */
    clear_before = g_bb.safety.fault_clear_count;
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 41U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.fault_clear_count == clear_before + 1U);
    CHECK(g_bb.safety.last_fault_bits == (uint8_t)PROTO_FAULT_HB_TIMEOUT);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK(all_motors_braked() != 0);

    /* Heartbeats alone (0x104 every 100 ms) must not re-arm: ctrl_flags was zeroed. */
    g_auto_hb = 1U;
    pump_until(g_now + 100U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(g_bb.host.hb_seen == 1U);
    CHECK(all_motors_braked() != 0);

    /* A fresh explicit enable handshake (pure ENABLE, zero demand) re-enters
     * ARMED_RUN; motion is only accepted in a later batch. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 42U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(all_motors_driving_positive() == 0);
    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 60U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);
    group_end("T05 latched fault: ENABLE alone ignored; fresh HB + CLEAR_FAULT -> SAFE_IDLE");
}

/* ========================================================================== */
/* Group 06: single-wheel stall -> STALL_PROTECT active brake + revoke + latch */
/* ========================================================================== */

static void test06_stall_protect(void)
{
    uint32_t t_event;
    uint8_t payload[8];
    proto_fb_safety_t fb;
    uint8_t i;
    int found;
    uint32_t t_transition;
    uint32_t t_stall_start;
    uint32_t k;
    uint32_t clear_before;

    group_begin("T06 single-wheel FR stall -> STALL_PROTECT active brake + revoke + latch + clear");

    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 100U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.motion.stall_mask == 0U);

    host_send_103(300, 100U, 12U, 0U, 70U);
    app_task_comm_rx_step(g_now);
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK_NEAR(g_bb.motion.max_pwm_pct, 100.0, 1e-3);

    fake_can_tx_clear();
    g_sim_override[1] = 1U; /* FR (index 1) mechanically blocked: measured rpm stays 0 */
    g_sim_rpm[1] = 0.0;
    t_stall_start = g_now;
    found = 0;
    t_transition = 0U;
    for (k = 0U; k < 400U; k++) {
        pump_one_ms();
        refresh();
        if (g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT) {
            found = 1;
            t_transition = g_now;
            break;
        }
    }
    if (found == 0) {
        printf("    [DEBUG] stall not reached: start=%u now=%u state=%u motion_stall=0x%02X latched=%u "
               "pwm=[%.2f %.2f %.2f %.2f] target=[%.2f %.2f %.2f %.2f] enc=[%.2f %.2f %.2f %.2f]\n",
               (unsigned)t_stall_start, (unsigned)g_now, (unsigned)g_bb.safety.fsm_state,
               (unsigned)g_bb.motion.stall_mask, (unsigned)g_bb.motion.stall_latched,
               (double)g_bb.motion.pwm_out_pct[0], (double)g_bb.motion.pwm_out_pct[1],
               (double)g_bb.motion.pwm_out_pct[2], (double)g_bb.motion.pwm_out_pct[3],
               (double)g_bb.motion.rpm_target[0], (double)g_bb.motion.rpm_target[1],
               (double)g_bb.motion.rpm_target[2], (double)g_bb.motion.rpm_target[3],
               (double)g_bb.encoder.rpm[0], (double)g_bb.encoder.rpm[1],
               (double)g_bb.encoder.rpm[2], (double)g_bb.encoder.rpm[3]);
    }
    CHECK(found == 1);
    CHECK((t_transition - t_stall_start) >= 120U); /* uncalibrated bench hold: 120 ms */
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_STALL_ANY);
    CHECK(g_bb.safety.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK(g_bb.safety.stall_protect_count == 1U);
    /* Confirmed stall = latched brake: zero target/PWM, all four AT8236 BRAKE, host auth revoked. */
    for (i = 0U; i < 4U; i++) {
        bsp_motor_state_t ms;
        CHECK(bsp_motor_get_state(i, &ms) == BSP_OK);
        CHECK(ms.mode == (uint8_t)BSP_MOTOR_MODE_BRAKE);
        CHECK(ms.duty_cmd == 0.0f);
        CHECK(g_bb.motion.pwm_out_pct[i] == 0.0f);
        CHECK(g_bb.motion.pwm_duty[i] == 0.0f);
        CHECK(g_bb.motion.rpm_target[i] == 0.0f);
    }
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(g_bb.motion.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK(g_bb.motion.stall_latched == 1U);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK(g_bb.host.stop_latched == 1U);
    CHECK(g_bb.host.stall_latched_mask == (uint8_t)PROTO_STALL_FR);
    CHECK(abs_d((double)g_bb.encoder.rpm[1]) < 1.0);
    CHECK(fake_can_tx_count_id(PROTO_ID_FB_SAFETY) >= 1U);
    CHECK(tx_first_tick_204((uint8_t)PROTO_FSM_STALL_PROTECT, (uint8_t)PROTO_FAULT_STALL_ANY, &t_event) == 1);
    CHECK(t_event >= t_transition);
    CHECK(t_event <= t_transition + 10U); /* immediate event frame, not the 50 ms periodic wait */
    CHECK(tx_find_latest(PROTO_ID_FB_SAFETY, payload, NULL) != 0U);
    CHECK(proto_can_unpack_fb_safety(payload, PROTO_CAN_DLC, &fb) == PROTO_OK);
    CHECK(fb.fsm_state == PROTO_FSM_STALL_PROTECT);
    CHECK(fb.fault_bits == (uint8_t)PROTO_FAULT_STALL_ANY);
    CHECK(fb.stall_mask == (uint8_t)PROTO_STALL_FR);

    /* Release the wheel while the old ENABLE+velocity stream keeps flowing:
     * strict policy must stay latched, braked and zero-output (no auto-resume). */
    g_sim_override[1] = 0U;
    pump_until(g_now + 150U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_STALL_ANY);
    CHECK(g_bb.safety.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(all_motors_braked() != 0);
    CHECK(all_motors_driving_positive() == 0);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(g_bb.motion.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    for (i = 0U; i < 4U; i++) {
        CHECK(g_bb.motion.pwm_out_pct[i] == 0.0f);
    }

    /* Explicit CLEAR_FAULT (fresh heartbeat) clears the latched stall fault and
     * forces flags=0; it does not enable motion. */
    clear_before = g_bb.safety.fault_clear_count;
    host_send_103(300, 100U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 71U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.fault_clear_count == clear_before + 1U);
    CHECK((g_bb.safety.last_fault_bits & PROTO_FAULT_STALL_ANY) != 0U);
    CHECK(g_bb.safety.stall_mask == 0U);
    CHECK(g_bb.motion.stall_mask == 0U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(all_motors_braked() != 0);

    /* Replay of the old motion command cannot re-arm. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 72U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* Fresh explicit enable handshake, then next-batch motion resumes normally. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 73U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(all_motors_driving_positive() == 0);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 74U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    pump_until(g_now + 120U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.motion.control_active == 1U);
    CHECK(g_bb.motion.stall_mask == 0U);
    CHECK(g_bb.motion.stall_latched == 0U);
    CHECK(all_motors_driving_positive() != 0);
    CHECK(g_bb.encoder.rpm[1] > 20.0f);
    group_end("T06 single-wheel FR stall -> STALL_PROTECT active brake + revoke + latch + clear");
}

/* ========================================================================== */
/* Group 07: hardware PE0 E-stop, software E-stop, 3S undervoltage hysteresis */
/* ========================================================================== */

static void test07_estop_and_undervoltage(void)
{
    uint32_t t_pull;
    uint32_t t_estop;
    uint32_t t_event;
    uint32_t rej_before;
    uint32_t clear_before;
    uint32_t k;
    int found;
    bsp_hmi_state_t hs;
    proto_fb_safety_t fb;
    uint8_t payload[8];
    uint32_t t_uv;

    group_begin("T07 hw PE0 / sw SOFT_ESTOP / 3S undervoltage: brake, latch, hysteresis, clear");

    /* ------------------------- (a) hardware PE0 ------------------------- */
    /* Clean re-arm after the stall drill so the controller integrators restart
     * from the reset state before testing an emergency stop from full drive. */
    host_send_101(0, 0, 0, 0U, 62U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    pump_until(g_now + 30U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    /* Explicit enable handshake (zero demand), then next-batch motion stream. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 63U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 240U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);
    fake_can_tx_clear();
    t_pull = g_now;
    bsp_stub_gpioe.IDR |= (uint32_t)GPIO_PIN_0; /* NC contact opens / wire breaks = high */
    found = 0;
    t_estop = 0U;
    for (k = 0U; k < 100U; k++) {
        pump_one_ms();
        refresh();
        if (g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT) {
            found = 1;
            t_estop = g_now;
            break;
        }
    }
    CHECK(found == 1);
    CHECK((t_estop - t_pull) <= 30U); /* 3-sample 10 ms HMI debounce: 20..30 ms */
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_ESTOP);
    CHECK(g_bb.safety.hw_estop_active == 1U);
    CHECK(g_bb.safety.estop_active == 1U);
    CHECK(g_bb.safety.estop_count == 1U);
    CHECK(all_motors_braked() != 0);
    CHECK(tx_first_tick_204((uint8_t)PROTO_FSM_ESTOP_FAULT, (uint8_t)PROTO_FAULT_ESTOP, &t_event) == 1);
    CHECK(t_event <= t_estop + 10U);

    /* E-stop long continuous alarm requested. */
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi_ui.buzzer_mode == APP_BUZZER_ESTOP_LONG);
    CHECK(bsp_hmi_get_state(&hs) == BSP_OK);
    CHECK(hs.buzzer_on == 1U);

    /* CLEAR_FAULT while PE0 is still active must be rejected. */
    rej_before = g_bb.safety.clear_rejected_count;
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 50U);
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 51U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_ESTOP);
    CHECK(g_bb.safety.clear_rejected_count == rej_before + 1U);
    CHECK(all_motors_braked() != 0);

    /* Release PE0; debounce clears source, latch remains until explicit clear. */
    bsp_stub_gpioe.IDR &= ~(uint32_t)GPIO_PIN_0;
    pump_until(g_now + 50U);
    refresh();
    CHECK(g_bb.safety.hw_estop_active == 0U);
    CHECK(g_bb.hmi.estop_active == 0U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT); /* still latched */
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_ESTOP);
    CHECK(all_motors_braked() != 0);
    /* continuous alarm stayed on while latched */
    CHECK(bsp_hmi_get_state(&hs) == BSP_OK);
    CHECK(hs.buzzer_on == 1U);

    clear_before = g_bb.safety.fault_clear_count;
    host_send_104((uint8_t)PROTO_TEAM_COLOR_WHITE, ++g_hb_cnt, (uint8_t)PROTO_HOST_STATE_IDLE, 80U);
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 52U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.fault_clear_count == clear_before + 1U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(all_motors_braked() != 0);
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi_ui.buzzer_mode == APP_BUZZER_SILENT);
    CHECK(bsp_hmi_get_state(&hs) == BSP_OK);
    CHECK(hs.buzzer_on == 0U);

    /* ------------------------- (b) software SOFT_ESTOP ------------------ */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 53U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 80U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    host_send_101(300, 0, 0, (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_SOFT_ESTOP), 54U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_ESTOP);
    CHECK(g_bb.safety.sw_estop_active == 1U);
    CHECK(g_bb.safety.hw_estop_active == 0U);
    CHECK(g_bb.safety.estop_active == 1U);
    CHECK(all_motors_braked() != 0);

    /* CLEAR while latest ctrl_flags still has SOFT_ESTOP must be rejected. */
    rej_before = g_bb.safety.clear_rejected_count;
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 55U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_ESTOP);
    CHECK(g_bb.safety.clear_rejected_count == rej_before + 1U);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_SOFT_ESTOP) != 0U);

    /* Revoke request first (SOFT_ESTOP=0 frame): still latched, no automatic reset. */
    host_send_101(0, 0, 0, 0U, 56U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.sw_estop_active == 0U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK(g_bb.safety.fault_bits == (uint8_t)PROTO_FAULT_ESTOP);
    CHECK(all_motors_braked() != 0);

    /* Now a fresh heartbeat + CLEAR is accepted -> SAFE_IDLE, flags zeroed. */
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 57U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 58U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 80U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    /* ------------------------- (c) 3S undervoltage + hysteresis --------- */
    inject_battery_mv(10400U); /* < 10.5 V trip */
    fake_can_tx_clear();
    t_uv = g_now;
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.power.low_voltage == 1U);
    CHECK(g_bb.power.vbat_mv < 10500U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_LOW_VOLT) != 0U);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) == 0U);
    CHECK(all_motors_braked() != 0);
    CHECK(g_bb.safety.low_voltage_count == 1U);
    app_task_comm_tx_step(g_now);
    refresh();
    CHECK(tx_first_tick_204((uint8_t)PROTO_FSM_ESTOP_FAULT, (uint8_t)PROTO_FAULT_LOW_VOLT, &t_event) == 1);
    CHECK(t_event == t_uv);
    CHECK(tx_find_latest(PROTO_ID_FB_SAFETY, payload, NULL) != 0U);
    CHECK(proto_can_unpack_fb_safety(payload, PROTO_CAN_DLC, &fb) == PROTO_OK);
    CHECK(fb.vbat_mv < 10500U);
    CHECK((fb.fault_bits & PROTO_FAULT_LOW_VOLT) != 0U);

    /* Undervoltage slow beep rhythm: 120 ms chirp starts immediately, mode LOW_VOLT_SLOW. */
    app_task_logic_fsm_step(g_now);
    refresh();
    CHECK(g_bb.hmi_ui.buzzer_mode == APP_BUZZER_LOW_VOLT_SLOW);
    CHECK(bsp_hmi_get_state(&hs) == BSP_OK);
    CHECK(hs.buzzer_on == 1U);

    /* 10.65 V lies inside the hysteresis band: low_voltage stays set, clear cannot work. */
    inject_battery_mv(10650U);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.power.vbat_mv > 10500U);
    CHECK(g_bb.power.vbat_mv < 10800U);
    CHECK(g_bb.power.low_voltage == 1U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    host_send_104((uint8_t)PROTO_TEAM_COLOR_WHITE, ++g_hb_cnt, (uint8_t)PROTO_HOST_STATE_FAULT, 70U);
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 59U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_LOW_VOLT) != 0U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U); /* accepted clear still forces ctrl_flags=0 */
    CHECK(all_motors_braked() != 0);

    /* 10.9 V > 10.8 V release: BSP hysteresis clears, but latched fault needs explicit CLEAR. */
    inject_battery_mv(10900U);
    pump_until(g_now + 30U);
    refresh();
    CHECK(g_bb.power.vbat_mv > 10800U);
    CHECK(g_bb.power.low_voltage == 0U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT); /* not auto-cleared */
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_LOW_VOLT) != 0U);
    clear_before = g_bb.safety.fault_clear_count;
    host_send_104((uint8_t)PROTO_TEAM_COLOR_WHITE, ++g_hb_cnt, (uint8_t)PROTO_HOST_STATE_IDLE, 69U);
    host_send_103(300, 65U, 12U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 60U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.fault_clear_count == clear_before + 1U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(all_motors_braked() != 0);

    /* Restore nominal pack and arming for the final group. */
    inject_battery_mv(12000U);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 61U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 300U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.power.low_voltage == 0U);
    CHECK(all_motors_driving_positive() != 0);
    group_end("T07 hw PE0 / sw SOFT_ESTOP / 3S undervoltage: brake, latch, hysteresis, clear");
}

/* ========================================================================== */
/* Group 08: VOFA+ JustFloat on USART3 (+ SPI2/Mahony in the SPI2 build)       */
/* ========================================================================== */

#if (APP_IMU_BACKEND_ID == 1U)
static void test08_vofa(void)
{
    float ch[10];
    uint8_t expected[44];
    size_t exp_len = 0U;
    const fake_uart3_frame_t *fr;
    uint8_t i;

    group_begin("T08 VOFA+ JustFloat: 10 channels, little-endian float payload + 00 00 80 7F tail");
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    refresh();
    CHECK(g_bb.power.vbat_mv > 11950U);
    CHECK(g_bb.motion.rpm_target[0] > 60.0f);
    CHECK(g_bb.encoder.rpm[0] > 60.0f);

    fake_uart3_clear();
    app_task_hmi_debug_step(g_now);
    fake_uart3_complete();
    CHECK(fake_uart3_frame_count() == 1U);
    fr = fake_uart3_frame_get(0U);
    CHECK(fr != NULL);
    if (fr != NULL) {
        CHECK(fr->len == 44U);
        CHECK(fr->data[40] == 0x00U);
        CHECK(fr->data[41] == 0x00U);
        CHECK(fr->data[42] == 0x80U);
        CHECK(fr->data[43] == 0x7FU);
        for (i = 0U; i < 4U; i++) {
            ch[i] = g_bb.motion.rpm_target[i];
            ch[4U + i] = g_bb.encoder.rpm[i];
        }
        ch[8] = g_bb.odom.yaw_rad * 57.29577951308232f;
        ch[9] = (float)g_bb.power.vbat_mv * 0.001f;
        CHECK(proto_vofa_pack(ch, 10U, expected, sizeof(expected), &exp_len) == PROTO_OK);
        CHECK(exp_len == 44U);
        CHECK(memcmp(fr->data, expected, 44U) == 0);
        {
            float decoded[10];
            memcpy(decoded, fr->data, 40U);
            CHECK_NEAR(decoded[0], g_bb.motion.rpm_target[0], 1e-4);
            CHECK_NEAR(decoded[4], g_bb.encoder.rpm[0], 1e-4);
            CHECK_NEAR(decoded[9], 12.0, 0.1);
            CHECK_NEAR(decoded[8], (float)(g_bb.odom.yaw_rad * 57.29577951308232), 1e-3);
        }
    }
    CHECK(g_bb.diag.counter[APP_DIAG_VOFA_TX_OK] > 0U);

    /* D2 heartbeat LED on PA1 (active low): off 0..249 ms, on 250..499 ms, off 500.. */
    app_task_hmi_debug_step(0U);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_1) != 0U); /* high = off */
    app_task_hmi_debug_step(249U);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_1) != 0U);
    app_task_hmi_debug_step(250U);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_1) == 0U); /* low = lit */
    app_task_hmi_debug_step(499U);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_1) == 0U);
    app_task_hmi_debug_step(500U);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_1) != 0U);
    fake_uart3_complete();
    group_end("T08 VOFA+ JustFloat: 10 channels, little-endian float payload + 00 00 80 7F tail");
}
#else
static void test08_spi2_mahony_vofa(void)
{
    float yaw_before;
    float yaw_rate_before;
    float raw_gz_before;
    float yaw_after;
    float yaw_rate_after;
    uint32_t bursts_before;
    uint8_t payload[8];
    proto_fb_meas_vel_t mv;
    proto_fb_odom_t od;
    float ch[10];
    uint8_t expected[44];
    size_t exp_len = 0U;
    const fake_uart3_frame_t *fr;
    uint8_t i;

    group_begin("T08 SPI2 ICM-42688 + Mahony bias/fusion + telemetry + VOFA+ JustFloat");

    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(fake_icm_burst_count() >= 16U);
    CHECK(fake_icm_blocking_count() >= 4U); /* WHO_AM_I + register config/readback */
    CHECK(g_bb.imu.backend == 2U);
    CHECK(g_bb.imu.valid == 1U);
    CHECK(g_bb.imu.mahony_active == 1U);
    CHECK(g_bb.imu.fused_valid == 1U);
    CHECK(g_bb.imu.sample_count >= 16U);
    CHECK(g_bb.imu.sample_count == fake_icm_burst_count());
    CHECK(g_bb.diag.counter[APP_DIAG_IMU_SAMPLE] >= 1U);
    CHECK(g_bb.diag.counter[APP_DIAG_IMU_SAMPLE] == g_bb.imu.sample_count - 16U);
    /* Boot calibration removed the stationary +0.0202 rad/s gyro bias. */
    CHECK(g_bb.imu.raw_gz_rad_s > 0.019f);
    CHECK(g_bb.imu.raw_gz_rad_s < 0.0215f);
    CHECK(abs_d((double)g_bb.imu.yaw_rate_rad_s) < 0.001);
    CHECK(abs_d((double)g_bb.imu.yaw_rad) < 0.002);

    yaw_before = g_bb.imu.yaw_rad;
    yaw_rate_before = g_bb.imu.yaw_rate_rad_s;
    raw_gz_before = g_bb.imu.raw_gz_rad_s;
    bursts_before = fake_icm_burst_count();
    (void)yaw_rate_before;
    (void)raw_gz_before;

    /* Inject real rotation: +235 LSB on top of the 19 LSB bias => ~0.2501 rad/s. */
    g_icm_motion_gz_raw = 235;
    pump_until(g_now + 200U); /* 40 task ticks at 5 ms */
    refresh();
    yaw_after = g_bb.imu.yaw_rad;
    yaw_rate_after = g_bb.imu.yaw_rate_rad_s;
    CHECK(fake_icm_burst_count() >= bursts_before + 40U);
    CHECK(g_bb.imu.sample_count == fake_icm_burst_count());
    CHECK_NEAR(yaw_rate_after, 0.2501, 0.012);
    CHECK_NEAR(yaw_after - yaw_before, 0.2501 * 0.200, 0.008);
    CHECK(abs_d((double)g_bb.imu.raw_gz_rad_s - 0.270) < 0.004);
    CHECK(g_bb.odom.imu_yaw_valid == 1U);
    CHECK(g_bb.odom.imu_gz_valid == 1U);
    CHECK_NEAR(g_bb.odom.yaw_rad, yaw_after, 0.002);
    CHECK((g_bb.odom.odom_flags & PROTO_ODOM_FLAG_IMU_FUSED) != 0U);
    CHECK(abs_d((double)g_bb.imu.gz - yaw_rate_after) < 0.002);

    /* Fused outputs reach 0x202 imu_gz and 0x201 yaw. */
    CHECK(tx_find_latest(PROTO_ID_FB_MEAS_VEL, payload, NULL) != 0U);
    CHECK(proto_can_unpack_fb_meas_vel(payload, PROTO_CAN_DLC, &mv) == PROTO_OK);
    CHECK(mv.imu_gz_mrad_s > 240);
    CHECK(mv.imu_gz_mrad_s < 262);
    CHECK(tx_find_latest(PROTO_ID_FB_ODOM, payload, NULL) != 0U);
    CHECK(proto_can_unpack_fb_odom(payload, PROTO_CAN_DLC, &od) == PROTO_OK);
    CHECK_NEAR((double)od.yaw_mrad, (double)yaw_after * 1000.0, 4.0);

    /* Freeze rotation at the bias level again: yaw_rate returns to ~0, yaw holds. */
    g_icm_motion_gz_raw = 0;
    pump_until(g_now + 20U);
    refresh();
    CHECK(abs_d((double)g_bb.imu.yaw_rate_rad_s) < 0.003);
    CHECK_NEAR(g_bb.imu.yaw_rad, yaw_after, 0.002);

    /* VOFA+ JustFloat frame uses final fused odometry heading (deg) and 12 V pack. */
    fake_uart3_clear();
    app_task_hmi_debug_step(g_now);
    fake_uart3_complete();
    CHECK(fake_uart3_frame_count() == 1U);
    fr = fake_uart3_frame_get(0U);
    CHECK(fr != NULL);
    if (fr != NULL) {
        CHECK(fr->len == 44U);
        CHECK(fr->data[40] == 0x00U);
        CHECK(fr->data[41] == 0x00U);
        CHECK(fr->data[42] == 0x80U);
        CHECK(fr->data[43] == 0x7FU);
        for (i = 0U; i < 4U; i++) {
            ch[i] = g_bb.motion.rpm_target[i];
            ch[4U + i] = g_bb.encoder.rpm[i];
        }
        ch[8] = g_bb.odom.yaw_rad * 57.29577951308232f;
        ch[9] = (float)g_bb.power.vbat_mv * 0.001f;
        CHECK(proto_vofa_pack(ch, 10U, expected, sizeof(expected), &exp_len) == PROTO_OK);
        CHECK(exp_len == 44U);
        CHECK(memcmp(fr->data, expected, 44U) == 0);
        {
            float decoded[10];
            memcpy(decoded, fr->data, 40U);
            CHECK_NEAR(decoded[8], (float)(g_bb.odom.yaw_rad * 57.29577951308232), 1e-3);
            CHECK_NEAR(decoded[9], 12.0, 0.1);
            CHECK_NEAR(decoded[0], g_bb.motion.rpm_target[0], 1e-4);
            CHECK_NEAR(decoded[4], g_bb.encoder.rpm[0], 1e-4);
        }
    }
    CHECK(g_bb.diag.counter[APP_DIAG_VOFA_TX_OK] > 0U);

    /* D2 heartbeat LED on PA1 (active low). */
    app_task_hmi_debug_step(250U);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_1) == 0U);
    app_task_hmi_debug_step(500U);
    CHECK((bsp_stub_gpioa.ODR & (uint32_t)GPIO_PIN_1) != 0U);
    fake_uart3_complete();
    group_end("T08 SPI2 ICM-42688 + Mahony bias/fusion + telemetry + VOFA+ JustFloat");
}
#endif

/* ========================================================================== */
/* T09: Zero-printf DWT cycle profiler, watchpoint (0x6 write), crash blackbox*/
/* ========================================================================== */

static void test09_dwt_diag(void)
{
    bsp_dwt_prof_slot_t slots[BSP_DWT_SLOT_COUNT];
    bsp_dwt_blackbox_t bb;
    uint32_t watched_word = 0x11223344UL;
    uint32_t fake_frame[8];
    char csv[512];
    char line[160];
    size_t csv_len;
    size_t line_len;
    uint32_t t0;

    group_begin("T09 DWT cycle profiler, 0x6 write watchpoint & crash blackbox");

    /* Prior tasks in T01..T08 must have automatically populated DWT slots. */
    App_GetDwtProfile(slots);
    CHECK(slots[BSP_DWT_SLOT_CONTROL].call_count > 0U);
    CHECK(slots[BSP_DWT_SLOT_SAFETY].call_count > 0U);

    /* Profiling: reset, simulate 1680 cycles (10.0 us @ 168 MHz) on Control. */
    bsp_dwt_init();
    CHECK((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U);
    CHECK((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U);
    bsp_dwt_prof_reset();
    t0 = bsp_dwt_begin();
    DWT->CYCCNT += 1680U;
    bsp_dwt_end(BSP_DWT_SLOT_CONTROL, t0);
    App_GetDwtProfile(slots);
    CHECK(slots[BSP_DWT_SLOT_CONTROL].call_count == 1U);
    CHECK(slots[BSP_DWT_SLOT_CONTROL].max_cycles == 1680U);
    CHECK_NEAR(slots[BSP_DWT_SLOT_CONTROL].max_us, 10.0, 0.05);
    CHECK(slots[BSP_DWT_SLOT_CONTROL].overrun_count == 0U);

    /* Budget overrun check: set 5 us budget and feed 1680 cycles (10 us). */
    CHECK(bsp_dwt_prof_set_budget(BSP_DWT_SLOT_CONTROL, 5.0f) == BSP_OK);
    t0 = bsp_dwt_begin();
    DWT->CYCCNT += 1680U;
    bsp_dwt_end(BSP_DWT_SLOT_CONTROL, t0);
    CHECK(bsp_dwt_prof_get(BSP_DWT_SLOT_CONTROL, &slots[BSP_DWT_SLOT_CONTROL]) == BSP_OK);
    CHECK(slots[BSP_DWT_SLOT_CONTROL].overrun_count == 1U);
    csv_len = bsp_dwt_format_prof_csv(csv, sizeof(csv));
    CHECK(csv_len > 30U);
    CHECK(strstr(csv, "Control,2,10.0,10.0,10.0,5.0,1") != NULL);

    /* Watchpoint: verify write mode uses 0x6 (NOT 0x5 read!) and MASK0=2 for 4B. */
    CHECK(bsp_dwt_watch_set(0U, &watched_word, 4U, BSP_DWT_WATCH_WRITE) == BSP_OK);
    CHECK((CoreDebug->DEMCR & CoreDebug_DEMCR_MON_EN_Msk) != 0U);
    CHECK(DWT->COMP0 == (uint32_t)(uintptr_t)&watched_word);
    CHECK(DWT->MASK0 == 2U);
    CHECK((DWT->FUNCTION0 & DWT_FUNCTION_FUNCTION_Msk) == 0x6U);
    /* Reject unaligned 4-byte watchpoint or non-power-of-two size. */
    CHECK(bsp_dwt_watch_set(0U, ((const uint8_t *)&watched_word) + 1, 4U, BSP_DWT_WATCH_WRITE) == BSP_ERR_CONFIG);
    CHECK(bsp_dwt_watch_set(0U, &watched_word, 3U, BSP_DWT_WATCH_WRITE) == BSP_ERR_PARAM);

    /* Crash blackbox in DebugMon: simulate matched comp0 + stacked PSP PC/LR. */
    DWT->FUNCTION0 |= DWT_FUNCTION_MATCHED_Msk;
    SCB->DFSR = SCB_DFSR_DWTTRAP_Msk;
    memset(fake_frame, 0, sizeof(fake_frame));
    fake_frame[5] = 0x08001235UL; /* LR */
    fake_frame[6] = 0x08004568UL; /* PC */
    fake_frame[7] = 0x21000000UL; /* xPSR */
    bsp_dwt_debugmon_handle_frame(fake_frame, 0x20004000UL);
    /* Comparator0 must be disarmed after trap, and blackbox must verify valid. */
    CHECK((DWT->FUNCTION0 & DWT_FUNCTION_FUNCTION_Msk) == 0U);
    CHECK(bsp_dwt_blackbox_read(&bb) == 1U);
    CHECK(bb.magic == BSP_DWT_BLACKBOX_MAGIC);
    CHECK(bb.matched_mask == 0x1U);
    CHECK(bb.fault_pc == 0x08004568UL);
    CHECK(bb.fault_lr == 0x08001235UL);
    CHECK(bb.motor_braked == 1U);
    line_len = bsp_dwt_format_blackbox(&bb, line, sizeof(line));
    CHECK(line_len > 20U);
    CHECK(strstr(line, "pc=0x08004568") != NULL);

    /* Warm reboot simulation: App_Init snapshots surviving blackbox before tasks start. */
    setup_peripherals();
    CHECK(App_Init(&g_handles) == APP_OK);
    memset(&bb, 0, sizeof(bb));
    CHECK(App_GetLastCrashBlackbox(&bb) == 1U);
    CHECK(bb.fault_pc == 0x08004568UL);

    /* Corrupt checksum -> blackbox reader must reject garbage. */
    g_dwt_blackbox.fault_pc ^= 0x1U;
    CHECK(bsp_dwt_blackbox_read(&bb) == 0U);
    bsp_dwt_blackbox_clear();
    CHECK(bsp_dwt_blackbox_read(&bb) == 0U);

    group_end("T09 DWT cycle profiler, 0x6 write watchpoint & crash blackbox");
}

/* ========================================================================== */
/* T10: P0-1 / P0-2 / P0-3 / EXTRA-COAST / brake_gen safety regressions       */
/* ========================================================================== */

static void test10_safety_hardening_regressions(void)
{
    uint32_t t0;
    uint32_t k;
    int found;
    bsp_motor_state_t ms;
    uint8_t i;

    group_begin("T10 P0-1(0x104 no keepalive) / P0-2(batch ESTOP) / P0-3(PUSH stall) / EXTRA-COAST");

    setup_peripherals();
    sim_wheels_reset();
    set_now(0U);
    g_auto_hb = 0U;
    g_auto_cmd_vel = 0U;
    g_hb_cnt = 0U;
    CHECK(App_Init(&g_handles) == APP_OK);
    inject_battery_mv(12000U);
    app_task_safety_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);

    /* --- (a) P0-1: 0x104 every 100 ms MUST NOT keep an old 0x101 alive --- */
    host_send_103(0, 100U, 18U, 0U, 1U);
    /* Boot is disarmed: fresh pure-ENABLE handshake, then next-batch motion. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 2U);
    app_task_comm_rx_step(0U);
    app_task_safety_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 3U);
    app_task_comm_rx_step(0U);
    app_task_safety_step(0U);
    app_task_control_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    g_auto_hb = 1U;
    pump_until(800U);
    refresh();
    CHECK(g_bb.host.last_hb_ms == 800U);                  /* 0x104 link still alive */
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);  /* motion expired -> SAFE_IDLE */
    CHECK(g_bb.safety.fault_bits == 0U);                  /* bit1 NOT fabricated */
    CHECK(g_bb.safety.cmd_vel_timeout_count >= 1U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);
    g_auto_hb = 0U;

    /* --- (b) P0-2: same-batch [SOFT_ESTOP, ENABLE] and [STOP, ENABLE] --- */
    /* After the motion timeout the host is disarmed: pure-ENABLE handshake first. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 10U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 11U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    /* Same batch: SOFT_ESTOP followed by ENABLE=1 */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_SOFT_ESTOP, 12U);
    host_send_101(350, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 13U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) != 0U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* Recover cleanly from SOFT_ESTOP */
    host_send_101(0, 0, 0, 0U, 14U); /* fresh canonical revoke, later batch */
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT); /* fault still latched until CLEAR */
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 15U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 16U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);

    /* Same batch: normal STOP (ENABLE=0) followed by ENABLE=1 */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 17U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    host_send_101(0, 0, 0, 0U, 18U);
    host_send_101(350, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 19U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* --- (c) EXTRA-COAST: STOP on odd 5 ms tick before Safety -> immediate BRAKE --- */
    /* STOP latched: fresh pure-ENABLE handshake, then next-batch motion. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 20U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 21U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    pump_until(g_now + 20U);
    refresh();
    CHECK(all_motors_driving_positive() != 0);

    set_now(g_now + 5U); /* odd 5 ms tick: CommRx + Control run WITHOUT Safety */
    host_send_101(0, 0, 0, 0U, 22U);
    app_task_comm_rx_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(bsp_motor_get_state(0U, &ms) == BSP_OK);
    CHECK(ms.mode == (uint8_t)BSP_MOTOR_MODE_BRAKE); /* NOT COAST(0)! */
    CHECK(all_motors_braked() != 0);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);

    /* --- (d) P0-3: PUSH 45% and max_pwm=65% adaptive stall reachability --- */
    set_now(g_now + 5U);
    app_task_safety_step(g_now);
    host_send_103(0, 100U, 18U, 0U, 30U);
    /* Arming handshake must be exactly ENABLE, zero speeds; PUSH mode applies
     * on the later motion batch, not on the zero-demand arming frame. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 31U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    host_send_101(1000, 0, 0, (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_PUSH_TORQUE_LIM), 32U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    g_sim_override[1] = 1U;
    g_sim_rpm[1] = 0.0;
    g_auto_cmd_vel_msg.vx_mm_s = 1000;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_PUSH_TORQUE_LIM);
    g_auto_cmd_vel = 1U;
    t0 = g_now;
    found = 0;
    for (k = 0U; k < 500U; k++) {
        pump_one_ms();
        refresh();
        if (g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT) {
            found = 1;
            break;
        }
    }
    g_auto_cmd_vel = 0U;
    CHECK(found == 1);
    CHECK((g_now - t0) >= 120U);
    CHECK(g_bb.safety.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_STALL_ANY) != 0U);
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(all_motors_braked() != 0);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(g_bb.motion.stall_latched == 1U);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    for (i = 0U; i < 4U; i++) {
        CHECK(g_bb.motion.pwm_out_pct[i] == 0.0f);
    }

    /* Explicit recovery: CLEAR_FAULT, pure-ENABLE handshake, new ceiling 65 %, new motion. */
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 33U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(all_motors_braked() != 0);
    g_sim_override[1] = 0U;
    g_sim_rpm[1] = 0.0;
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 34U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);

    /* Also verify non-PUSH max_pwm_pct=65% reaches stall (and brakes) */
    host_send_103(0, 65U, 18U, 0U, 35U);
    host_send_101(1000, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 36U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    g_sim_override[1] = 1U;
    g_sim_rpm[1] = 0.0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    found = 0;
    for (k = 0U; k < 500U; k++) {
        pump_one_ms();
        refresh();
        if (g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT) {
            found = 1;
            break;
        }
    }
    g_auto_cmd_vel = 0U;
    g_sim_override[1] = 0U;
    CHECK(found == 1);
    CHECK(g_bb.safety.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_STALL_ANY) != 0U);
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(all_motors_braked() != 0);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(g_bb.motion.pwm_out_pct[1] == 0.0f);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);

    group_end("T10 P0-1(0x104 no keepalive) / P0-2(batch ESTOP) / P0-3(PUSH stall) / EXTRA-COAST");
}

/* ========================================================================== */
/* T11: CAN filter contract + realistic Bus-Off recovery state transitions     */
/* ========================================================================== */

static void test11_can_filter_and_busoff_recovery(void)
{
    CAN_FilterTypeDef flt;
    uint32_t failures_before;

    group_begin("T11 CAN hardware filter contract & Bus-Off recovery/re-arm");

    setup_peripherals();
    sim_wheels_reset();
    set_now(0U);
    g_auto_hb = 0U;
    g_auto_cmd_vel = 0U;
    g_hb_cnt = 0U;
    CHECK(App_Init(&g_handles) == APP_OK);

    /* Register-level contract for 32-bit mask mode:
     * FilterIdHigh = STID<<5, FilterMaskIdHigh = 0x7F0<<5;
     * IDE(bit2)/RTR(bit1) live in the LOW halfword (CAN_RI0R layout). */
    memset(&flt, 0, sizeof(flt));
    CHECK(fake_can_get_last_filter(&flt) == 1U);
    CHECK(flt.FilterBank == BSP_CAN_FILTER_BANK);
    CHECK(flt.FilterMode == CAN_FILTERMODE_IDMASK);
    CHECK(flt.FilterScale == CAN_FILTERSCALE_32BIT);
    CHECK(flt.FilterIdHigh == 0x2000U);
    CHECK(flt.FilterMaskIdHigh == 0xFE00U);
    CHECK(flt.FilterIdLow == 0x0000U);
    CHECK(flt.FilterMaskIdLow == 0x0006U);

    inject_battery_mv(12000U);
    app_task_safety_step(0U);
    host_send_103(0, 100U, 18U, 0U, 1U);
    /* Boot is disarmed: pure-ENABLE handshake first, then next-batch motion. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 2U);
    app_task_comm_rx_step(0U);
    app_task_safety_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 4U);
    app_task_comm_rx_step(0U);
    app_task_safety_step(0U);
    app_task_control_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    /* Bus-Off while driving: latch CAN_ERR, brake immediately, retry limited. */
    fake_can_set_busoff(1U);
    app_task_safety_step(0U);
    app_task_control_step(0U); /* publish inactive snapshot on the next control tick */
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_CAN_ERR) != 0U);
    CHECK(g_bb.health.can_busoff_events == 1U);
    CHECK(g_bb.health.can_bus_off == 1U);
    CHECK(g_bb.health.can_recovery_attempts == 1U);
    CHECK(g_bb.health.can_recovery_failures == 1U);
    CHECK(g_bb.health.can_recovery_successes == 0U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);
    failures_before = g_bb.health.can_recovery_failures;

    /* Keep link alive; after the bus releases, the 100 ms retry must run
     * Stop->ResetError->Start and make health reflect the physical recovery. */
    fake_can_set_busoff(0U);
    g_auto_hb = 1U;
    pump_until(130U);
    g_auto_hb = 0U;
    refresh();
    CHECK(g_bb.health.can_busoff_events == 1U);
    CHECK(g_bb.health.can_recovery_attempts == 2U);
    CHECK(g_bb.health.can_recovery_successes == 1U);
    CHECK(g_bb.health.can_recovery_failures == failures_before);
    CHECK(g_bb.health.can_bus_off == 0U);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_CAN_ERR) != 0U);
    CHECK(all_motors_braked() != 0);

    /* Latch is sticky: explicit fresh CLEAR_FAULT then a pure-ENABLE handshake
     * in a later batch re-arms; motion resumes in a further batch. */
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 5U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 6U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() == 0);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 7U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);
    group_end("T11 CAN hardware filter contract & Bus-Off recovery/re-arm");
}

/* ========================================================================== */
/* T12: persistent stop / soft e-stop latch across batches and task ticks      */
/* ========================================================================== */

static void safety_test_boot_to_idle(void)
{
    setup_peripherals();
    sim_wheels_reset();
    set_now(0U);
    g_auto_hb = 0U;
    g_auto_cmd_vel = 0U;
    g_hb_cnt = 0U;
    CHECK(App_Init(&g_handles) == APP_OK);
    inject_battery_mv(12000U);
    app_task_safety_step(0U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
}

/* Feed one Comm_Rx batch, one Safety tick and one Control tick in the normal
 * even-millisecond phase, then refresh the test blackboard copy. */
static void safety_test_cycle(void)
{
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
}

static void test12_safety_latch_hardening(void)
{
    uint32_t rej_before;
    uint32_t clear_before;

    group_begin("T12 persistent stop/SOFT_ESTOP latch across batches, task ticks, clear & replay");

    safety_test_boot_to_idle();
    host_send_103(0, 100U, 18U, 0U, 1U);
    /* Explicit enable handshake: ENABLE=1 with a zero target. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 2U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() == 0);

    /* Only a later-batch motion frame may command velocity. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 3U);
    safety_test_cycle();
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    /* --- (a) SOFT_ESTOP + ENABLE in one batch, then normal ENABLE frames in later batches --- */
    fake_can_tx_clear();
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_SOFT_ESTOP, 4U);
    host_send_101(350, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 5U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) != 0U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* Safety has already run at least once. A normal ENABLE+velocity frame in
     * a later batch must NOT overwrite the latched soft-e-stop source. */
    host_send_101(350, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 6U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_SOFT_ESTOP) != 0U);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK(g_bb.host.cmd_base_vel.vy_mm_s == 0);
    CHECK(g_bb.host.cmd_base_vel.wz_mrad_s == 0);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* CLEAR_FAULT without a fresh explicit revoke (canonical stop) must be rejected. */
    rej_before = g_bb.safety.clear_rejected_count;
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 7U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) != 0U);
    CHECK(g_bb.safety.clear_rejected_count == rej_before + 1U);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(all_motors_braked() != 0);

    /* Old/new motion frames still cannot drive a latched soft e-stop. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 8U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* Fresh revoke in a LATER batch: canonical stop (all three speeds zero, flags 0). */
    host_send_101(0, 0, 0, 0U, 9U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT); /* fault still latched */
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) != 0U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(all_motors_braked() != 0);

    /* Explicit CLEAR_FAULT now clears the fault; it does not enable motion. */
    clear_before = g_bb.safety.fault_clear_count;
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 10U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.fault_clear_count == clear_before + 1U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(all_motors_braked() != 0);

    /* Replaying the old ENABLE+velocity frame after CLEAR must not re-arm. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 11U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* Fresh explicit enable handshake (zero target) re-arms without motion. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 12U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() == 0);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 13U);
    safety_test_cycle();
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    /* --- (b) revoke must be canonical, fresh-batch and followed by CLEAR + new enable --- */
    /* SOFT_ESTOP and canonical stop in the SAME batch: stop cannot clear the soft source. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_SOFT_ESTOP, 14U);
    host_send_101(0, 0, 0, 0U, 15U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) != 0U);
    CHECK(all_motors_braked() != 0);

    rej_before = g_bb.safety.clear_rejected_count;
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 16U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) != 0U);
    CHECK(g_bb.safety.clear_rejected_count == rej_before + 1U);

    /* Non-canonical disable (ENABLE=0 but vx != 0) is a stop, not a revoke of the soft source. */
    host_send_101(200, 0, 0, 0U, 17U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_SOFT_ESTOP) != 0U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    rej_before = g_bb.safety.clear_rejected_count;
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 18U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_ESTOP) != 0U);
    CHECK(g_bb.safety.clear_rejected_count == rej_before + 1U);

    /* Canonical stop in a later batch revokes the source; fault remains until CLEAR. */
    host_send_101(0, 0, 0, 0U, 19U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ESTOP_FAULT);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_SOFT_ESTOP) == 0U);
    CHECK(all_motors_braked() != 0);

    /* CLEAR and a pure ENABLE in the SAME batch: CLEAR wins, enable is discarded. */
    clear_before = g_bb.safety.fault_clear_count;
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 20U);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 21U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.fault_clear_count == clear_before + 1U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(all_motors_braked() != 0);
    /* Next-batch explicit enable handshake + motion. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 22U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 23U);
    safety_test_cycle();
    pump_until(g_now + 20U);
    refresh();
    CHECK(all_motors_driving_positive() != 0);

    /* --- (c) ordinary STOP on an odd Control/Odom tick, then cross-batch motion bypass --- */
    set_now(g_now + 5U); /* 5 ms tick: Comm_Rx + Control + Odom run WITHOUT Safety */
    host_send_101(0, 0, 0, 0U, 24U);
    app_task_comm_rx_step(g_now);
    app_task_imu_odom_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    app_task_safety_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(all_motors_braked() != 0);

    /* [STOP] batch, Safety tick, then motion ENABLE (old closed-loop bypass). */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 25U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);

    /* Sustained old motion stream across many batches and Safety/Control/Odom ticks. */
    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 100U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);

    /* A zero-speed ENABLE|YAW_LOCK frame is NOT a pure handshake: with a
     * stale nonzero 0x103 target_yaw it would engage the heading loop and
     * drive the wheels in the same batch that is supposed to prove a safe
     * zero-demand re-arm. It must leave the stop latch intact and brake. */
    host_send_101(0, 0, 0, (uint8_t)(PROTO_CTRL_ENABLE | PROTO_CTRL_YAW_LOCK), 0xFEU);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.host.stop_latched != 0U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_driving_positive() == 0);
    CHECK(all_motors_braked() != 0);

    /* Fresh explicit enable handshake (exact ENABLE only) arms at zero demand. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 26U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() == 0);

    /* STOP again, then a batch containing [pure ENABLE, motion]: arm only, no same-batch motion. */
    host_send_101(0, 0, 0, 0U, 27U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 28U);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 29U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK(all_motors_driving_positive() == 0);
    /* Motion in the NEXT batch is accepted. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 30U);
    safety_test_cycle();
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    group_end("T12 persistent stop/SOFT_ESTOP latch across batches, task ticks, clear & replay");
}

/* ========================================================================== */
/* T13: confirmed wheel stall -> active brake + revoke + latch, no auto-resume  */
/* ========================================================================== */

static void test13_stall_brake_latch(void)
{
    uint32_t k;
    uint32_t clear_before;
    int found;
    uint8_t i;

    group_begin("T13 stall -> active brake + revoke + latch; no derate, no auto-resume");

    safety_test_boot_to_idle();
    host_send_103(0, 100U, 18U, 0U, 1U);
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 2U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);

    g_auto_cmd_vel_msg.vx_mm_s = 300;
    g_auto_cmd_vel_msg.vy_mm_s = 0;
    g_auto_cmd_vel_msg.wz_mrad_s = 0;
    g_auto_cmd_vel_msg.ctrl_flags = (uint8_t)PROTO_CTRL_ENABLE;
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 120U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(all_motors_driving_positive() != 0);

    /* Block FR mechanically (measured rpm stays zero). */
    g_sim_override[1] = 1U;
    g_sim_rpm[1] = 0.0;
    found = 0;
    for (k = 0U; k < 400U; k++) {
        pump_one_ms();
        refresh();
        if (g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT) {
            found = 1;
            break;
        }
    }
    CHECK(found == 1);
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_STALL_ANY) != 0U);
    CHECK(g_bb.safety.stall_mask == (uint8_t)PROTO_STALL_FR);
    /* Confirmed stall: revoked host authorization, zero old targets, all four actively braked. */
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK(g_bb.host.cmd_base_vel.vy_mm_s == 0);
    CHECK(g_bb.host.cmd_base_vel.wz_mrad_s == 0);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(all_motors_braked() != 0);
    for (i = 0U; i < 4U; i++) {
        CHECK(g_bb.motion.pwm_out_pct[i] == 0.0f);
        CHECK(g_bb.motion.pwm_duty[i] == 0.0f);
        CHECK(g_bb.motion.rpm_target[i] == 0.0f);
    }

    /* Immediately after the stall, a motion-carrying ENABLE frame must be refused. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 10U);
    app_task_comm_rx_step(g_now);
    app_task_safety_step(g_now);
    app_task_control_step(g_now);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(all_motors_braked() != 0);

    /* Old velocity stream continues for 300 ms with the wheel still blocked:
     * no 20% drive, no coast, latch and active brake hold. */
    g_auto_cmd_vel = 1U;
    pump_until(g_now + 300U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_STALL_ANY) != 0U);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(g_bb.safety.motor_brake_commanded == 1U);
    CHECK(all_motors_braked() != 0);
    for (i = 0U; i < 4U; i++) {
        CHECK(g_bb.motion.pwm_out_pct[i] == 0.0f);
    }

    /* Release the wheel while the old stream is still flowing: must NOT auto-resume. */
    g_sim_override[1] = 0U;
    pump_until(g_now + 200U);
    g_auto_cmd_vel = 0U;
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_STALL_PROTECT);
    CHECK((g_bb.safety.fault_bits & PROTO_FAULT_STALL_ANY) != 0U);
    CHECK(g_bb.safety.stall_mask == (uint8_t)PROTO_STALL_FR);
    CHECK(g_bb.host.cmd_base_vel.vx_mm_s == 0);
    CHECK((g_bb.host.cmd_base_vel.ctrl_flags & PROTO_CTRL_ENABLE) == 0U);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);
    CHECK(all_motors_driving_positive() == 0);
    for (i = 0U; i < 4U; i++) {
        CHECK(g_bb.motion.pwm_out_pct[i] == 0.0f);
    }

    /* Explicit CLEAR_FAULT with a fresh heartbeat clears the latched stall fault,
     * but forces flags=0 and stays idle/braked. */
    clear_before = g_bb.safety.fault_clear_count;
    host_send_103(0, 100U, 18U, (uint8_t)PROTO_CMD_FLAG_CLEAR_FAULT, 11U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(g_bb.safety.fault_clear_count == clear_before + 1U);
    CHECK((g_bb.safety.last_fault_bits & PROTO_FAULT_STALL_ANY) != 0U);
    CHECK(g_bb.safety.stall_mask == 0U);
    CHECK(g_bb.motion.stall_mask == 0U);
    CHECK(g_bb.host.cmd_base_vel.ctrl_flags == 0U);
    CHECK(all_motors_braked() != 0);

    /* Replay of the old motion command after clear: no auto-re-arm. */
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 12U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_SAFE_IDLE);
    CHECK(g_bb.motion.control_active == 0U);
    CHECK(all_motors_braked() != 0);

    /* Fresh explicit enable handshake re-arms; next-batch motion drives again. */
    host_send_101(0, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 13U);
    safety_test_cycle();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.safety.fault_bits == 0U);
    CHECK(all_motors_driving_positive() == 0);
    host_send_101(300, 0, 0, (uint8_t)PROTO_CTRL_ENABLE, 14U);
    safety_test_cycle();
    pump_until(g_now + 20U);
    refresh();
    CHECK(g_bb.safety.fsm_state == PROTO_FSM_ARMED_RUN);
    CHECK(g_bb.motion.control_active == 1U);
    CHECK(g_bb.motion.stall_mask == 0U);
    CHECK(all_motors_driving_positive() != 0);

    group_end("T13 stall -> active brake + revoke + latch; no derate, no auto-resume");
}

/* ========================================================================== */
/* main                                                                       */
/* ========================================================================== */

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("============================================================\n");
    printf(" Chess robot App integration test | APP_IMU_BACKEND=%s (id=%u)\n",
           (APP_IMU_BACKEND_ID == 1U) ? "WIT_UART" : "SPI2_ICM42688",
           (unsigned)APP_IMU_BACKEND_ID);
    printf("============================================================\n");

    test01_boot();
    test02_arm_and_telemetry();
    test03_vision_and_yaw_lock();
    test04_heartbeat_timeout();
    test05_clear_fault_recovery();
    test06_stall_protect();
    test07_estop_and_undervoltage();
#if (APP_IMU_BACKEND_ID == 1U)
    test08_vofa();
#else
    test08_spi2_mahony_vofa();
#endif
    test09_dwt_diag();
    test10_safety_hardening_regressions();
    test11_can_filter_and_busoff_recovery();
    test12_safety_latch_hardening();
    test13_stall_brake_latch();

    printf("------------------------------------------------------------\n");
    printf("SUMMARY: groups=%u passed=%u failed_groups=%u checks=%u failed_checks=%u\n",
           g_groups, g_groups - g_failed_groups, g_failed_groups, g_checks, g_failed_checks);
    printf("RESULT: %s\n", (g_failed_groups == 0U && g_failed_checks == 0U) ? "PASS" : "FAIL");
    return (g_failed_groups == 0U && g_failed_checks == 0U) ? 0 : 1;
}
