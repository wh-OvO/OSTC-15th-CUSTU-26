/**
 * @file bsp_dwt_diag.h
 * @brief Zero-printf Cortex-M4 DWT cycle profiler, hardware watchpoint, and .noinit crash blackbox.
 *
 * Designed for dual human + AI diagnostics without blocking UART printf inside
 * 200 Hz control loops or DebugMonitor exception context:
 *   1) Non-intrusive cycle profiling via DWT->CYCCNT (~10 cycles overhead):
 *      inspect g_dwt_prof[] directly in VS Code Live Watch, or export CSV via
 *      bsp_dwt_format_prof_csv() outside real-time loops.
 *   2) Corrected ARMv7-M DWT watchpoint setup (0x5=Read, 0x6=Write, 0x7=R/W)
 *      with power-of-2 size mask & alignment checks.
 *   3) FreeRTOS-safe DebugMonitor handler helper: brakes all motors immediately,
 *      captures offending PSP frame (PC/LR/xPSR) + matched comparator into
 *      .noinit SRAM (survives MCU reset for post-mortem addr2line lookup).
 */
#ifndef BSP_DWT_DIAG_H
#define BSP_DWT_DIAG_H

#include "bsp_board.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_DWT_MAX_COMPARATORS   4U
#define BSP_DWT_BLACKBOX_MAGIC    0x44575442UL /* "DWTB" */

typedef enum {
    BSP_DWT_SLOT_SAFETY   = 0,
    BSP_DWT_SLOT_CONTROL  = 1,
    BSP_DWT_SLOT_IMU_ODOM = 2,
    BSP_DWT_SLOT_COMM_RX  = 3,
    BSP_DWT_SLOT_COMM_TX  = 4,
    BSP_DWT_SLOT_LOGIC    = 5,
    BSP_DWT_SLOT_HMI_DBG  = 6,
    BSP_DWT_SLOT_USER0    = 7,
    BSP_DWT_SLOT_COUNT    = 8
} bsp_dwt_slot_id_t;

/** ARMv7-M DWT_FUNCTIONn[3:0] watchpoint modes. */
typedef enum {
    BSP_DWT_WATCH_PC    = 4U, /* PC instruction address match */
    BSP_DWT_WATCH_READ  = 5U, /* Data read */
    BSP_DWT_WATCH_WRITE = 6U, /* Data write (use this to catch memory corruption!) */
    BSP_DWT_WATCH_RW    = 7U  /* Data read or write */
} bsp_dwt_watch_mode_t;

typedef struct {
    uint32_t last_cycles;
    uint32_t min_cycles;
    uint32_t max_cycles;
    uint64_t total_cycles;
    uint32_t call_count;
    uint32_t overrun_count;
    float    last_us;
    float    max_us;
    float    budget_us;
} bsp_dwt_prof_slot_t;

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t dfsr;
    uint32_t matched_mask;
    uint32_t comp_addr[BSP_DWT_MAX_COMPARATORS];
    uint32_t fault_pc;
    uint32_t fault_lr;
    uint32_t fault_psp;
    uint32_t fault_xpsr;
    uint32_t timestamp_ms;
    uint8_t  motor_braked;
    uint8_t  valid;
    uint8_t  reserved[2];
    uint32_t checksum;
} bsp_dwt_blackbox_t;

/** Live-Watch friendly profiling array; updated atomically per slot end. */
extern volatile bsp_dwt_prof_slot_t g_dwt_prof[BSP_DWT_SLOT_COUNT];

/** Crash blackbox stored in .noinit on ARM targets so records survive reset. */
extern bsp_dwt_blackbox_t g_dwt_blackbox;

/**
 * @brief Enable TRCENA and start DWT->CYCCNT once (safe if already running).
 *        Also initializes default per-task timing budgets if not yet configured.
 */
void bsp_dwt_init(void);

/** Read current DWT->CYCCNT (zero-overhead start stamp). */
uint32_t bsp_dwt_begin(void);

/** Record elapsed cycles since start_cycles into slot (updates max & overruns). */
void bsp_dwt_end(bsp_dwt_slot_id_t slot, uint32_t start_cycles);

/** Wrap any statement/function call without printf overhead. */
#define BSP_DWT_PROFILE(slot_id, stmt)             \
    do {                                           \
        uint32_t _dwt_t0 = bsp_dwt_begin();        \
        stmt;                                      \
        bsp_dwt_end((slot_id), _dwt_t0);           \
    } while (0)

/** Reset all profiling counters while preserving configured budget_us. */
void bsp_dwt_prof_reset(void);

/** Set overrun budget in microseconds for a slot (0 disables overrun counting). */
bsp_status_t bsp_dwt_prof_set_budget(bsp_dwt_slot_id_t slot, float budget_us);

/** Copy one slot snapshot safely for telemetry / host verification. */
bsp_status_t bsp_dwt_prof_get(bsp_dwt_slot_id_t slot, bsp_dwt_prof_slot_t *out);

/** Return slot short name ("Safety", "Control", ...). */
const char *bsp_dwt_slot_name(bsp_dwt_slot_id_t slot);

/** Convert cycle delta to microseconds using SystemCoreClock. */
float bsp_dwt_cycles_to_us(uint32_t cycles);

/**
 * @brief Format all profiling slots as bounded CSV text (zero printf/malloc).
 * @return Number of bytes written (excluding NUL), or 0 on invalid buffer.
 */
size_t bsp_dwt_format_prof_csv(char *buf, size_t cap);

/* ------------------------- Hardware Watchpoint ---------------------------- */

/** Number of DWT comparators implemented by the MCU (4 on STM32F407). */
uint8_t bsp_dwt_num_comparators(void);

/** Non-zero if an SWD halting debugger (C_DEBUGEN=1) owns watchpoints. */
uint8_t bsp_dwt_is_debugger_attached(void);

/**
 * @brief Arm a DWT hardware watchpoint on comparator comp_idx.
 * @param comp_idx   Comparator index (0 .. bsp_dwt_num_comparators()-1).
 * @param addr       Target variable/address; must be aligned to size_bytes.
 * @param size_bytes Power-of-two watch size in bytes: 1, 2, 4, or 8.
 * @param mode       BSP_DWT_WATCH_PC / READ / WRITE (0x6) / RW (0x7).
 */
bsp_status_t bsp_dwt_watch_set(uint8_t comp_idx,
                               const volatile void *addr,
                               uint8_t size_bytes,
                               bsp_dwt_watch_mode_t mode);

/** Disable comparator comp_idx. */
bsp_status_t bsp_dwt_watch_clear(uint8_t comp_idx);

/* ------------------------ DebugMon Crash Blackbox ------------------------- */

/**
 * @brief Entry point to call from stm32f4xx_it.c DebugMon_Handler().
 *        Zero printf: immediately brakes all motors, records DFSR, matched
 *        DWT comparator, and stacked PSP PC/LR/xPSR, then disarms triggered
 *        comparators to avoid a re-entry storm.
 */
void bsp_dwt_debugmon_handle(void);

/** Deterministic/testable variant accepting an explicit Cortex-M exception frame. */
void bsp_dwt_debugmon_handle_frame(const uint32_t *exc_frame, uint32_t psp_addr);

/** Validate magic + checksum and copy the last recorded crash blackbox. */
uint8_t bsp_dwt_blackbox_read(bsp_dwt_blackbox_t *out);

/** Clear crash blackbox magic & valid flag after consuming/reporting it. */
void bsp_dwt_blackbox_clear(void);

/** Format blackbox record into bounded single-line ASCII hex for addr2line. */
size_t bsp_dwt_format_blackbox(const bsp_dwt_blackbox_t *bb, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* BSP_DWT_DIAG_H */
