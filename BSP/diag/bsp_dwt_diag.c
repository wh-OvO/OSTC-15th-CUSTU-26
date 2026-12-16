/**
 * @file bsp_dwt_diag.c
 * @brief Zero-printf Cortex-M4 DWT cycle profiler, watchpoint & crash blackbox.
 */
#include "diag/bsp_dwt_diag.h"
#include "motor_driver/bsp_motor_at8236.h"
#include <string.h>

volatile bsp_dwt_prof_slot_t g_dwt_prof[BSP_DWT_SLOT_COUNT];

#if defined(__arm__) || defined(__thumb__)
bsp_dwt_blackbox_t g_dwt_blackbox __attribute__((section(".noinit")));
#else
bsp_dwt_blackbox_t g_dwt_blackbox;
#endif

static uint8_t g_dwt_prof_inited = 0U;

static const char *const k_slot_names[BSP_DWT_SLOT_COUNT] = {
    "Safety",
    "Control",
    "IMU_Odom",
    "CommRx",
    "CommTx",
    "Logic",
    "HMI_Dbg",
    "User0"
};

static const float k_default_budgets_us[BSP_DWT_SLOT_COUNT] = {
    5000.0f,  /* Safety (10 ms cadence) */
    2500.0f,  /* Control (5 ms cadence) */
    2500.0f,  /* IMU_Odom (5 ms cadence) */
    2500.0f,  /* CommRx (5 ms cadence) */
    5000.0f,  /* CommTx (10 ms cadence) */
    10000.0f, /* Logic (20 ms cadence) */
    20000.0f, /* HMI_Dbg (50 ms cadence) */
    1000.0f   /* User0 */
};

static uint32_t dwt_sysclk_hz(void)
{
    uint32_t hz = SystemCoreClock;
    if (hz == 0U) {
        hz = (uint32_t)BSP_SYSCLK_HZ;
    }
    return hz;
}

static uint32_t dwt_blackbox_checksum(const bsp_dwt_blackbox_t *bb)
{
    const uint8_t *p = (const uint8_t *)bb;
    size_t len = offsetof(bsp_dwt_blackbox_t, checksum);
    uint32_t acc = 0x9E3779B9UL;
    size_t i;

    for (i = 0U; i < len; i++) {
        acc ^= (uint32_t)p[i];
        acc = (acc << 5) | (acc >> 27);
        acc += 0x85EBCA6BUL;
    }
    return acc;
}

static void dwt_write_comp(uint8_t idx, uint32_t comp, uint32_t mask, uint32_t fn)
{
    switch (idx) {
    case 0U:
        DWT->FUNCTION0 = 0U;
        DWT->COMP0 = comp;
        DWT->MASK0 = mask;
        (void)DWT->FUNCTION0;
        DWT->FUNCTION0 = fn;
        break;
    case 1U:
        DWT->FUNCTION1 = 0U;
        DWT->COMP1 = comp;
        DWT->MASK1 = mask;
        (void)DWT->FUNCTION1;
        DWT->FUNCTION1 = fn;
        break;
    case 2U:
        DWT->FUNCTION2 = 0U;
        DWT->COMP2 = comp;
        DWT->MASK2 = mask;
        (void)DWT->FUNCTION2;
        DWT->FUNCTION2 = fn;
        break;
    case 3U:
        DWT->FUNCTION3 = 0U;
        DWT->COMP3 = comp;
        DWT->MASK3 = mask;
        (void)DWT->FUNCTION3;
        DWT->FUNCTION3 = fn;
        break;
    default:
        break;
    }
}

static uint32_t dwt_read_function(uint8_t idx)
{
    switch (idx) {
    case 0U: return DWT->FUNCTION0;
    case 1U: return DWT->FUNCTION1;
    case 2U: return DWT->FUNCTION2;
    case 3U: return DWT->FUNCTION3;
    default: return 0U;
    }
}

static uint32_t dwt_read_comp(uint8_t idx)
{
    switch (idx) {
    case 0U: return DWT->COMP0;
    case 1U: return DWT->COMP1;
    case 2U: return DWT->COMP2;
    case 3U: return DWT->COMP3;
    default: return 0U;
    }
}

static void dwt_clear_function(uint8_t idx)
{
    switch (idx) {
    case 0U: DWT->FUNCTION0 = 0U; break;
    case 1U: DWT->FUNCTION1 = 0U; break;
    case 2U: DWT->FUNCTION2 = 0U; break;
    case 3U: DWT->FUNCTION3 = 0U; break;
    default: break;
    }
}

/* --------------------- tiny bounded formatting helpers -------------------- */

typedef struct {
    char  *buf;
    size_t cap;
    size_t pos;
} fmt_cursor_t;

static void fmt_char(fmt_cursor_t *c, char ch)
{
    if (c->pos + 1U < c->cap) {
        c->buf[c->pos] = ch;
    }
    c->pos++;
}

static void fmt_str(fmt_cursor_t *c, const char *s)
{
    while (*s != '\0') {
        fmt_char(c, *s++);
    }
}

static void fmt_u32(fmt_cursor_t *c, uint32_t v)
{
    char tmp[12];
    size_t n = 0U;

    if (v == 0U) {
        fmt_char(c, '0');
        return;
    }
    while (v > 0U) {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (n > 0U) {
        fmt_char(c, tmp[--n]);
    }
}

static void fmt_hex32(fmt_cursor_t *c, uint32_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    int shift;

    fmt_str(c, "0x");
    for (shift = 28; shift >= 0; shift -= 4) {
        fmt_char(c, hex[(v >> (uint32_t)shift) & 0xFU]);
    }
}

static void fmt_float_1dec(fmt_cursor_t *c, float val)
{
    uint32_t scaled;

    if (!(val == val) || (val < 0.0f)) {
        fmt_str(c, "0.0");
        return;
    }
    if (val > 400000000.0f) {
        val = 400000000.0f;
    }
    scaled = (uint32_t)(val * 10.0f + 0.5f);
    fmt_u32(c, scaled / 10U);
    fmt_char(c, '.');
    fmt_char(c, (char)('0' + (scaled % 10U)));
}

/* ========================================================================== */
/* Public profiling API                                                       */
/* ========================================================================== */

void bsp_dwt_init(void)
{
    uint8_t i;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    if (g_dwt_prof_inited == 0U) {
        for (i = 0U; i < (uint8_t)BSP_DWT_SLOT_COUNT; i++) {
            g_dwt_prof[i].last_cycles = 0U;
            g_dwt_prof[i].min_cycles = 0xFFFFFFFFUL;
            g_dwt_prof[i].max_cycles = 0U;
            g_dwt_prof[i].total_cycles = 0ULL;
            g_dwt_prof[i].call_count = 0U;
            g_dwt_prof[i].overrun_count = 0U;
            g_dwt_prof[i].last_us = 0.0f;
            g_dwt_prof[i].max_us = 0.0f;
            g_dwt_prof[i].budget_us = k_default_budgets_us[i];
        }
        g_dwt_prof_inited = 1U;
    }
}

uint32_t bsp_dwt_begin(void)
{
    return DWT->CYCCNT;
}

float bsp_dwt_cycles_to_us(uint32_t cycles)
{
    float per_us = (float)dwt_sysclk_hz() * 1e-6f;
    if (per_us <= 0.0f) {
        per_us = 168.0f;
    }
    return (float)cycles / per_us;
}

void bsp_dwt_end(bsp_dwt_slot_id_t slot, uint32_t start_cycles)
{
    uint32_t end_cycles = DWT->CYCCNT;
    uint32_t delta = (uint32_t)(end_cycles - start_cycles);
    float us = bsp_dwt_cycles_to_us(delta);
    bsp_irq_state_t irq;
    volatile bsp_dwt_prof_slot_t *s;

    if ((uint32_t)slot >= (uint32_t)BSP_DWT_SLOT_COUNT) {
        return;
    }
    if (g_dwt_prof_inited == 0U) {
        bsp_dwt_init();
    }

    s = &g_dwt_prof[(uint32_t)slot];
    irq = bsp_enter_critical();
    s->last_cycles = delta;
    s->last_us = us;
    if ((s->call_count == 0U) || (delta < s->min_cycles)) {
        s->min_cycles = delta;
    }
    if ((s->call_count == 0U) || (delta > s->max_cycles)) {
        s->max_cycles = delta;
        s->max_us = us;
    }
    s->total_cycles += (uint64_t)delta;
    s->call_count++;
    if ((s->budget_us > 0.0f) && (us > s->budget_us)) {
        s->overrun_count++;
    }
    bsp_exit_critical(irq);
}

void bsp_dwt_prof_reset(void)
{
    uint8_t i;
    bsp_irq_state_t irq = bsp_enter_critical();

    for (i = 0U; i < (uint8_t)BSP_DWT_SLOT_COUNT; i++) {
        float budget = (g_dwt_prof_inited != 0U) ? g_dwt_prof[i].budget_us : k_default_budgets_us[i];
        g_dwt_prof[i].last_cycles = 0U;
        g_dwt_prof[i].min_cycles = 0xFFFFFFFFUL;
        g_dwt_prof[i].max_cycles = 0U;
        g_dwt_prof[i].total_cycles = 0ULL;
        g_dwt_prof[i].call_count = 0U;
        g_dwt_prof[i].overrun_count = 0U;
        g_dwt_prof[i].last_us = 0.0f;
        g_dwt_prof[i].max_us = 0.0f;
        g_dwt_prof[i].budget_us = budget;
    }
    g_dwt_prof_inited = 1U;
    bsp_exit_critical(irq);
}

bsp_status_t bsp_dwt_prof_set_budget(bsp_dwt_slot_id_t slot, float budget_us)
{
    bsp_irq_state_t irq;

    if (((uint32_t)slot >= (uint32_t)BSP_DWT_SLOT_COUNT) ||
        !(budget_us == budget_us) || (budget_us < 0.0f)) {
        return BSP_ERR_PARAM;
    }
    if (g_dwt_prof_inited == 0U) {
        bsp_dwt_init();
    }
    irq = bsp_enter_critical();
    g_dwt_prof[(uint32_t)slot].budget_us = budget_us;
    bsp_exit_critical(irq);
    return BSP_OK;
}

bsp_status_t bsp_dwt_prof_get(bsp_dwt_slot_id_t slot, bsp_dwt_prof_slot_t *out)
{
    bsp_irq_state_t irq;

    if ((out == NULL) || ((uint32_t)slot >= (uint32_t)BSP_DWT_SLOT_COUNT)) {
        return BSP_ERR_PARAM;
    }
    if (g_dwt_prof_inited == 0U) {
        bsp_dwt_init();
    }
    irq = bsp_enter_critical();
    out->last_cycles = g_dwt_prof[(uint32_t)slot].last_cycles;
    out->min_cycles = g_dwt_prof[(uint32_t)slot].min_cycles;
    out->max_cycles = g_dwt_prof[(uint32_t)slot].max_cycles;
    out->total_cycles = g_dwt_prof[(uint32_t)slot].total_cycles;
    out->call_count = g_dwt_prof[(uint32_t)slot].call_count;
    out->overrun_count = g_dwt_prof[(uint32_t)slot].overrun_count;
    out->last_us = g_dwt_prof[(uint32_t)slot].last_us;
    out->max_us = g_dwt_prof[(uint32_t)slot].max_us;
    out->budget_us = g_dwt_prof[(uint32_t)slot].budget_us;
    bsp_exit_critical(irq);
    return BSP_OK;
}

const char *bsp_dwt_slot_name(bsp_dwt_slot_id_t slot)
{
    if ((uint32_t)slot >= (uint32_t)BSP_DWT_SLOT_COUNT) {
        return "Unknown";
    }
    return k_slot_names[(uint32_t)slot];
}

size_t bsp_dwt_format_prof_csv(char *buf, size_t cap)
{
    fmt_cursor_t cur;
    uint8_t i;

    if ((buf == NULL) || (cap == 0U)) {
        return 0U;
    }
    cur.buf = buf;
    cur.cap = cap;
    cur.pos = 0U;

    fmt_str(&cur, "slot,name,calls,last_us,max_us,avg_us,budget_us,overruns\n");
    for (i = 0U; i < (uint8_t)BSP_DWT_SLOT_COUNT; i++) {
        bsp_dwt_prof_slot_t s;
        float avg_us = 0.0f;

        (void)bsp_dwt_prof_get((bsp_dwt_slot_id_t)i, &s);
        if (s.call_count > 0U) {
            uint64_t avg_cyc = s.total_cycles / (uint64_t)s.call_count;
            avg_us = bsp_dwt_cycles_to_us((uint32_t)avg_cyc);
        }
        fmt_u32(&cur, (uint32_t)i);
        fmt_char(&cur, ',');
        fmt_str(&cur, k_slot_names[i]);
        fmt_char(&cur, ',');
        fmt_u32(&cur, s.call_count);
        fmt_char(&cur, ',');
        fmt_float_1dec(&cur, s.last_us);
        fmt_char(&cur, ',');
        fmt_float_1dec(&cur, s.max_us);
        fmt_char(&cur, ',');
        fmt_float_1dec(&cur, avg_us);
        fmt_char(&cur, ',');
        fmt_float_1dec(&cur, s.budget_us);
        fmt_char(&cur, ',');
        fmt_u32(&cur, s.overrun_count);
        fmt_char(&cur, '\n');
    }

    if (cur.pos < cap) {
        buf[cur.pos] = '\0';
        return cur.pos;
    }
    buf[cap - 1U] = '\0';
    return cap - 1U;
}

/* ========================================================================== */
/* Hardware Watchpoint                                                        */
/* ========================================================================== */

uint8_t bsp_dwt_num_comparators(void)
{
    uint8_t n = (uint8_t)((DWT->CTRL & DWT_CTRL_NUMCOMP_Msk) >> DWT_CTRL_NUMCOMP_Pos);
    if (n > BSP_DWT_MAX_COMPARATORS) {
        n = BSP_DWT_MAX_COMPARATORS;
    }
    return n;
}

uint8_t bsp_dwt_is_debugger_attached(void)
{
    return ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U) ? 1U : 0U;
}

bsp_status_t bsp_dwt_watch_set(uint8_t comp_idx,
                               const volatile void *addr,
                               uint8_t size_bytes,
                               bsp_dwt_watch_mode_t mode)
{
    uintptr_t uaddr;
    uint32_t mask_bits = 0U;
    uint8_t ncomp;
    uint8_t tmp;

    if (addr == NULL) {
        return BSP_ERR_PARAM;
    }
    ncomp = bsp_dwt_num_comparators();
    if (comp_idx >= ncomp) {
        return BSP_ERR_RANGE;
    }
    if ((mode != BSP_DWT_WATCH_PC) &&
        (mode != BSP_DWT_WATCH_READ) &&
        (mode != BSP_DWT_WATCH_WRITE) &&
        (mode != BSP_DWT_WATCH_RW)) {
        return BSP_ERR_PARAM;
    }
    /* size_bytes must be power-of-two in {1, 2, 4, 8}. */
    if ((size_bytes == 0U) ||
        ((size_bytes & (uint8_t)(size_bytes - 1U)) != 0U) ||
        (size_bytes > 8U)) {
        return BSP_ERR_PARAM;
    }
    uaddr = (uintptr_t)addr;
    if ((uaddr & (uintptr_t)(size_bytes - 1U)) != 0U) {
        return BSP_ERR_CONFIG;
    }

    tmp = size_bytes;
    while (tmp > 1U) {
        tmp >>= 1U;
        mask_bits++;
    }

    CoreDebug->DEMCR |= (CoreDebug_DEMCR_TRCENA_Msk | CoreDebug_DEMCR_MON_EN_Msk);
    dwt_write_comp(comp_idx, (uint32_t)uaddr, mask_bits, (uint32_t)mode);
    return BSP_OK;
}

bsp_status_t bsp_dwt_watch_clear(uint8_t comp_idx)
{
    if (comp_idx >= bsp_dwt_num_comparators()) {
        return BSP_ERR_RANGE;
    }
    dwt_clear_function(comp_idx);
    return BSP_OK;
}

/* ========================================================================== */
/* DebugMonitor Crash Blackbox                                                */
/* ========================================================================== */

void bsp_dwt_debugmon_handle_frame(const uint32_t *exc_frame, uint32_t psp_addr)
{
    uint32_t dfsr;
    uint32_t matched = 0U;
    uint8_t ncomp;
    uint8_t i;
    uint32_t prev_seq = 0U;
    uint8_t braked = 0U;

    /* 1. Safety first: cut motor drive immediately before anything else. */
    if (bsp_motor_brake_all() == BSP_OK) {
        braked = 1U;
    }

    dfsr = SCB->DFSR;
    ncomp = bsp_dwt_num_comparators();

    if ((g_dwt_blackbox.magic == BSP_DWT_BLACKBOX_MAGIC) &&
        (g_dwt_blackbox.checksum == dwt_blackbox_checksum(&g_dwt_blackbox))) {
        prev_seq = g_dwt_blackbox.seq;
    }

    memset(&g_dwt_blackbox, 0, sizeof(g_dwt_blackbox));
    g_dwt_blackbox.magic = BSP_DWT_BLACKBOX_MAGIC;
    g_dwt_blackbox.seq = prev_seq + 1U;
    g_dwt_blackbox.dfsr = dfsr;
    g_dwt_blackbox.fault_psp = psp_addr;
    g_dwt_blackbox.timestamp_ms = HAL_GetTick();
    g_dwt_blackbox.motor_braked = braked;
    g_dwt_blackbox.valid = 1U;

    for (i = 0U; i < ncomp; i++) {
        uint32_t fn = dwt_read_function(i);
        g_dwt_blackbox.comp_addr[i] = dwt_read_comp(i);
        if ((fn & DWT_FUNCTION_MATCHED_Msk) != 0U) {
            matched |= (1UL << i);
            /* Disarm matched comparator so resuming won't spin in DebugMon. */
            dwt_clear_function(i);
        }
    }
    g_dwt_blackbox.matched_mask = matched;

    if (exc_frame != NULL) {
        g_dwt_blackbox.fault_lr   = exc_frame[5];
        g_dwt_blackbox.fault_pc   = exc_frame[6];
        g_dwt_blackbox.fault_xpsr = exc_frame[7];
    }

    g_dwt_blackbox.checksum = dwt_blackbox_checksum(&g_dwt_blackbox);
}

void bsp_dwt_debugmon_handle(void)
{
    const uint32_t *frame = NULL;
    uint32_t psp_val = 0U;

#ifdef USE_HAL_DRIVER
    psp_val = __get_PSP();
    if (((psp_val & 0x3UL) == 0U) &&
        (((psp_val >= 0x20000000UL) && (psp_val <= 0x2001FFE0UL)) ||
         ((psp_val >= 0x10000000UL) && (psp_val <= 0x1000FFE0UL)))) {
        frame = (const uint32_t *)(uintptr_t)psp_val;
    }
#endif
    bsp_dwt_debugmon_handle_frame(frame, psp_val);
}

uint8_t bsp_dwt_blackbox_read(bsp_dwt_blackbox_t *out)
{
    if (out == NULL) {
        return 0U;
    }
    if ((g_dwt_blackbox.magic != BSP_DWT_BLACKBOX_MAGIC) ||
        (g_dwt_blackbox.valid == 0U)) {
        return 0U;
    }
    if (g_dwt_blackbox.checksum != dwt_blackbox_checksum(&g_dwt_blackbox)) {
        return 0U;
    }
    memcpy(out, &g_dwt_blackbox, sizeof(*out));
    return 1U;
}

void bsp_dwt_blackbox_clear(void)
{
    memset(&g_dwt_blackbox, 0, sizeof(g_dwt_blackbox));
}

size_t bsp_dwt_format_blackbox(const bsp_dwt_blackbox_t *bb, char *buf, size_t cap)
{
    fmt_cursor_t cur;

    if ((bb == NULL) || (buf == NULL) || (cap == 0U)) {
        return 0U;
    }
    cur.buf = buf;
    cur.cap = cap;
    cur.pos = 0U;

    fmt_str(&cur, "DWT_TRAP seq=");
    fmt_u32(&cur, bb->seq);
    fmt_str(&cur, " dfsr=");
    fmt_hex32(&cur, bb->dfsr);
    fmt_str(&cur, " mask=");
    fmt_hex32(&cur, bb->matched_mask);
    fmt_str(&cur, " pc=");
    fmt_hex32(&cur, bb->fault_pc);
    fmt_str(&cur, " lr=");
    fmt_hex32(&cur, bb->fault_lr);
    fmt_str(&cur, " comp0=");
    fmt_hex32(&cur, bb->comp_addr[0]);
    fmt_str(&cur, " braked=");
    fmt_u32(&cur, (uint32_t)bb->motor_braked);
    fmt_char(&cur, '\n');

    if (cur.pos < cap) {
        buf[cur.pos] = '\0';
        return cur.pos;
    }
    buf[cap - 1U] = '\0';
    return cap - 1U;
}
