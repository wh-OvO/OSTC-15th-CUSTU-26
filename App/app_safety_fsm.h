/**
 * @file app_safety_fsm.h
 * @brief Five-state safety/execution FSM (BOOT_CHECK / SAFE_IDLE / ARMED_RUN /
 *        STALL_PROTECT / ESTOP_FAULT) using the unchanged state codes from
 *        Protocol/protocol_types.h. Since the 2026-12-18 safety hardening batch
 *        STALL_PROTECT is a LATCHED ACTIVE-BRAKE state (not a drive state):
 *        confirmed wheel stall revokes motion authorization, clears targets and
 *        is cleared only by an accepted CLEAR_FAULT. Stop/soft-e-stop latches
 *        live in app_shared_state.c and survive across RX batches/task ticks.
 *
 * Owned by Task_Safety (highest priority, 100 Hz). All inputs come from the
 * thread-safe blackboard; all observable outputs are published atomically in
 * app_safety_snapshot_t. Any state/fault/stall change bumps event_seq so that
 * Task_Comm_Tx emits 0x204 immediately instead of waiting for its 50 ms slot.
 */
#ifndef APP_SAFETY_FSM_H
#define APP_SAFETY_FSM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Reset FSM to BOOT_CHECK and publish an initial snapshot. */
void app_safety_fsm_init(void);

/**
 * Execute one FSM evaluation at monotonic millisecond timestamp now_ms.
 * Unsigned wrap-safe heartbeat check: (uint32_t)(now_ms - last_hb_ms) > 300.
 */
void app_safety_fsm_step(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* APP_SAFETY_FSM_H */
