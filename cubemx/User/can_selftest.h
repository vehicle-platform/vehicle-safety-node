#ifndef CAN_SELFTEST_H
#define CAN_SELFTEST_H

/*
 * FDCAN1 internal-loopback bring-up test of the G474 CAN port (bench only, built with
 * -DSAFETY_FDCAN_LOOPBACK_TEST=ON; procedure and pass values in tests/bench/fdcan_loopback.md).
 * Runs once from main() USER CODE 2, before the super loop, and leaves its result in RAM.
 * Internal loopback keeps the FDCAN1 TX pin recessive: nothing reaches a bus.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_SELFTEST_MAGIC 0xfdc40001u
#define CAN_SELFTEST_STATE_RUNNING 0xfdc400a0u
#define CAN_SELFTEST_STATE_DONE 0xfdc400d1u

/* Twelve words, read in this order by the bench procedure. */
typedef struct {
    uint32_t magic;
    uint32_t state;
    uint32_t passed;           /* bit n = step n passed (steps in can_selftest.c) */
    uint32_t tx_accepted;
    uint32_t tx_cancelled;
    uint32_t tx_refused_full;
    uint32_t rx_safety;
    uint32_t rx_qm;
    uint32_t rx_lost_safety;
    uint32_t bus_off;
    uint32_t max_send_cycles;  /* worst hal_can_send() in DWT cycles (170 per us) */
    uint32_t restart_cycles;   /* worst hal_can_poll() that ran a restart (step 8), DWT cycles */
} can_selftest_result_t;

extern volatile can_selftest_result_t can_selftest_result;

/* Runs the steps in order and stops at the first failure. Refreshes the IWDG between steps. */
void can_selftest_run(void);

#ifdef __cplusplus
}
#endif

#endif /* CAN_SELFTEST_H */
