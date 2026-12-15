#ifndef CAN_PORT_G4_H
#define CAN_PORT_G4_H

/*
 * STM32G474 FDCAN1 implementation of src/hal/can.h (the platform bus, D-118). Red zone, part of
 * the CubeMX image; the contract and its six items are in src/hal/can.h, the host model is
 * src/hal/host/can_host.c.
 *
 * How the contract is met on this controller (the G4 message RAM is fixed: 3 RX FIFO 0, 3 RX
 * FIFO 1, 3 TX elements, 28 standard filters):
 *  1. RX classes: four standard dual-ID filter elements, 0x020/0x022/0x081 to RX FIFO 0
 *     (HAL_CAN_RX_SAFETY) and 0x120 to RX FIFO 1 (HAL_CAN_RX_QM), IDs from gen/c/safety.
 *     Both FIFOs in blocking mode. RFxL is a flag, not a counter: hal_can_rx_lost() counts the
 *     polls that saw it set, so it is a lower bound of the frames lost (at least one each).
 *  2. Frame format: FrameFormat classic (CCCR.FDOE = 0, an FD frame is a format error and never
 *     stored), global filter rejects non-matching standard and extended frames and remote
 *     frames. hal_can_send() refuses extended, remote and FD frames (BAD_ARGUMENT).
 *  3. Stale TX: the TX elements run as a Tx queue (lowest ID first; set by the port, the M_CAN
 *     cancellation is specified for the queue, not the FIFO); the port remembers the ID it put
 *     in each element, and hal_can_send() requests the cancel (TXBCR) of a still-pending
 *     element of the same ID before it queues the new frame. The new frame takes another free
 *     element; the cancelled one frees itself later (never waited for). A bus-off clears every
 *     pending element through the controller restart below. tx_cancelled counts cancel
 *     requests (a repeat on an element whose cancel is still running counts again).
 *  4. No interrupt and no software ring: the super loop polls the FIFOs directly.
 *  5. Send results as in hal/can.h.
 *  6. Bus-off: detected on every hal_can_send()/hal_can_poll() (PSR.BO, CCCR.INIT set while
 *     started, or a TX queue that reads full with nothing pending). hal_can_bus_off_count()
 *     counts episodes; a failed restart re-enters the backoff and counts as a new one. The
 *     restart waits the hal/can_recovery.h backoff (first 100 ms, doubling, cap 2 s, D-139), then resets the FDCAN peripheral through RCC and brings it up again exactly
 *     as hal_can_init() does (filters, global filter, blocking FIFOs, kernel-clock and NBTP
 *     check, start). The RCC reset empties both RX FIFOs and every pending TX element, so no
 *     stale 0x023/0x082 survives a bus-off. A failed restart leaves the controller stopped and
 *     is retried after the next backoff (never stays off for good, never resets the MCU).
 *
 * Time comes from HAL_GetTick() (a stopped SysTick stops the recovery; tick supervision is the
 * watchdog module's job). No call waits: the restart calls HAL_FDCAN_Init only after the RCC
 * reset reads INIT = 1 and CSA = 0, so its two polling loops exit at once. The restart runs
 * inside whichever hal_can_send()/hal_can_poll() finds it due; its cycle count is measured by
 * the loopback bench (step 8) and belongs in the WCET budget of that step.
 */

#include "hal/can.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t tx_accepted;       /* frames queued */
    uint32_t tx_cancelled;      /* pending same-ID frames cancelled by a newer one */
    uint32_t tx_refused_full;   /* HAL_CAN_SEND_FIFO_FULL */
    uint32_t tx_refused_other;  /* BUS_OFF, NOT_INITIALISED, BAD_ARGUMENT */
    uint32_t rx_frames[HAL_CAN_RX_CLASS_COUNT];
    uint32_t restarts;          /* bus-off restarts that ran */
    uint32_t restart_failures;  /* restarts that could not start the controller */
} can_port_g4_stats_t;

/* Diagnosis counters since hal_can_init() (all saturating). */
void can_port_g4_stats(can_port_g4_stats_t* stats);

#if defined(SAFETY_FDCAN_LOOPBACK_TEST)
/* Bench only (tests/bench/fdcan_loopback.md): the next hal_can_init() brings the controller up
 * in internal loopback (TX pin recessive, the controller acknowledges its own frames). */
void can_port_g4_use_internal_loopback(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* CAN_PORT_G4_H */
