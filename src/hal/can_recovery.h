#ifndef HAL_CAN_RECOVERY_H
#define HAL_CAN_RECOVERY_H

/*
 * Platform-bus bus-off recovery backoff (pure, HAL-free, no heap, header-only static inline
 * like hal/can_timing.h). The board CAN port (cubemx/User/can_port_g4.c) feeds it the
 * millisecond tick; hal/can.h item 6 is the contract: recovery is automatic, never waits on
 * another node and never stays off for good.
 *
 * Policy (D-139 item 1: cap 2 s on the platform bus; the first step is PROVISIONAL):
 *  - the first bus-off of a run waits CAN_RECOVERY_FIRST_MS before the restart;
 *  - each further bus-off that comes before the node has run CAN_RECOVERY_CAP_MS without one
 *    doubles the wait, up to CAN_RECOVERY_CAP_MS;
 *  - a run of CAN_RECOVERY_CAP_MS without bus-off starts the next episode at the first step.
 * The board restart resets the controller, so it integrates on 11 recessive bits instead of
 * the ISO 11898-1 bus-off recovery of 128 x 11 recessive bits. That recovery takes 2.8 ms on an
 * idle 500 kbit/s bus and roughly 128 frames (about 32-60 ms) on a fully loaded one; the first
 * wait of 100 ms covers both, so the bus is protected as the standard intends.
 *
 * Time is a free-running uint32_t millisecond counter; every comparison uses the unsigned
 * difference, so the 49.7 day wrap is harmless.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_RECOVERY_FIRST_MS 100u  /* PROVISIONAL, tuned on the HIL bench (D-139 item 3) */
#define CAN_RECOVERY_CAP_MS 2000u   /* D-139 item 1 */

typedef struct {
    bool off;            /* bus-off seen, restart not yet done */
    bool ran_once;       /* a restart happened since can_recovery_reset() */
    uint32_t since_ms;   /* off: when the bus-off was seen; else: when the last restart ran */
    uint32_t wait_ms;    /* backoff of the current (or last) episode */
    uint32_t episodes;   /* bus-off episodes since can_recovery_reset(), saturating */
} can_recovery_t;

static inline void can_recovery_reset(can_recovery_t* r)
{
    r->off = false;
    r->ran_once = false;
    r->since_ms = 0u;
    r->wait_ms = 0u;
    r->episodes = 0u;
}

/* A bus-off was seen at now_ms. Repeated calls during one episode change nothing. */
static inline void can_recovery_on_bus_off(can_recovery_t* r, uint32_t now_ms)
{
    if (!r->off) {
        uint32_t wait = CAN_RECOVERY_FIRST_MS;

        if (r->ran_once && ((now_ms - r->since_ms) < CAN_RECOVERY_CAP_MS)) {
            /* back-to-back episode: double the last wait, capped */
            wait = (r->wait_ms >= (CAN_RECOVERY_CAP_MS / 2u)) ? CAN_RECOVERY_CAP_MS
                                                              : (r->wait_ms * 2u);
            if (wait < CAN_RECOVERY_FIRST_MS) {
                wait = CAN_RECOVERY_FIRST_MS;
            }
        }
        r->off = true;
        r->since_ms = now_ms;
        r->wait_ms = wait;
        if (r->episodes < UINT32_MAX) {
            r->episodes++;
        }
    }
}

/* True when the controller is bus-off and its wait has elapsed at now_ms. */
static inline bool can_recovery_due(const can_recovery_t* r, uint32_t now_ms)
{
    return r->off && ((now_ms - r->since_ms) >= r->wait_ms);
}

/* The restart ran at now_ms (whether or not it succeeded: a failed one is a new bus-off). */
static inline void can_recovery_restarted(can_recovery_t* r, uint32_t now_ms)
{
    r->off = false;
    r->ran_once = true;
    r->since_ms = now_ms;
}

#ifdef __cplusplus
}
#endif

#endif /* HAL_CAN_RECOVERY_H */
