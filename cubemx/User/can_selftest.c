/*
 * FDCAN1 internal-loopback bring-up test of the G474 CAN port (T13 hal/can), see can_selftest.h.
 * It drives the real hal/can.h port with the generated platform IDs. Steps (bit n of `passed`):
 *  0 start: internal loopback, hal_can_init() true, TEST.LBCK and CCCR.MON set, no CAN fault
 *  1 safety class: 0x020 sent, received through FIFO 0 with its data, QM class empty
 *  2 QM class: 0x120 sent, received through FIFO 1, safety class empty
 *  3 filters: the node's own TX IDs (0x023, 0x082), an extended and a remote frame of 0x020
 *    (written straight to the HAL, bypassing the port) are all rejected in hardware; the port
 *    refuses to send extended, remote and FD frames
 *  4 stale TX: a cancel request on the idle elements first (must not kill a later frame), then
 *    0x081 and 0x020 twice back to back: the older 0x020 is cancelled, the bus carries 0x081
 *    and the newer 0x020 only
 *  5 TX full: three pending frames fill the three TX elements, a fourth is refused at once
 *  6 RX blocking: four frames into the three-element FIFO 0 without polling: the three oldest
 *    are kept, the newest is lost and counted
 *  7 counters: no bus-off, no restart, nothing lost in the QM class
 *  8 restart: CCCR.INIT set behind the port's back (what a bus-off does): the port reports it
 *    off at once, restarts after the first backoff (100 ms), a second stop within 2 s waits the
 *    doubled 200 ms; frames still pending at the stop never arrive; and after each restart the controller is back in loopback with empty TX
 *    and RX and passes the step 1 frame again; the restart's cycle count is recorded
 */
#include "can_selftest.h"

#include "boot_checks.h"
#include "can_port_g4.h"
#include "hal/can.h"
#include "hal/can_recovery.h"
#include "main.h"
#include "platform.h"

#include <stdbool.h>
#include <stddef.h>

/* Built only with SAFETY_FDCAN_LOOPBACK_TEST (cubemx/CMakeLists.txt); CI scans it with the macro. */
#if defined(SAFETY_FDCAN_LOOPBACK_TEST)

#define SELFTEST_WAIT_MS 5u
#define CAN_SELFTEST_TX_ELEMENTS 3u /* RM0440: fixed G4 message RAM */ /* a classic 8-byte frame takes about 0.25 ms at 500 kbit/s */

volatile can_selftest_result_t can_selftest_result;

static uint32_t s_max_cycles;
static uint32_t s_restart_cycles;

static void cycle_counter_start(void)
{
    // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
    DWT->CYCCNT = 0u;
    // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void note_cycles(uint32_t dt)
{
    if (dt > s_max_cycles) {
        s_max_cycles = dt;
    }
}

static hal_can_send_t timed_send(const hal_can_frame_t* f)
{
    // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
    const uint32_t t0 = DWT->CYCCNT;
    const hal_can_send_t r = hal_can_send(f);
    // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
    const uint32_t t1 = DWT->CYCCNT;

    note_cycles(t1 - t0);
    return r;
}

static hal_can_frame_t make(uint32_t id, uint8_t tag)
{
    hal_can_frame_t f = {0};
    uint32_t i;

    f.id = id;
    f.dlc = HAL_CAN_MAX_DLC;
    for (i = 0u; i < HAL_CAN_MAX_DLC; i++) {
        f.data[i] = (uint8_t)(tag + (uint8_t)i);
    }
    return f;
}

static bool same(const hal_can_frame_t* a, const hal_can_frame_t* b)
{
    bool eq = (a->id == b->id) && (a->dlc == b->dlc) && !a->extended && !a->rtr && !a->fd;
    uint32_t i;

    for (i = 0u; eq && (i < HAL_CAN_MAX_DLC); i++) {
        eq = (a->data[i] == b->data[i]);
    }
    return eq;
}

/* Bounded: every pending TX element done (sent or cancelled), then 1 ms for the RX store. */
static bool wait_tx_idle(void)
{
    const uint32_t t0 = HAL_GetTick();

    while ((hfdcan1.Instance->TXBRP != 0u) && ((HAL_GetTick() - t0) < SELFTEST_WAIT_MS)) {
    }
    HAL_Delay(1u);
    return hfdcan1.Instance->TXBRP == 0u;
}

static bool wait_rx(hal_can_rx_class_t c, hal_can_frame_t* f)
{
    const uint32_t t0 = HAL_GetTick();
    bool got = false;

    while (!got && ((HAL_GetTick() - t0) < SELFTEST_WAIT_MS)) {
        got = hal_can_poll(c, f);
    }
    return got;
}

static bool both_empty(void)
{
    hal_can_frame_t f;

    return !hal_can_poll(HAL_CAN_RX_SAFETY, &f) && !hal_can_poll(HAL_CAN_RX_QM, &f);
}

static bool step_start(void)
{
    can_port_g4_use_internal_loopback();
    return hal_can_init() && ((hfdcan1.Instance->TEST & FDCAN_TEST_LBCK) != 0u) &&
           ((hfdcan1.Instance->CCCR & FDCAN_CCCR_MON) != 0u) && !boot_can_fault();
}

static bool step_class(uint32_t id, hal_can_rx_class_t yes, hal_can_rx_class_t no)
{
    const hal_can_frame_t tx = make(id, 0x10u);
    hal_can_frame_t rx;
    bool ok = (timed_send(&tx) == HAL_CAN_SEND_OK) && wait_rx(yes, &rx) && same(&rx, &tx);

    return ok && !hal_can_poll(no, &rx) && wait_tx_idle() && both_empty();
}

static bool step_safety(void)
{
    return step_class(PLATFORM_EKF_LEAN_FRAME_ID, HAL_CAN_RX_SAFETY, HAL_CAN_RX_QM);
}

static bool step_qm(void)
{
    return step_class(PLATFORM_SAFETY_REQUEST_FRAME_ID, HAL_CAN_RX_QM, HAL_CAN_RX_SAFETY);
}

static bool raw_send(uint32_t id_type, uint32_t frame_type)
{
    FDCAN_TxHeaderTypeDef hdr;
    const uint8_t data[HAL_CAN_MAX_DLC] = {0};

    hdr.Identifier = PLATFORM_EKF_LEAN_FRAME_ID;
    hdr.IdType = id_type;
    hdr.TxFrameType = frame_type;
    hdr.DataLength = FDCAN_DLC_BYTES_8;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch = FDCAN_BRS_OFF;
    hdr.FDFormat = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker = 0u;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, data) == HAL_OK;
}

static bool step_filter(void)
{
    const hal_can_frame_t own_status = make(PLATFORM_SAFETY_WARNING_STATUS_FRAME_ID, 0x20u);
    const hal_can_frame_t own_hb = make(PLATFORM_HEARTBEAT_SAFETY_FRAME_ID, 0x30u);
    hal_can_frame_t bad = make(PLATFORM_EKF_LEAN_FRAME_ID, 0x40u);
    bool ok = (timed_send(&own_status) == HAL_CAN_SEND_OK) &&
              (timed_send(&own_hb) == HAL_CAN_SEND_OK) && wait_tx_idle() && both_empty();

    ok = ok && raw_send(FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME) &&
         raw_send(FDCAN_STANDARD_ID, FDCAN_REMOTE_FRAME) && wait_tx_idle() && both_empty();
    bad.extended = true;
    ok = ok && (timed_send(&bad) == HAL_CAN_SEND_BAD_ARGUMENT);
    bad.extended = false;
    bad.rtr = true;
    ok = ok && (timed_send(&bad) == HAL_CAN_SEND_BAD_ARGUMENT);
    bad.rtr = false;
    bad.fd = true;
    ok = ok && (timed_send(&bad) == HAL_CAN_SEND_BAD_ARGUMENT);
    return ok && wait_tx_idle() && both_empty();
}

static bool step_replace(void)
{
    const hal_can_frame_t hb = make(PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, 0x50u);
    const hal_can_frame_t old_lean = make(PLATFORM_EKF_LEAN_FRAME_ID, 0x60u);
    const hal_can_frame_t new_lean = make(PLATFORM_EKF_LEAN_FRAME_ID, 0x70u);
    can_port_g4_stats_t before;
    can_port_g4_stats_t after;
    hal_can_frame_t rx;
    bool ok;

    /* A cancel request on idle elements must not stay latched and kill the next frame (the
     * port refuses a send into an element whose request still reads set). */
    hfdcan1.Instance->TXBCR = (1UL << CAN_SELFTEST_TX_ELEMENTS) - 1UL;
    can_port_g4_stats(&before);
    /* hb occupies the bus for about 0.25 ms, so old_lean is still pending when new_lean comes. */
    ok = (timed_send(&hb) == HAL_CAN_SEND_OK) && (timed_send(&old_lean) == HAL_CAN_SEND_OK) &&
         (timed_send(&new_lean) == HAL_CAN_SEND_OK);
    can_port_g4_stats(&after);
    ok = ok && (after.tx_cancelled == (before.tx_cancelled + 1u)) && wait_tx_idle();
    ok = ok && hal_can_poll(HAL_CAN_RX_SAFETY, &rx) && same(&rx, &hb);
    ok = ok && hal_can_poll(HAL_CAN_RX_SAFETY, &rx) && same(&rx, &new_lean);
    return ok && both_empty();
}

static bool step_tx_full(void)
{
    const hal_can_frame_t a = make(PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, 0x80u);
    const hal_can_frame_t b = make(PLATFORM_EKF_LEAN_FRAME_ID, 0x90u);
    const hal_can_frame_t c = make(PLATFORM_EKF_FRICTION_MASS_FRAME_ID, 0xA0u);
    const hal_can_frame_t d = make(PLATFORM_SAFETY_REQUEST_FRAME_ID, 0xB0u);
    hal_can_frame_t rx;
    bool ok = (timed_send(&a) == HAL_CAN_SEND_OK) && (timed_send(&b) == HAL_CAN_SEND_OK) &&
              (timed_send(&c) == HAL_CAN_SEND_OK) && (timed_send(&d) == HAL_CAN_SEND_FIFO_FULL);

    ok = ok && wait_tx_idle();
    ok = ok && hal_can_poll(HAL_CAN_RX_SAFETY, &rx) && same(&rx, &a);
    ok = ok && hal_can_poll(HAL_CAN_RX_SAFETY, &rx) && same(&rx, &b);
    ok = ok && hal_can_poll(HAL_CAN_RX_SAFETY, &rx) && same(&rx, &c);
    return ok && both_empty();
}

static bool step_rx_blocking(void)
{
    const uint32_t lost_before = hal_can_rx_lost(HAL_CAN_RX_SAFETY);
    hal_can_frame_t sent[4];
    hal_can_frame_t rx;
    uint32_t i;
    bool ok = true;

    for (i = 0u; ok && (i < 4u); i++) {
        sent[i] = make(PLATFORM_EKF_LEAN_FRAME_ID, (uint8_t)(0xC0u + (uint8_t)(i * 0x10u)));
        ok = (timed_send(&sent[i]) == HAL_CAN_SEND_OK) && wait_tx_idle(); /* one at a time */
    }
    for (i = 0u; ok && (i < 3u); i++) {
        ok = hal_can_poll(HAL_CAN_RX_SAFETY, &rx) && same(&rx, &sent[i]);
    }
    return ok && both_empty() && (hal_can_rx_lost(HAL_CAN_RX_SAFETY) > lost_before);
}

static bool step_counters(void)
{
    can_port_g4_stats_t s;

    can_port_g4_stats(&s);
    return (hal_can_bus_off_count() == 0u) && (s.restarts == 0u) &&
           (hal_can_rx_lost(HAL_CAN_RX_QM) == 0u) && !boot_can_fault();
}

/* Stops the controller, then polls (IWDG refreshed) until the port has restarted it. */
static bool restart_once(uint32_t expected_wait_ms)
{
    can_port_g4_stats_t before;
    can_port_g4_stats_t s;
    hal_can_frame_t rx;
    const uint32_t off_before = hal_can_bus_off_count();
    const uint32_t t0 = HAL_GetTick();
    uint32_t elapsed = 0u;
    bool restarted = false;
    bool ok;

    const hal_can_frame_t q1 = make(PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, 0xD0u);
    const hal_can_frame_t q2 = make(PLATFORM_EKF_LEAN_FRAME_ID, 0xE0u);
    const hal_can_frame_t q3 = make(PLATFORM_EKF_FRICTION_MASS_FRAME_ID, 0xF0u);

    can_port_g4_stats(&before);
    /* Three frames queued, then the stop at once: at least two are still pending, and none of
     * them may ever arrive after the restart (no stale frame survives a bus-off). */
    ok = (timed_send(&q1) == HAL_CAN_SEND_OK) && (timed_send(&q2) == HAL_CAN_SEND_OK) &&
         (timed_send(&q3) == HAL_CAN_SEND_OK);
    SET_BIT(hfdcan1.Instance->CCCR, FDCAN_CCCR_INIT);
    ok = ok && (hfdcan1.Instance->TXBRP != 0u);
    ok = ok && !hal_can_poll(HAL_CAN_RX_SAFETY, &rx) && (hal_can_bus_off_count() == (off_before + 1u));
    while (ok && !restarted && ((HAL_GetTick() - t0) < (expected_wait_ms + CAN_RECOVERY_FIRST_MS))) {
        // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
        const uint32_t c0 = DWT->CYCCNT;
        uint32_t c1;

        (void)HAL_IWDG_Refresh(&hiwdg);
        (void)hal_can_poll(HAL_CAN_RX_SAFETY, &rx);
        // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
        c1 = DWT->CYCCNT;
        can_port_g4_stats(&s);
        if (s.restarts > before.restarts) {
            restarted = true;
            elapsed = HAL_GetTick() - t0;
            if ((c1 - c0) > s_restart_cycles) {
                s_restart_cycles = c1 - c0;
            }
        }
    }
    ok = ok && restarted && (elapsed >= expected_wait_ms) && (s.restart_failures == before.restart_failures);
    HAL_Delay(2u); /* a stale frame would have arrived by now */
    ok = ok && ((hfdcan1.Instance->TEST & FDCAN_TEST_LBCK) != 0u) &&
         ((hfdcan1.Instance->CCCR & (FDCAN_CCCR_MON | FDCAN_CCCR_INIT)) == FDCAN_CCCR_MON) &&
         (hfdcan1.Instance->TXBRP == 0u) && !boot_can_fault() && both_empty();
    return ok && step_safety();
}

static bool step_restart(void)
{
    return restart_once(CAN_RECOVERY_FIRST_MS) && restart_once(2u * CAN_RECOVERY_FIRST_MS);
}

void can_selftest_run(void)
{
    static bool (*const steps[])(void) = {step_start,   step_safety,      step_qm,
                                          step_filter,  step_replace,     step_tx_full,
                                          step_rx_blocking, step_counters, step_restart};
    can_port_g4_stats_t s;
    uint32_t passed = 0u;
    uint32_t i;
    bool ok = true;

    can_selftest_result.magic = CAN_SELFTEST_MAGIC;
    can_selftest_result.state = CAN_SELFTEST_STATE_RUNNING;
    s_max_cycles = 0u;
    s_restart_cycles = 0u;
    cycle_counter_start();
    for (i = 0u; ok && (i < (sizeof(steps) / sizeof(steps[0]))); i++) {
        (void)HAL_IWDG_Refresh(&hiwdg);
        ok = steps[i]();
        if (ok) {
            passed |= ((uint32_t)1u << i);
        }
    }
    can_port_g4_stats(&s);
    can_selftest_result.passed = passed;
    can_selftest_result.tx_accepted = s.tx_accepted;
    can_selftest_result.tx_cancelled = s.tx_cancelled;
    can_selftest_result.tx_refused_full = s.tx_refused_full;
    can_selftest_result.rx_safety = s.rx_frames[HAL_CAN_RX_SAFETY];
    can_selftest_result.rx_qm = s.rx_frames[HAL_CAN_RX_QM];
    can_selftest_result.rx_lost_safety = hal_can_rx_lost(HAL_CAN_RX_SAFETY);
    can_selftest_result.bus_off = hal_can_bus_off_count();
    can_selftest_result.max_send_cycles = s_max_cycles;
    can_selftest_result.restart_cycles = s_restart_cycles;
    can_selftest_result.state = CAN_SELFTEST_STATE_DONE;
    (void)HAL_IWDG_Refresh(&hiwdg);
}

#endif /* SAFETY_FDCAN_LOOPBACK_TEST */
