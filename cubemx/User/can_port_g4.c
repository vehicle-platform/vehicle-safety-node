/* STM32G474 FDCAN1 implementation of hal/can.h (T13 hal/can), see can_port_g4.h. */
#include "can_port_g4.h"

#include "boot_checks.h"
#include "hal/can_recovery.h"
#include "main.h"
#include "platform.h"

#include <stddef.h>

#if defined(SAFETY_FDCAN_LOOPBACK_TEST) && defined(SAFETY_BOOT_START_FDCAN)
#error "the loopback self-test and the boot start of FDCAN1 are exclusive"
#endif

/* The G4 HAL DLC codes 0..8 are the byte counts (FD codes 9..15 never reach a classic node). */
_Static_assert(FDCAN_DLC_BYTES_8 == 8u, "G4 HAL DLC code is the byte count");
_Static_assert(HAL_CAN_MAX_DLC == 8u, "classic CAN payload");

#define CAN_PORT_TX_ELEMENTS 3u     /* RM0440: fixed G4 message RAM */
#define CAN_PORT_STD_FILTERS 4u     /* the .ioc StdFiltersNbr */
#define CAN_PORT_STD_ID_MAX 0x7FFu
#define CAN_PORT_RX_COPY_BYTES 64u  /* HAL_FDCAN_GetRxMessage copies by DLC code, up to 64 */

typedef struct {
    uint32_t id;
    uint32_t fifo; /* FDCAN_FILTER_TO_RXFIFO0 / _RXFIFO1 */
} can_port_filter_t;


static bool s_initialised;
static bool s_started;
static uint32_t s_tx_id[CAN_PORT_TX_ELEMENTS]; /* valid while the element's TXBRP bit is set */
static uint32_t s_rx_lost[HAL_CAN_RX_CLASS_COUNT];
static can_recovery_t s_recovery;
static can_port_g4_stats_t s_stats;

static void inc_sat(uint32_t* v)
{
    if (*v < UINT32_MAX) {
        (*v)++;
    }
}

#if defined(SAFETY_FDCAN_LOOPBACK_TEST)
static bool s_loopback;

void can_port_g4_use_internal_loopback(void)
{
    s_loopback = true;
}

static uint32_t init_mode(void)
{
    return s_loopback ? FDCAN_MODE_INTERNAL_LOOPBACK : FDCAN_MODE_NORMAL;
}
#else
static uint32_t init_mode(void)
{
    return FDCAN_MODE_NORMAL;
}
#endif

static bool layout_ok(void)
{
    // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
    return (hfdcan1.Instance == FDCAN1) && (hfdcan1.Init.FrameFormat == FDCAN_FRAME_CLASSIC) &&
           (hfdcan1.Init.StdFiltersNbr == CAN_PORT_STD_FILTERS) && (hfdcan1.Init.ExtFiltersNbr == 0u);
}

static bool config_filters(void)
{
    /* hal/can.h item 1: the four platform-bus IDs this node receives, from gen/c/safety. */
    static const can_port_filter_t k_filters[CAN_PORT_STD_FILTERS] = {
        {PLATFORM_EKF_LEAN_FRAME_ID, FDCAN_FILTER_TO_RXFIFO0},
        {PLATFORM_EKF_FRICTION_MASS_FRAME_ID, FDCAN_FILTER_TO_RXFIFO0},
        {PLATFORM_HEARTBEAT_RT_CORE_FRAME_ID, FDCAN_FILTER_TO_RXFIFO0},
        {PLATFORM_SAFETY_REQUEST_FRAME_ID, FDCAN_FILTER_TO_RXFIFO1},
    };
    bool ok = true;
    uint32_t i;

    for (i = 0u; ok && (i < CAN_PORT_STD_FILTERS); i++) {
        FDCAN_FilterTypeDef f;

        f.IdType = FDCAN_STANDARD_ID;
        f.FilterIndex = i;
        f.FilterType = FDCAN_FILTER_DUAL;
        f.FilterConfig = k_filters[i].fifo;
        f.FilterID1 = k_filters[i].id;
        f.FilterID2 = k_filters[i].id;
        ok = (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) == HAL_OK);
    }
    if (ok) {
        ok = (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                           FDCAN_REJECT_REMOTE) == HAL_OK) &&
             (HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING) == HAL_OK) &&
             (HAL_FDCAN_ConfigRxFifoOverwrite(&hfdcan1, FDCAN_RX_FIFO1, FDCAN_RX_FIFO_BLOCKING) == HAL_OK);
    }
    return ok;
}

/* Read-back: the controller really runs its TX elements as a queue (TXBC.TFQM). */
static bool tx_queue_mode_ok(void)
{
    return (hfdcan1.Instance->TXBC & FDCAN_TXBC_TFQM) != 0u;
}

static bool reset_state_ok(void)
{
    const uint32_t cccr = hfdcan1.Instance->CCCR;

    return ((cccr & FDCAN_CCCR_INIT) != 0u) && ((cccr & FDCAN_CCCR_CSA) == 0u);
}

/* Off: bus-off, INIT set while started, or a TX queue that reads full with nothing pending (a
 * controller state no send can leave; the restart clears it). */
static bool controller_off(void)
{
    const uint32_t txfqs = hfdcan1.Instance->TXFQS;

    return ((hfdcan1.Instance->PSR & FDCAN_PSR_BO) != 0u) ||
           ((hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT) != 0u) ||
           (((txfqs & FDCAN_TXFQS_TFQF) != 0u) && (hfdcan1.Instance->TXBRP == 0u));
}

/* Reset the peripheral through RCC (empties both RX FIFOs and every pending TX element), then
 * init, filters and the checked start. Used by hal_can_init() and by the bus-off restart. */
static bool bring_up(void)
{
    bool ok = false;
    uint32_t i;

    s_started = false;
    for (i = 0u; i < CAN_PORT_TX_ELEMENTS; i++) {
        s_tx_id[i] = 0u;
    }
    if (layout_ok()) {
        /* The RCC reset is shared by FDCAN1/2/3 and the FDCAN_CKDIV divider; only FDCAN1 is used
         * on this node and HAL_FDCAN_Init rewrites CKDIV. A second instance needs a new design. */
        // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
        __HAL_RCC_FDCAN_FORCE_RESET();
        // cppcheck-suppress misra-c2012-11.4 ; DEV-006: register access through the CMSIS peripheral macros / linker-symbol addresses
        __HAL_RCC_FDCAN_RELEASE_RESET();
        hfdcan1.Init.Mode = init_mode();
        /* Tx queue, not Tx FIFO: the M_CAN transmit cancellation (TXBCR, hal/can.h item 3) is
         * specified for the queue only. The queue sends the lowest pending ID first. Set here so
         * it holds whatever the .ioc says (the .ioc still reads FIFO; align it on regeneration). */
        hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_QUEUE_OPERATION;
        /* After the reset CCCR must read INIT = 1, CSA = 0; then both polling waits inside
         * HAL_FDCAN_Init exit on their first test and the restart never blocks (hal/can.h: no
         * call waits). Anything else fails this restart; the next backoff tries again. */
        if (reset_state_ok() && (HAL_FDCAN_Init(&hfdcan1) == HAL_OK) && tx_queue_mode_ok() &&
            config_filters()) {
            /* Kernel clock and NBTP read-back against PLATFORM_BITRATE; a mismatch leaves the
             * controller stopped and boot_can_fault() true (no reset, D-042 fallback). */
            ok = (boot_fdcan_start(&hfdcan1, BOOT_FDCAN1_EXPECTED_BPS) == HAL_OK);
        }
    }
    s_started = ok;
    return ok;
}

/* hal/can.h item 6: notice a bus-off (or a stopped controller) and restart after the backoff. */
static void service(void)
{
    const uint32_t now = HAL_GetTick();

    if (!s_recovery.off && (!s_started || controller_off())) {
        s_started = false;
        can_recovery_on_bus_off(&s_recovery, now);
    }
    if (can_recovery_due(&s_recovery, now)) {
        inc_sat(&s_stats.restarts);
        if (!bring_up()) {
            inc_sat(&s_stats.restart_failures);
        }
        can_recovery_restarted(&s_recovery, now);
    }
}

bool hal_can_init(void)
{
    uint32_t c;

    s_stats = (can_port_g4_stats_t){0};
    for (c = 0u; c < (uint32_t)HAL_CAN_RX_CLASS_COUNT; c++) {
        s_rx_lost[c] = 0u;
    }
    can_recovery_reset(&s_recovery);
    s_initialised = bring_up();
    return s_initialised;
}

static bool frame_sendable(const hal_can_frame_t* frame)
{
    return (frame != NULL) && (frame->dlc <= HAL_CAN_MAX_DLC) && !frame->extended && !frame->rtr &&
           !frame->fd && (frame->id <= CAN_PORT_STD_ID_MAX);
}

static hal_can_send_t queue_frame(const hal_can_frame_t* frame)
{
    FDCAN_TxHeaderTypeDef hdr;
    const uint32_t pending = hfdcan1.Instance->TXBRP;
    uint32_t cancel = 0u;
    uint32_t i;
    hal_can_send_t r = HAL_CAN_SEND_FIFO_FULL;

    /* hal/can.h item 3: never let an older frame of the same ID go out after this one. */
    for (i = 0u; i < CAN_PORT_TX_ELEMENTS; i++) {
        const uint32_t bit = (uint32_t)1u << i;

        if (((pending & bit) != 0u) && (s_tx_id[i] == frame->id)) {
            cancel |= bit;
        }
    }
    if (cancel != 0u) {
        hfdcan1.Instance->TXBCR = cancel;
        inc_sat(&s_stats.tx_cancelled);
    }
    if ((hfdcan1.Instance->TXFQS & FDCAN_TXFQS_TFQF) == 0u) {
        const uint32_t put = (hfdcan1.Instance->TXFQS & FDCAN_TXFQS_TFQPI_Msk) >> FDCAN_TXFQS_TFQPI_Pos;

        hdr.Identifier = frame->id;
        hdr.IdType = FDCAN_STANDARD_ID;
        hdr.TxFrameType = FDCAN_DATA_FRAME;
        hdr.DataLength = (uint32_t)frame->dlc;
        hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        hdr.BitRateSwitch = FDCAN_BRS_OFF;
        hdr.FDFormat = FDCAN_CLASSIC_CAN;
        hdr.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        hdr.MessageMarker = 0u;
        /* A cancel of a pending element normally finishes within a few cycles and frees it, so
         * the queue may hand that element back as `put` (fine: TXBCR is cleared with TXBRP). If
         * a cancel request still reads latched on the element (it finished transmitting between
         * the TXBRP read and the request), it could cancel the frame put into it: refuse
         * (counted, never retried) instead of losing the frame silently. */
        if ((put < CAN_PORT_TX_ELEMENTS) &&
            ((hfdcan1.Instance->TXBCR & ((uint32_t)1u << put)) == 0u) &&
            (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, frame->data) == HAL_OK)) {
            s_tx_id[put] = frame->id;
            r = HAL_CAN_SEND_OK;
        }
    }
    return r;
}

hal_can_send_t hal_can_send(const hal_can_frame_t* frame)
{
    hal_can_send_t r;

    if (!s_initialised) {
        r = HAL_CAN_SEND_NOT_INITIALISED;
    } else if (!frame_sendable(frame)) {
        r = HAL_CAN_SEND_BAD_ARGUMENT;
    } else {
        service();
        r = s_started ? queue_frame(frame) : HAL_CAN_SEND_BUS_OFF;
    }
    if (r == HAL_CAN_SEND_OK) {
        inc_sat(&s_stats.tx_accepted);
    } else if (r == HAL_CAN_SEND_FIFO_FULL) {
        inc_sat(&s_stats.tx_refused_full);
    } else {
        inc_sat(&s_stats.tx_refused_other);
    }
    return r;
}

bool hal_can_poll(hal_can_rx_class_t rx_class, hal_can_frame_t* frame)
{
    bool got = false;

    if (s_initialised && (frame != NULL) && ((uint32_t)rx_class < (uint32_t)HAL_CAN_RX_CLASS_COUNT)) {
        service();
        if (s_started) {
            const bool safety = (rx_class == HAL_CAN_RX_SAFETY);
            const uint32_t lost_bit = safety ? FDCAN_IR_RF0L : FDCAN_IR_RF1L;
            const uint32_t fill = safety ? (hfdcan1.Instance->RXF0S & FDCAN_RXF0S_F0FL)
                                         : (hfdcan1.Instance->RXF1S & FDCAN_RXF1S_F1FL);
            FDCAN_RxHeaderTypeDef hdr;
            uint8_t data[CAN_PORT_RX_COPY_BYTES];

            if ((hfdcan1.Instance->IR & lost_bit) != 0u) {
                hfdcan1.Instance->IR = lost_bit; /* write 1 to clear */
                inc_sat(&s_rx_lost[rx_class]);
            }
            if ((fill > 0u) &&
                (HAL_FDCAN_GetRxMessage(&hfdcan1, safety ? FDCAN_RX_FIFO0 : FDCAN_RX_FIFO1, &hdr, data) ==
                 HAL_OK)) {
                uint32_t i;

                frame->id = hdr.Identifier;
                frame->extended = (hdr.IdType == FDCAN_EXTENDED_ID);
                frame->rtr = (hdr.RxFrameType == FDCAN_REMOTE_FRAME);
                frame->fd = (hdr.FDFormat == FDCAN_FD_CAN);
                frame->dlc = (hdr.DataLength > HAL_CAN_MAX_DLC) ? (uint8_t)HAL_CAN_MAX_DLC
                                                                 : (uint8_t)hdr.DataLength;
                for (i = 0u; i < HAL_CAN_MAX_DLC; i++) {
                    frame->data[i] = (i < frame->dlc) ? data[i] : 0u;
                }
                inc_sat(&s_stats.rx_frames[rx_class]);
                got = true;
            }
        }
    }
    return got;
}

uint32_t hal_can_rx_lost(hal_can_rx_class_t rx_class)
{
    return ((uint32_t)rx_class < (uint32_t)HAL_CAN_RX_CLASS_COUNT) ? s_rx_lost[rx_class] : 0u;
}

uint32_t hal_can_bus_off_count(void)
{
    return s_recovery.episodes;
}

void can_port_g4_stats(can_port_g4_stats_t* stats)
{
    if (stats != NULL) {
        *stats = s_stats;
    }
}

