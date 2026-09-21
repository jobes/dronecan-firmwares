#include "dronecan_port_stm32_fdcan.h"

#include <string.h>

#include "dronecan.h"
#include "dronecan_fdcan_timing.h"
#include "dronecan_iwdg.h"
#include "dronecan_unique_id.h"
#include "fdcan.h"
#include "msgs/msg_node_status.h"

#define DRONECAN_FDCAN hfdcan1

static uint32_t dlc_to_bytes(uint32_t dlc)
{
    static const uint8_t map[7] = {12U, 16U, 20U, 24U, 32U, 48U, 64U};

    if (dlc <= 8U)
    {
        return dlc;
    }
    const uint32_t index = dlc - 9U;
    return (index < 7U) ? (uint32_t)map[index] : 64U;
}

static uint32_t bytes_to_dlc(uint8_t len)
{
    if (len <= 8U)
    {
        return len;
    }
    if (len <= 12U)
    {
        return FDCAN_DLC_BYTES_12;
    }
    if (len <= 16U)
    {
        return FDCAN_DLC_BYTES_16;
    }
    if (len <= 20U)
    {
        return FDCAN_DLC_BYTES_20;
    }
    if (len <= 24U)
    {
        return FDCAN_DLC_BYTES_24;
    }
    if (len <= 32U)
    {
        return FDCAN_DLC_BYTES_32;
    }
    if (len <= 48U)
    {
        return FDCAN_DLC_BYTES_48;
    }
    return FDCAN_DLC_BYTES_64;
}

/* vendor_specific_status_code layout: bits 15..12 reset reason, bits 11..0 failing
 * port_init() line. 0 means nothing was recorded. The codes are part of the bus
 * interface (a GCS may decode them), so they are never renumbered.
 * 4 = IWDG is what a node that froze has to be able to tell us. */
#define DRONECAN_STATUS_RESET_SHIFT 12U
#define DRONECAN_STATUS_LINE_MASK 0x0FFFU

#define DRONECAN_RESET_UNKNOWN 0U
#define DRONECAN_RESET_POWER 1U    /* BOR or POR/PDR */
#define DRONECAN_RESET_PIN 2U      /* external NRST */
#define DRONECAN_RESET_SOFTWARE 3U /* NVIC_SystemReset: RestartNode, OTA handover */
#define DRONECAN_RESET_IWDG 4U
#define DRONECAN_RESET_WWDG 5U
#define DRONECAN_RESET_LOW_POWER 6U
#define DRONECAN_RESET_OPTION_BYTES 7U

static uint16_t s_reset_reason;
static bool s_reset_cause_captured;
/* Tx FIFO depth, measured while the FIFO is empty in port_init(). */
static uint32_t s_tx_fifo_depth;
/* Sticky failing port source line. The watchdog is armed before port_init(), so its
 * failure has to survive the clean status write at the end of port_init(). */
static uint16_t s_failed_line;
/* Data phase bit rate in force, 0 = the arbitration rate. Every FD frame the controller sends
 * gets its BRS bit from this. */
static uint32_t s_data_bitrate_bps;

/* One reset sets several flags - a cold boot sets PWR and usually PIN as well - so they
 * are read in priority order. Watchdog first (the interesting case), then the rest; PWR
 * outranks PIN because the pin is held low by the reset generator during power up. */
static uint16_t port_reset_reason(void)
{
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST))
    {
        return DRONECAN_RESET_IWDG;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST))
    {
        return DRONECAN_RESET_WWDG;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST))
    {
        return DRONECAN_RESET_LOW_POWER;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))
    {
        return DRONECAN_RESET_SOFTWARE;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PWRRST))
    {
        return DRONECAN_RESET_POWER;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))
    {
        return DRONECAN_RESET_PIN;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_OBLRST))
    {
        return DRONECAN_RESET_OPTION_BYTES;
    }
    return DRONECAN_RESET_UNKNOWN;
}

/* The reset flags are sticky, so consume them exactly once: afterwards s_reset_reason is
 * the only record of why this boot happened. Must run before the first
 * port_set_vendor_status(), so the reason is already part of that first value. */
static void port_capture_reset_cause(void)
{
    if (s_reset_cause_captured)
    {
        return;
    }
    s_reset_cause_captured = true;

    s_reset_reason = (uint16_t)(port_reset_reason() << DRONECAN_STATUS_RESET_SHIFT);
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

static void port_set_vendor_status(uint16_t line)
{
    const uint16_t effective = (s_failed_line != 0U) ? s_failed_line : line;

    dronecan_node_status_set_vendor_status_code(
        (uint16_t)(s_reset_reason | (effective & DRONECAN_STATUS_LINE_MASK)));
}

/* Nothing can be received any more, so report it on the bus (health CRITICAL plus the
 * failing line as vendor status) instead of looking alive and deaf, or hanging. */
static void port_init_failed(uint16_t line)
{
    s_failed_line = line;
    dronecan_node_status_set_health(DRONECAN_HEALTH_CRITICAL);
    port_set_vendor_status(line);
}

static void port_init(void)
{
    port_capture_reset_cause();

    FDCAN_FilterTypeDef filter;
    memset(&filter, 0, sizeof(filter));

    /* Accept every extended id into Rx FIFO 0. DroneCAN never uses standard ids. */
    filter.IdType = FDCAN_EXTENDED_ID;
    filter.FilterIndex = 0U;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0U;
    filter.FilterID2 = 0U;
    if (HAL_FDCAN_ConfigFilter(&DRONECAN_FDCAN, &filter) != HAL_OK)
    {
        port_init_failed(__LINE__);
        return;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(&DRONECAN_FDCAN, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        port_init_failed(__LINE__);
        return;
    }

    HAL_NVIC_SetPriority(TIM16_FDCAN_IT0_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);

    if (HAL_FDCAN_ActivateNotification(&DRONECAN_FDCAN,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                           FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF |
                                           FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING |
                                           FDCAN_IT_ERROR_LOGGING_OVERFLOW,
                                       0U) != HAL_OK)
    {
        port_init_failed(__LINE__);
        return;
    }

    if (HAL_FDCAN_Start(&DRONECAN_FDCAN) != HAL_OK)
    {
        port_init_failed(__LINE__);
        return;
    }

    /* Every element is free right after Start, so the free level is the depth. The G0
     * message RAM is hard-wired, there is no size register to read. */
    s_tx_fifo_depth = HAL_FDCAN_GetTxFifoFreeLevel(&DRONECAN_FDCAN);

    /* A clean init still has to report the reset reason: there is no failing line. */
    port_set_vendor_status(0U);
}

/* INIT takes a few CAN clock cycles, and a frame already on the wire is finished or dropped
 * first: the bound is what keeps a sleeping or dead controller from hanging the node. */
#define FDCAN_INIT_GUARD 200000U

/* NBTP, DBTP and TDCR are configuration registers: writing them needs INIT + CCE. The trip
 * through INIT stops the bus, which is the only way to change the timings of a running node;
 * the Tx FIFO, the filters and the interrupts are not touched by it. */
static bool config_enter(void)
{
    FDCAN_GlobalTypeDef *const reg = DRONECAN_FDCAN.Instance;

    SET_BIT(reg->CCCR, FDCAN_CCCR_INIT);
    for (uint32_t guard = 0U;
         ((reg->CCCR & FDCAN_CCCR_INIT) == 0U) && (guard < FDCAN_INIT_GUARD); guard++)
    {
    }
    if ((reg->CCCR & FDCAN_CCCR_INIT) == 0U)
    {
        /* Sleep or clock stop acknowledge: leave the controller as it was. */
        CLEAR_BIT(reg->CCCR, FDCAN_CCCR_INIT);
        return false;
    }

    SET_BIT(reg->CCCR, FDCAN_CCCR_CCE);
    return true;
}

static void config_leave(void)
{
    FDCAN_GlobalTypeDef *const reg = DRONECAN_FDCAN.Instance;

    CLEAR_BIT(reg->CCCR, FDCAN_CCCR_CCE);
    CLEAR_BIT(reg->CCCR, FDCAN_CCCR_INIT);
}

/* Kernel clock of FDCAN1, what the bit timing math needs. HAL_RCCEx_GetPeriphCLKFreq() answers
 * the same number but walks every peripheral of the clock tree (2.6 KB of Debug text here). */
static uint32_t port_fdcan_clock_hz(void)
{
    uint32_t source_hz;

    switch (READ_BIT(RCC->CCIPR2, RCC_CCIPR2_FDCANSEL))
    {
    case RCC_FDCANCLKSOURCE_PLL:
    {
        /* f(PLLQ) = f(PLL entry) * PLLN / (PLLM * PLLQ) */
        const uint32_t pllm = ((RCC->PLLCFGR & RCC_PLLCFGR_PLLM) >> RCC_PLLCFGR_PLLM_Pos) + 1U;
        const uint32_t plln = (RCC->PLLCFGR & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos;
        const uint32_t pllq = ((RCC->PLLCFGR & RCC_PLLCFGR_PLLQ) >> RCC_PLLCFGR_PLLQ_Pos) + 1U;
        const uint32_t entry_hz =
            (__HAL_RCC_GET_PLL_OSCSOURCE() == RCC_PLLSOURCE_HSE) ? HSE_VALUE : HSI_VALUE;

        source_hz = ((entry_hz / pllm) * plln) / pllq;
        break;
    }
    case RCC_FDCANCLKSOURCE_HSE:
        source_hz = HSE_VALUE;
        break;
    default:
        source_hz = HAL_RCC_GetPCLK1Freq();
        break;
    }

    return source_hz / ((FDCAN_CONFIG->CKDIV & FDCAN_CKDIV_PDIV_Msk) + 1U);
}

/* The arbitration rate, the rate the node's own attempts to be heard run at (see
 * dronecan_can_bitrate.h). A rate the controller's clock cannot divide exactly is refused: the
 * whole bus shares one timing, so a rounded one is not "close enough", it is a different bus.
 *
 * A wrong rate drives TEC to 248 and the hardware sets CCCR.INIT on the way into bus-off, with
 * the request that failed still pending. Both are dealt with here, because the caller switches
 * the rate to try the next one: a request that is still pending would be the next attempt's
 * frame, and a controller left in INIT would not transmit at all. Leaving INIT puts it back on
 * the bus, and it is accepted again after the 129 x 11 recessive bits a bus-off recovery needs,
 * which an idle bus provides right away. */
static bool port_set_bitrate(uint32_t bitrate_bps)
{
    FDCAN_GlobalTypeDef *const reg = DRONECAN_FDCAN.Instance;

    DroneCanFdcanNominalTiming timing;
    if (!dronecan_fdcan_nominal_timing(port_fdcan_clock_hz(), bitrate_bps, &timing))
    {
        return false;
    }

    const uint32_t nbtp = (((uint32_t)timing.nbrp - 1U) << FDCAN_NBTP_NBRP_Pos) |
                          (((uint32_t)timing.ntseg1 - 1U) << FDCAN_NBTP_NTSEG1_Pos) |
                          (((uint32_t)timing.ntseg2 - 1U) << FDCAN_NBTP_NTSEG2_Pos) |
                          (((uint32_t)timing.nsjw - 1U) << FDCAN_NBTP_NSJW_Pos);

    if (!config_enter())
    {
        return false;
    }

    /* Cancel whatever the previous rate left in the Tx FIFO, and wait for it: the transfer
     * behind such a frame is retried by the layer that asked for it. */
    reg->TXBCR = FDCAN_TXBCR_CR_Msk;
    for (uint32_t guard = 0U;
         ((reg->TXBRP & FDCAN_TXBRP_TRP_Msk) != 0U) && (guard < FDCAN_INIT_GUARD); guard++)
    {
    }

    reg->NBTP = nbtp;
    config_leave();
    return true;
}

/* Only the rates the clock can divide exactly are accepted, see dronecan_fdcan_timing.h. */
static bool port_set_data_bitrate(uint32_t bitrate_bps)
{
    FDCAN_GlobalTypeDef *const reg = DRONECAN_FDCAN.Instance;

    if (bitrate_bps == 0U)
    {
        /* Back to the arbitration rate: the global switch is enough, DBTP is not read while bit
         * rate switching is off. */
        CLEAR_BIT(reg->CCCR, FDCAN_CCCR_BRSE);
        s_data_bitrate_bps = 0U;
        return true;
    }

    DroneCanFdcanDataTiming timing;
    if (!dronecan_fdcan_data_timing(port_fdcan_clock_hz(), bitrate_bps, &timing))
    {
        return false;
    }

    const uint32_t dbtp = (((uint32_t)timing.dbrp - 1U) << FDCAN_DBTP_DBRP_Pos) |
                          (((uint32_t)timing.dtseg1 - 1U) << FDCAN_DBTP_DTSEG1_Pos) |
                          (((uint32_t)timing.dtseg2 - 1U) << FDCAN_DBTP_DTSEG2_Pos) |
                          (((uint32_t)timing.dsjw - 1U) << FDCAN_DBTP_DSJW_Pos) |
                          ((timing.tdco != 0U) ? FDCAN_DBTP_TDC : 0U);
    if (!config_enter())
    {
        return false;
    }

    reg->DBTP = dbtp;
    reg->TDCR = (uint32_t)timing.tdco << FDCAN_TDCR_TDCO_Pos;
    config_leave();

    /* Only now, with DBTP in force: switching before it would put the frames on the bus with
     * the old data timing. */
    SET_BIT(reg->CCCR, FDCAN_CCCR_BRSE);
    s_data_bitrate_bps = bitrate_bps;
    return true;
}

static DroneCanTxResult port_tx(const CanardCANFrame *frame)
{
    if (HAL_FDCAN_GetTxFifoFreeLevel(&DRONECAN_FDCAN) == 0U)
    {
        return DRONECAN_TX_BUSY;
    }

    FDCAN_TxHeaderTypeDef header;
    memset(&header, 0, sizeof(header));
    header.Identifier = frame->id & CANARD_CAN_EXT_ID_MASK;
    header.IdType = FDCAN_EXTENDED_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = bytes_to_dlc(frame->data_len);
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
#if CANARD_ENABLE_CANFD
    /* A configured data bit rate switches the data phase of this frame. */
    header.BitRateSwitch = (s_data_bitrate_bps != 0U) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    header.FDFormat = frame->canfd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
#else
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
#endif
    header.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    header.MessageMarker = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&DRONECAN_FDCAN, &header, (uint8_t *)frame->data) != HAL_OK)
    {
        return (HAL_FDCAN_GetError(&DRONECAN_FDCAN) == HAL_FDCAN_ERROR_FIFO_FULL) ? DRONECAN_TX_BUSY
                                                                                  : DRONECAN_TX_ERROR;
    }
    return DRONECAN_TX_OK;
}

/* HAL_GetTick() is 32 bit, so it wraps every 49.7 days. Without the accumulator the
 * periodic scheduler and every deadline in the core would see time jump backwards and
 * stop working until the next wrap: NodeStatus would go silent for 49.7 days.
 *
 * Safe to call from an interrupt as well as from the main loop: the update runs at most
 * once per millisecond behind a PRIMASK save/restore, and only the high half of
 * s_tick_wrap_us ever changes (the low half stays 0), so a reader can never observe a
 * torn timestamp whatever the interleaving. */
static volatile uint32_t s_last_ms;
static volatile uint64_t s_tick_wrap_us;

static uint64_t port_micros(void)
{
    uint32_t ms;
    uint32_t val;

    do
    {
        ms = HAL_GetTick();
        val = SysTick->VAL;
    } while (ms != HAL_GetTick());

    /* Signed difference: only a newer sample may update the state. Without it a caller
     * that sampled ms just before a wrap and then got preempted would undo the update
     * of whoever handled the wrap, and the next call would count it a second time. */
    if ((int32_t)(ms - s_last_ms) > 0)
    {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        if ((int32_t)(ms - s_last_ms) > 0)
        {
            if (ms < s_last_ms)
            {
                s_tick_wrap_us += (1ULL << 32) * 1000ULL;
            }
            s_last_ms = ms;
        }
        __set_PRIMASK(primask);
    }

    const uint32_t cycles_per_us = (SysTick->LOAD + 1U) / 1000U;
    const uint32_t us = (cycles_per_us != 0U) ? ((SysTick->LOAD - val) / cycles_per_us) : 0U;
    return s_tick_wrap_us + ((uint64_t)ms * 1000ULL) + us;
}

static void port_reset(void)
{
    NVIC_SystemReset();
}

/* The STM32 UID is 96 bits, so the last 4 of the 128 bit id are derived from it. */
static void port_get_unique_id(uint8_t out[16])
{
    const uint32_t uid[3] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};

    memcpy(&out[0], &uid[0], 4U);
    memcpy(&out[4], &uid[1], 4U);
    memcpy(&out[8], &uid[2], 4U);
    dronecan_unique_id_complete(out, 12U);
}

/* No HAL IWDG driver in this tree (the module is not enabled in the .ioc), so the key
 * values are spelled out here. Register layout and keys per RM0444. */
#define IWDG_KEY_WRITE_ACCESS_ENABLE 0x00005555U
#define IWDG_KEY_RELOAD 0x0000AAAAU
#define IWDG_KEY_ENABLE 0x0000CCCCU

#define IWDG_PR_MASK 0x00000007U
#define IWDG_RLR_MASK 0x00000FFFU

/* The update flags (PVU/RVU) only move once the LSI domain runs, i.e. after the enable
 * key, and then clear within a few LSI periods: 6 x 256 / 32 kHz = 48 ms at the highest
 * divider, ~6 ms at the configured one. A cycle count instead of a tick count, so a dead
 * LSI cannot hang us; ~50 ms at the 16 MHz HSI the core still runs on here. */
#define IWDG_UPDATE_GUARD 200000U

/* Arms a running counter, or re-arms one that already runs with another period: the unlock
 * key, PR/RLR, the flag wait and the reload. The enable key is what starts the watchdog and
 * must have been written once before (iwdg_start()), writing it again is not needed. */
static void iwdg_program(uint32_t timeout_ms)
{
    const DroneCanIwdgTiming timing = dronecan_iwdg_timing(timeout_ms);

    IWDG->KR = IWDG_KEY_WRITE_ACCESS_ENABLE;
    IWDG->PR = timing.prescaler;
    IWDG->RLR = timing.reload;

    for (uint32_t guard = 0U; (guard < IWDG_UPDATE_GUARD) && (IWDG->SR != 0U); guard++)
    {
    }

    /* Reload last, so the full period starts here and not at the key write. */
    IWDG->KR = IWDG_KEY_RELOAD;

    /* The wait above proves nothing about the writes (it also exits immediately if they
     * were dropped), so confirm the armed timing. A mismatch is a wrong period nobody
     * would notice otherwise, hence health CRITICAL plus the line, like port_init(). */
    if (((IWDG->PR & IWDG_PR_MASK) != (uint32_t)timing.prescaler) ||
        ((IWDG->RLR & IWDG_RLR_MASK) != (uint32_t)timing.reload))
    {
        s_failed_line = (uint16_t)__LINE__;
        dronecan_node_status_set_health(DRONECAN_HEALTH_CRITICAL);
    }
}

/* Order per RM0444, same as ST HAL_IWDG_Init() and Zephyr wdt_iwdg_stm32: the enable key
 * comes FIRST. PR/RLR written before it are dropped (the update flags never assert, so
 * the wait inside iwdg_program() cannot notice) and the counter would silently run on the
 * reset values, divider 4 with reload 0xFFF, i.e. 512 ms instead of the requested period. */
static void iwdg_start(uint32_t timeout_ms)
{
    IWDG->KR = IWDG_KEY_ENABLE;
    iwdg_program(timeout_ms);
}

void dronecan_iwdg_rearm_ms(uint32_t timeout_ms)
{
    /* Only asked for after the watchdog was started (the flash store, around a blocking
     * erase), so the counter is running and re-arming is enough. */
    iwdg_program(timeout_ms);
}

/* Once started the IWDG can only be stopped by a power-on reset, so a warm reboot
 * (dronecan_request_restart(), OTA) hands a running watchdog to the next image: the
 * bootloader has to reload it too. */
static void port_watchdog_init(uint32_t timeout_ms)
{
    __HAL_RCC_DBGMCU_CLK_ENABLE();
    __HAL_DBGMCU_FREEZE_IWDG(); /* do not count while the core is halted in a debugger */

    iwdg_start(timeout_ms);
}

static void port_watchdog_kick(void)
{
    IWDG->KR = IWDG_KEY_RELOAD;
}

/* Shared with TIM16 on STM32G0. */
void TIM16_FDCAN_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&DRONECAN_FDCAN);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    (void)hfdcan;

    /* The controller dropped frames because the FIFO was full: count before draining it. */
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        dronecan_report_rx_lost();
    }

    FDCAN_RxHeaderTypeDef header;
    uint8_t data[sizeof(((CanardCANFrame *)0)->data)];
    CanardCANFrame frame;

    while (HAL_FDCAN_GetRxFifoFillLevel(&DRONECAN_FDCAN, FDCAN_RX_FIFO0) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(&DRONECAN_FDCAN, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            break;
        }
        if ((header.IdType != FDCAN_EXTENDED_ID) || (header.RxFrameType != FDCAN_DATA_FRAME))
        {
            continue;
        }

        memset(&frame, 0, sizeof(frame));
        frame.id = (header.Identifier & CANARD_CAN_EXT_ID_MASK) | CANARD_CAN_FRAME_EFF;
        frame.data_len = (uint8_t)dlc_to_bytes(header.DataLength);
#if CANARD_ENABLE_CANFD
        frame.canfd = (header.FDFormat == FDCAN_FD_CAN);
#else
        /* A classic-only build cannot hold an FD frame; the controller is still FD capable. */
        if (frame.data_len > CANARD_CAN_FRAME_MAX_DATA_LEN)
        {
            frame.data_len = CANARD_CAN_FRAME_MAX_DATA_LEN;
        }
#endif
        memcpy(frame.data, data, frame.data_len);

        (void)dronecan_rx_push_from_isr(&frame);
    }
}

/* An event is stored only after a frame was really transmitted, and the message RAM
 * reserves as many Tx event elements as Tx FIFO elements, so draining every pass cannot
 * lose one. Frames the controller gave up on produce no event. */
static uint32_t port_tx_status(uint32_t *out_pending)
{
    uint32_t completed = 0U;

    while ((DRONECAN_FDCAN.Instance->TXEFS & FDCAN_TXEFS_EFFL) != 0U)
    {
        FDCAN_TxEventFifoTypeDef event;
        if (HAL_FDCAN_GetTxEvent(&DRONECAN_FDCAN, &event) != HAL_OK)
        {
            break;
        }
        completed++;
    }

    /* Accepted but not on the bus yet. */
    const uint32_t free_level = HAL_FDCAN_GetTxFifoFreeLevel(&DRONECAN_FDCAN);
    *out_pending = (s_tx_fifo_depth > free_level) ? (s_tx_fifo_depth - free_level) : 0U;

    return completed;
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    (void)hfdcan;

    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        dronecan_report_bus_off();
    }

    /* TEC or REC crossed 96 / 127, the controller has accumulated errors. */
    if ((ErrorStatusITs & FDCAN_IT_ERROR_WARNING) != 0U)
    {
        dronecan_report_error_warning();
    }
    if ((ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE) != 0U)
    {
        dronecan_report_error_passive();
    }
}

const DroneCanPort dronecan_port_stm32_fdcan = {
    .init = port_init,
    .tx = port_tx,
    .micros = port_micros,
    .reset = port_reset,
    .get_unique_id = port_get_unique_id,
    .watchdog_init = port_watchdog_init,
    .watchdog_kick = port_watchdog_kick,
    .tx_status = port_tx_status,
    .set_data_bitrate = port_set_data_bitrate,
    .set_bitrate = port_set_bitrate,
};
