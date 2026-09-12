#include "dronecan_port_stm32_fdcan.h"

#include <string.h>

#include "dronecan.h"
#include "fdcan.h"
#include "msgs/msg_node_status.h"

#define DRONECAN_FDCAN hfdcan1

static uint32_t dlc_to_bytes(uint32_t dlc)
{
    static const uint8_t map[7] = { 12U, 16U, 20U, 24U, 32U, 48U, 64U };

    if (dlc <= 8U)
    {
        return dlc;
    }
    const uint32_t index = dlc - 9U;
    return (index < 7U) ? (uint32_t) map[index] : 64U;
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

/* Line of the failing HAL call, readable from the debugger. */
static volatile uint16_t s_init_failed_line;

/* Nothing can be received any more, so report it on the bus (health CRITICAL plus the
 * failing line as vendor status) instead of looking alive and deaf, or hanging. */
static void port_init_failed(uint16_t line)
{
    s_init_failed_line = line;
    dronecan_node_status_set_health(DRONECAN_HEALTH_CRITICAL);
    dronecan_node_status_set_vendor_status_code(line);
}

static void port_init(void)
{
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
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF |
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
    }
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
    header.BitRateSwitch = FDCAN_BRS_OFF;
#if CANARD_ENABLE_CANFD
    header.FDFormat = frame->canfd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
#else
    header.FDFormat = FDCAN_CLASSIC_CAN;
#endif
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&DRONECAN_FDCAN, &header, (uint8_t *) frame->data) != HAL_OK)
    {
        return (HAL_FDCAN_GetError(&DRONECAN_FDCAN) == HAL_FDCAN_ERROR_FIFO_FULL) ? DRONECAN_TX_BUSY
                                                                                  : DRONECAN_TX_ERROR;
    }
    return DRONECAN_TX_OK;
}

static uint64_t port_micros(void)
{
    uint32_t ms;
    uint32_t val;

    do
    {
        ms = HAL_GetTick();
        val = SysTick->VAL;
    } while (ms != HAL_GetTick());

    const uint32_t cycles_per_us = (SysTick->LOAD + 1U) / 1000U;
    const uint32_t us = (cycles_per_us != 0U) ? ((SysTick->LOAD - val) / cycles_per_us) : 0U;
    return ((uint64_t) ms * 1000ULL) + us;
}

static void port_reset(void)
{
    NVIC_SystemReset();
}

static void port_get_unique_id(uint8_t out[16])
{
    const uint32_t uid[3] = { HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2() };

    memset(out, 0, 16U);
    memcpy(&out[0], &uid[0], 4U);
    memcpy(&out[4], &uid[1], 4U);
    memcpy(&out[8], &uid[2], 4U);
}

/* Shared with TIM16 on STM32G0. */
void TIM16_FDCAN_IT0_IRQHandler(void)
{
    HAL_FDCAN_IRQHandler(&DRONECAN_FDCAN);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    (void) hfdcan;
    (void) RxFifo0ITs;

    FDCAN_RxHeaderTypeDef header;
    uint8_t data[CANARD_CANFD_FRAME_MAX_DATA_LEN];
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
        frame.data_len = (uint8_t) dlc_to_bytes(header.DataLength);
#if CANARD_ENABLE_CANFD
        frame.canfd = (header.FDFormat == FDCAN_FD_CAN);
#endif
        memcpy(frame.data, data, frame.data_len);

        (void) dronecan_rx_push_from_isr(&frame);
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    (void) hfdcan;

    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        dronecan_report_bus_off();
    }
}

const DroneCanPort dronecan_port_stm32_fdcan = {
    .init = port_init,
    .tx = port_tx,
    .micros = port_micros,
    .reset = port_reset,
    .get_unique_id = port_get_unique_id,
};
