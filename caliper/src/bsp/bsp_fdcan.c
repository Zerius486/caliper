#include "bsp_fdcan.h"

#include <stddef.h>
#include <string.h>

#include "bsp_critical.h"
#include "bsp_time.h"

enum
{
  kBspFdcanMaxStdId = 0x7FFU,
  kBspFdcanMaxDlc = 8U,
  kBspFdcanBusOffBackoffMs = 100U,
};

typedef struct
{
  uint32_t std_id;
  uint32_t id_mask;
  BspFdcanRxCallback callback;
  void *ctx;
  bool active;
} BspFdcanRxSlot;

struct BspFdcanBus
{
  FDCAN_HandleTypeDef *hfdcan;
  BspFdcanRxSlot rx_slots[kBspFdcanMaxRxSlots];
  volatile uint32_t tx_ok_count;
  volatile uint32_t tx_dropped_count;
  volatile uint32_t rx_frame_count;
  volatile uint32_t rx_lost_count;
  volatile uint32_t bus_off_count;
  volatile uint32_t error_passive_count;
  volatile uint32_t last_bus_off_ms;
  volatile bool bus_off_active;
  bool initialized;
};

static struct BspFdcanBus s_fdcan_buses[kBspFdcanCount] = {0};

static struct BspFdcanBus *BspFdcanFindByHandle(const FDCAN_HandleTypeDef *hfdcan)
{
  if (hfdcan == NULL)
  {
    return NULL;
  }
  for (uint32_t i = 0U; i < (uint32_t)kBspFdcanCount; ++i)
  {
    if (s_fdcan_buses[i].initialized && s_fdcan_buses[i].hfdcan == hfdcan)
    {
      return &s_fdcan_buses[i];
    }
  }
  return NULL;
}

static uint32_t BspFdcanDlcToHal(uint8_t dlc)
{
  switch (dlc)
  {
  case 0U:
    return FDCAN_DLC_BYTES_0;
  case 1U:
    return FDCAN_DLC_BYTES_1;
  case 2U:
    return FDCAN_DLC_BYTES_2;
  case 3U:
    return FDCAN_DLC_BYTES_3;
  case 4U:
    return FDCAN_DLC_BYTES_4;
  case 5U:
    return FDCAN_DLC_BYTES_5;
  case 6U:
    return FDCAN_DLC_BYTES_6;
  case 7U:
    return FDCAN_DLC_BYTES_7;
  default:
    return FDCAN_DLC_BYTES_8;
  }
}

static uint8_t BspFdcanHalToDlc(uint32_t hal_dlc)
{
  switch (hal_dlc)
  {
  case FDCAN_DLC_BYTES_0:
    return 0U;
  case FDCAN_DLC_BYTES_1:
    return 1U;
  case FDCAN_DLC_BYTES_2:
    return 2U;
  case FDCAN_DLC_BYTES_3:
    return 3U;
  case FDCAN_DLC_BYTES_4:
    return 4U;
  case FDCAN_DLC_BYTES_5:
    return 5U;
  case FDCAN_DLC_BYTES_6:
    return 6U;
  case FDCAN_DLC_BYTES_7:
    return 7U;
  case FDCAN_DLC_BYTES_8:
    return 8U;
  default:
    return 8U;
  }
}

BspFdcanBus *BspFdcanInit(BspFdcanId id, FDCAN_HandleTypeDef *hfdcan)
{
  if ((uint32_t)id >= (uint32_t)kBspFdcanCount || hfdcan == NULL)
  {
    return NULL;
  }

  struct BspFdcanBus *bus = &s_fdcan_buses[id];

  // 支持幂等重初始化：若硬件已启动则先停机，确保 GlobalFilter 配置成功
  if (hfdcan->State == HAL_FDCAN_STATE_BUSY)
  {
    (void)HAL_FDCAN_Stop(hfdcan);
  }

  FDCAN_FilterTypeDef filter = {0};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0U;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0x000U;
  filter.FilterID2 = 0x000U;

  if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
  {
    return NULL;
  }
  if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                   FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
  {
    return NULL;
  }

  uint32_t saved = BspEnterCritical();
  bus->hfdcan = hfdcan;
  bus->tx_ok_count = 0U;
  bus->tx_dropped_count = 0U;
  bus->rx_frame_count = 0U;
  bus->rx_lost_count = 0U;
  bus->bus_off_count = 0U;
  bus->error_passive_count = 0U;
  bus->last_bus_off_ms = 0U;
  bus->bus_off_active = false;
  bus->initialized = true;
  BspExitCritical(saved);

  if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
  {
    bus->initialized = false;
    return NULL;
  }

  uint32_t notifications = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                           FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE;
  if (HAL_FDCAN_ActivateNotification(hfdcan, notifications, 0U) != HAL_OK)
  {
    (void)HAL_FDCAN_Stop(hfdcan);
    bus->initialized = false;
    return NULL;
  }

  return bus;
}

BspFdcanBus *BspFdcanGetBus(BspFdcanId id)
{
  if ((uint32_t)id >= (uint32_t)kBspFdcanCount)
  {
    return NULL;
  }
  return s_fdcan_buses[id].initialized ? &s_fdcan_buses[id] : NULL;
}

bool BspFdcanRegisterRx(BspFdcanBus *bus, uint32_t std_id, uint32_t id_mask, BspFdcanRxCallback cb,
                        void *ctx)
{
  if (bus == NULL || !bus->initialized || cb == NULL || std_id > (uint32_t)kBspFdcanMaxStdId ||
      id_mask > (uint32_t)kBspFdcanMaxStdId)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();

  // 幂等更新相同 (callback, ctx)
  for (uint32_t i = 0U; i < (uint32_t)kBspFdcanMaxRxSlots; ++i)
  {
    if (bus->rx_slots[i].active && bus->rx_slots[i].callback == cb && bus->rx_slots[i].ctx == ctx)
    {
      bus->rx_slots[i].std_id = std_id & id_mask;
      bus->rx_slots[i].id_mask = id_mask;
      BspExitCritical(saved);
      return true;
    }
  }

  for (uint32_t i = 0U; i < (uint32_t)kBspFdcanMaxRxSlots; ++i)
  {
    if (!bus->rx_slots[i].active)
    {
      bus->rx_slots[i].std_id = std_id & id_mask;
      bus->rx_slots[i].id_mask = id_mask;
      bus->rx_slots[i].callback = cb;
      bus->rx_slots[i].ctx = ctx;
      bus->rx_slots[i].active = true;
      BspExitCritical(saved);
      return true;
    }
  }

  BspExitCritical(saved);
  return false;
}

bool BspFdcanUnregisterRx(BspFdcanBus *bus, BspFdcanRxCallback cb, void *ctx)
{
  if (bus == NULL || cb == NULL)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  for (uint32_t i = 0U; i < (uint32_t)kBspFdcanMaxRxSlots; ++i)
  {
    if (bus->rx_slots[i].active && bus->rx_slots[i].callback == cb && bus->rx_slots[i].ctx == ctx)
    {
      memset(&bus->rx_slots[i], 0, sizeof(bus->rx_slots[i]));
      BspExitCritical(saved);
      return true;
    }
  }
  BspExitCritical(saved);
  return false;
}

bool BspFdcanTransmit(BspFdcanBus *bus, uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
  if (bus == NULL || !bus->initialized || bus->hfdcan == NULL ||
      std_id > (uint32_t)kBspFdcanMaxStdId || dlc > (uint8_t)kBspFdcanMaxDlc ||
      (dlc > 0U && data == NULL))
  {
    return false;
  }

  uint8_t payload[8] = {0};
  if (dlc > 0U)
  {
    memcpy(payload, data, dlc);
  }

  FDCAN_TxHeaderTypeDef tx_header = {0};
  tx_header.Identifier = std_id;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = BspFdcanDlcToHal(dlc);
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0U;

  uint32_t saved = BspEnterCritical();
  if (bus->bus_off_active)
  {
    bus->tx_dropped_count++;
    BspExitCritical(saved);
    return false;
  }

  HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(bus->hfdcan, &tx_header, payload);
  if (status == HAL_OK)
  {
    bus->tx_ok_count++;
    BspExitCritical(saved);
    return true;
  }

  bus->tx_dropped_count++;
  BspExitCritical(saved);
  return false;
}

void BspFdcanServiceRecovery(BspFdcanBus *bus, uint32_t now_ms)
{
  if (bus == NULL || !bus->initialized || bus->hfdcan == NULL || !bus->bus_off_active)
  {
    return;
  }

  uint32_t elapsed = now_ms - bus->last_bus_off_ms;
  if (elapsed < (uint32_t)kBspFdcanBusOffBackoffMs)
  {
    return;
  }

  uint32_t saved = BspEnterCritical();
  if (bus->bus_off_active)
  {
    // 先清残留 TX 请求再退出 INIT，防止历史力矩帧在总线恢复瞬间发出
    bus->hfdcan->Instance->TXBCR = 0xFFFFFFFFU;
    CLEAR_BIT(bus->hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    bus->bus_off_active = false;
  }
  BspExitCritical(saved);
}

void BspFdcanServiceAll(uint32_t now_ms)
{
  for (uint32_t i = 0U; i < (uint32_t)kBspFdcanCount; ++i)
  {
    if (s_fdcan_buses[i].initialized)
    {
      BspFdcanServiceRecovery(&s_fdcan_buses[i], now_ms);
    }
  }
}

bool BspFdcanGetStats(const BspFdcanBus *bus, BspFdcanStats *out)
{
  if (bus == NULL || !bus->initialized || out == NULL)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  out->tx_ok_count = bus->tx_ok_count;
  out->tx_dropped_count = bus->tx_dropped_count;
  out->rx_frame_count = bus->rx_frame_count;
  out->rx_lost_count = bus->rx_lost_count;
  out->bus_off_count = bus->bus_off_count;
  out->error_passive_count = bus->error_passive_count;
  out->bus_off_active = bus->bus_off_active;
  BspExitCritical(saved);
  return true;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  struct BspFdcanBus *bus = BspFdcanFindByHandle(hfdcan);
  if (bus == NULL)
  {
    return;
  }

  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
  {
    bus->rx_lost_count++;
  }

  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
  {
    return;
  }

  FDCAN_RxHeaderTypeDef rx_header = {0};
  uint8_t rx_buf[8];

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    memset(rx_buf, 0, sizeof(rx_buf));
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_buf) != HAL_OK)
    {
      break;
    }
    bus->rx_frame_count++;

    if (rx_header.IdType != FDCAN_STANDARD_ID)
    {
      continue;
    }

    uint8_t dlc = BspFdcanHalToDlc(rx_header.DataLength);
    if (dlc < 8U)
    {
      memset(&rx_buf[dlc], 0, (size_t)(8U - dlc));
    }

    uint32_t std_id = rx_header.Identifier;
    for (uint32_t i = 0U; i < (uint32_t)kBspFdcanMaxRxSlots; ++i)
    {
      if (bus->rx_slots[i].active && (std_id & bus->rx_slots[i].id_mask) == bus->rx_slots[i].std_id)
      {
        bus->rx_slots[i].callback(std_id, rx_buf, dlc, bus->rx_slots[i].ctx);
      }
    }
  }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
  struct BspFdcanBus *bus = BspFdcanFindByHandle(hfdcan);
  if (bus == NULL)
  {
    return;
  }

  if ((ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE) != 0U)
  {
    bus->error_passive_count++;
  }

  if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
  {
    // 立即取消全部排队中的陈旧力矩帧，将恢复动作延后至任务上下文限频执行
    hfdcan->Instance->TXBCR = 0xFFFFFFFFU;
    bus->bus_off_count++;
    bus->bus_off_active = true;
    bus->last_bus_off_ms = BspGetTickMs();
  }
}
