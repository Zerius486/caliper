#include "dev_peripheral.h"

#include <string.h>

#include "bsp_critical.h"
#include "bsp_time.h"

typedef struct
{
  PeripheralGuard *guards[kPeripheralMaxRegisteredCount];
  bool is_critical[kPeripheralMaxRegisteredCount];
  uint32_t count;
  volatile bool emergency_stop_latched;
} PeripheralManagerState;

static PeripheralManagerState s_manager = {0};

static uint32_t PeripheralDefaultTimeout(PeripheralType type)
{
  switch (type)
  {
  case kPeripheralTypeMotorDji:
  case kPeripheralTypeMotorDm:
  case kPeripheralTypeMotorLk:
    return kPeripheralDefaultTimeoutMotorMs;
  case kPeripheralTypeImu:
    return kPeripheralDefaultTimeoutImuMs;
  case kPeripheralTypeRemote:
    return kPeripheralDefaultTimeoutRemoteMs;
  case kPeripheralTypeReferee:
    return kPeripheralDefaultTimeoutRefereeMs;
  case kPeripheralTypeVision:
    return kPeripheralDefaultTimeoutVisionMs;
  default:
    return kPeripheralDefaultTimeoutMotorMs;
  }
}

static uint32_t PeripheralElapsedTick(uint32_t now_tick, uint32_t prev_tick)
{
  return now_tick - prev_tick;
}

static void PeripheralInvokeDisableLocked(PeripheralGuard *guard)
{
  if (guard->ops != NULL && guard->ops->on_disable != NULL)
  {
    guard->ops->on_disable(guard->device_ptr);
  }
}

static void PeripheralInvokeOfflineLocked(PeripheralGuard *guard)
{
  if (guard->ops != NULL)
  {
    if (guard->ops->on_offline != NULL)
    {
      guard->ops->on_offline(guard->device_ptr);
    }
    else if (guard->ops->on_disable != NULL)
    {
      guard->ops->on_disable(guard->device_ptr);
    }
  }
}

void PeripheralGuardInit(PeripheralGuard *guard, const char *name, PeripheralType type,
                         uint32_t timeout_ms, void *device_ptr, const PeripheralOps *ops)
{
  if (guard == NULL)
  {
    return;
  }

  uint32_t saved = BspEnterCritical();
  memset(guard, 0, sizeof(*guard));
  guard->name = (name != NULL) ? name : "unnamed";
  guard->type = (uint8_t)type;
  guard->state = (uint8_t)kPeripheralStateProbing;
  guard->timeout_ms = (timeout_ms > 0U) ? timeout_ms : PeripheralDefaultTimeout(type);
  guard->reconnect_interval_ms = kPeripheralDefaultReconnectIntervalMs;
  guard->device_ptr = device_ptr;
  guard->ops = ops;
  BspExitCritical(saved);
}

void PeripheralGuardFeed(PeripheralGuard *guard, uint32_t now_tick)
{
  if (guard == NULL)
  {
    return;
  }

  uint32_t saved = BspEnterCritical();
  guard->last_rx_tick = now_tick;
  guard->flags = (uint8_t)(guard->flags | kPeripheralFlagHasRx);

  PeripheralState st = (PeripheralState)guard->state;
  if (st == kPeripheralStateOffline)
  {
    guard->state = (uint8_t)kPeripheralStateDisabled;
    guard->flags = (uint8_t)(guard->flags & (uint8_t)(~kPeripheralFlagHasProbe));
    if (guard->ops != NULL && guard->ops->on_resync != NULL)
    {
      guard->ops->on_resync(guard->device_ptr);
    }
  }
  else if (st == kPeripheralStateProbing && guard->type != (uint8_t)kPeripheralTypeImu)
  {
    guard->state = (uint8_t)kPeripheralStateDisabled;
  }
  BspExitCritical(saved);
}

void PeripheralGuardUpdate(PeripheralGuard *guard, uint32_t now_tick)
{
  if (guard == NULL)
  {
    return;
  }

  bool trigger_probe = false;
  void (*probe_fn)(void *) = NULL;
  void *dev_ptr = NULL;

  uint32_t saved = BspEnterCritical();
  PeripheralState st = (PeripheralState)guard->state;

  if (st != kPeripheralStateUninit && st != kPeripheralStateOffline && st != kPeripheralStateFault)
  {
    bool has_rx = (guard->flags & kPeripheralFlagHasRx) != 0U;
    if (has_rx && PeripheralElapsedTick(now_tick, guard->last_rx_tick) > guard->timeout_ms)
    {
      guard->state = (uint8_t)kPeripheralStateOffline;
      guard->last_probe_tick = now_tick;
      guard->flags = (uint8_t)(guard->flags | kPeripheralFlagHasProbe);
      // 在临界区内原子执行快速归零钩子，杜绝状态机与驱动 is_enabled 撕裂
      PeripheralInvokeOfflineLocked(guard);
    }
  }
  else if (st == kPeripheralStateOffline)
  {
    bool has_probe = (guard->flags & kPeripheralFlagHasProbe) != 0U;
    if (!has_probe ||
        PeripheralElapsedTick(now_tick, guard->last_probe_tick) >= guard->reconnect_interval_ms)
    {
      guard->last_probe_tick = now_tick;
      guard->flags = (uint8_t)(guard->flags | kPeripheralFlagHasProbe);
      if (guard->ops != NULL && guard->ops->on_reconnect_probe != NULL)
      {
        trigger_probe = true;
        probe_fn = guard->ops->on_reconnect_probe;
        dev_ptr = guard->device_ptr;
      }
    }
  }
  BspExitCritical(saved);

  if (trigger_probe && probe_fn != NULL)
  {
    probe_fn(dev_ptr);
  }
}

void PeripheralGuardNotifyProbingPassed(PeripheralGuard *guard)
{
  if (guard == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  if ((PeripheralState)guard->state == kPeripheralStateProbing)
  {
    guard->state = (uint8_t)kPeripheralStateCalibrating;
  }
  BspExitCritical(saved);
}

void PeripheralGuardNotifyCalibrated(PeripheralGuard *guard)
{
  if (guard == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  PeripheralState st = (PeripheralState)guard->state;
  if (st == kPeripheralStateProbing || st == kPeripheralStateCalibrating)
  {
    guard->state = (uint8_t)kPeripheralStateDisabled;
  }
  BspExitCritical(saved);
}

bool PeripheralGuardEnable(PeripheralGuard *guard)
{
  if (guard == NULL)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  bool ok = ((PeripheralState)guard->state == kPeripheralStateDisabled) &&
            (guard->error_code == 0U) && !s_manager.emergency_stop_latched;
  if (ok)
  {
    guard->state = (uint8_t)kPeripheralStateEnabled;
  }
  BspExitCritical(saved);
  return ok;
}

bool PeripheralGuardConfirmEnabled(PeripheralGuard *guard)
{
  if (guard == NULL)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  PeripheralState st = (PeripheralState)guard->state;
  bool ok = ((st == kPeripheralStateDisabled) || (st == kPeripheralStateEnabled)) &&
            (guard->error_code == 0U) && !s_manager.emergency_stop_latched;
  if (ok)
  {
    guard->state = (uint8_t)kPeripheralStateEnabled;
  }
  BspExitCritical(saved);
  return ok;
}

bool PeripheralGuardDisable(PeripheralGuard *guard)
{
  if (guard == NULL)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  if ((PeripheralState)guard->state == kPeripheralStateEnabled)
  {
    guard->state = (uint8_t)kPeripheralStateDisabled;
  }
  PeripheralInvokeDisableLocked(guard);
  BspExitCritical(saved);
  return true;
}

void PeripheralGuardTriggerFault(PeripheralGuard *guard, uint32_t error_code)
{
  if (guard == NULL)
  {
    return;
  }
  uint32_t saved = BspEnterCritical();
  guard->error_code = (error_code != 0U) ? error_code : 0xFFFFFFFFU;
  guard->state = (uint8_t)kPeripheralStateFault;
  PeripheralInvokeDisableLocked(guard);
  BspExitCritical(saved);
}

bool PeripheralGuardClearFault(PeripheralGuard *guard, uint32_t now_tick)
{
  if (guard == NULL)
  {
    return false;
  }
  uint32_t saved = BspEnterCritical();
  if ((PeripheralState)guard->state != kPeripheralStateFault)
  {
    BspExitCritical(saved);
    return true;
  }

  guard->error_code = 0U;
  bool has_rx = (guard->flags & kPeripheralFlagHasRx) != 0U;
  bool fresh =
      has_rx && (PeripheralElapsedTick(now_tick, guard->last_rx_tick) <= guard->timeout_ms);
  guard->state = (uint8_t)(fresh ? kPeripheralStateDisabled : kPeripheralStateOffline);
  BspExitCritical(saved);
  return true;
}

const char *PeripheralGetStateName(PeripheralState state)
{
  switch (state)
  {
  case kPeripheralStateUninit:
    return "UNINIT";
  case kPeripheralStateProbing:
    return "PROBING";
  case kPeripheralStateCalibrating:
    return "CALIBRATING";
  case kPeripheralStateDisabled:
    return "DISABLED";
  case kPeripheralStateEnabled:
    return "ENABLED";
  case kPeripheralStateOffline:
    return "OFFLINE";
  case kPeripheralStateFault:
    return "FAULT";
  default:
    return "UNKNOWN";
  }
}

void PeripheralManagerInit(void)
{
  // 幂等保留调度器启动前已登记的外设
}

void PeripheralManagerReset(void)
{
  uint32_t saved = BspEnterCritical();
  memset(&s_manager, 0, sizeof(s_manager));
  BspExitCritical(saved);
}

bool PeripheralManagerRegister(PeripheralGuard *guard, bool is_critical)
{
  if (guard == NULL)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  for (uint32_t i = 0U; i < s_manager.count; ++i)
  {
    if (s_manager.guards[i] == guard)
    {
      s_manager.is_critical[i] = is_critical;
      BspExitCritical(saved);
      return true;
    }
  }
  if (s_manager.count >= (uint32_t)kPeripheralMaxRegisteredCount)
  {
    BspExitCritical(saved);
    return false;
  }
  s_manager.guards[s_manager.count] = guard;
  s_manager.is_critical[s_manager.count] = is_critical;
  s_manager.count++;
  BspExitCritical(saved);
  return true;
}

bool PeripheralManagerUnregister(PeripheralGuard *guard)
{
  if (guard == NULL)
  {
    return false;
  }

  uint32_t saved = BspEnterCritical();
  for (uint32_t i = 0U; i < s_manager.count; ++i)
  {
    if (s_manager.guards[i] == guard)
    {
      uint32_t last = s_manager.count - 1U;
      s_manager.guards[i] = s_manager.guards[last];
      s_manager.is_critical[i] = s_manager.is_critical[last];
      s_manager.guards[last] = NULL;
      s_manager.is_critical[last] = false;
      s_manager.count--;
      BspExitCritical(saved);
      return true;
    }
  }
  BspExitCritical(saved);
  return false;
}

void PeripheralManagerUpdateAll(uint32_t now_tick)
{
  PeripheralGuard *snapshot[kPeripheralMaxRegisteredCount];
  uint32_t saved = BspEnterCritical();
  uint32_t count = s_manager.count;
  for (uint32_t i = 0U; i < count; ++i)
  {
    snapshot[i] = s_manager.guards[i];
  }
  BspExitCritical(saved);

  for (uint32_t i = 0U; i < count; ++i)
  {
    if (snapshot[i] != NULL)
    {
      PeripheralGuardUpdate(snapshot[i], now_tick);
    }
  }
}

bool PeripheralManagerIsAllCriticalOnline(void)
{
  uint32_t saved = BspEnterCritical();
  bool all_online = true;
  for (uint32_t i = 0U; i < s_manager.count; ++i)
  {
    if (s_manager.is_critical[i] && !PeripheralIsOnline(s_manager.guards[i]))
    {
      all_online = false;
      break;
    }
  }
  BspExitCritical(saved);
  return all_online;
}

bool PeripheralManagerHasCriticalFault(void)
{
  uint32_t saved = BspEnterCritical();
  bool has_fault = false;
  for (uint32_t i = 0U; i < s_manager.count; ++i)
  {
    if (s_manager.is_critical[i] && PeripheralIsFault(s_manager.guards[i]))
    {
      has_fault = true;
      break;
    }
  }
  BspExitCritical(saved);
  return has_fault;
}

void PeripheralManagerEmergencyStopAll(void)
{
  uint32_t saved = BspEnterCritical();
  s_manager.emergency_stop_latched = true;
  for (uint32_t i = 0U; i < s_manager.count; ++i)
  {
    PeripheralGuard *g = s_manager.guards[i];
    if (g != NULL)
    {
      if ((PeripheralState)g->state == kPeripheralStateEnabled)
      {
        g->state = (uint8_t)kPeripheralStateDisabled;
      }
      PeripheralInvokeDisableLocked(g);
    }
  }
  BspExitCritical(saved);
}

void PeripheralManagerClearEmergencyStop(void)
{
  uint32_t saved = BspEnterCritical();
  s_manager.emergency_stop_latched = false;
  BspExitCritical(saved);
}

bool PeripheralManagerIsEmergencyStopped(void)
{
  return s_manager.emergency_stop_latched;
}

uint32_t PeripheralManagerGetAbnormalCount(void)
{
  uint32_t saved = BspEnterCritical();
  uint32_t abnormal = 0U;
  for (uint32_t i = 0U; i < s_manager.count; ++i)
  {
    PeripheralGuard *g = s_manager.guards[i];
    if (g != NULL)
    {
      PeripheralState st = (PeripheralState)g->state;
      if (st == kPeripheralStateOffline || st == kPeripheralStateFault)
      {
        abnormal++;
      }
    }
  }
  BspExitCritical(saved);
  return abnormal;
}
