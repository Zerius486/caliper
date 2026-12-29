/**
 * @file dev_peripheral.h
 * @brief 紧缩统一外设生命周期状态机（PeripheralGuard）与全局急停联锁（PeripheralManager）
 */

#ifndef DEV_PERIPHERAL_H
#define DEV_PERIPHERAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

  typedef enum
  {
    kPeripheralTypeMotorDji = 0U,
    kPeripheralTypeMotorDm = 1U,
    kPeripheralTypeMotorLk = 2U,
    kPeripheralTypeImu = 3U,
    kPeripheralTypeRemote = 4U,
    kPeripheralTypeReferee = 5U,
    kPeripheralTypeVision = 6U,
    kPeripheralTypeCustom = 7U,
  } PeripheralType;

  typedef enum
  {
    kPeripheralStateUninit = 0U,
    kPeripheralStateProbing = 1U,
    kPeripheralStateCalibrating = 2U,
    kPeripheralStateDisabled = 3U,
    kPeripheralStateEnabled = 4U,
    kPeripheralStateOffline = 5U,
    kPeripheralStateFault = 6U,
  } PeripheralState;

  enum
  {
    kPeripheralDefaultTimeoutMotorMs = 50U,
    kPeripheralDefaultTimeoutRemoteMs = 100U,
    kPeripheralDefaultTimeoutRefereeMs = 500U,
    kPeripheralDefaultTimeoutImuMs = 20U,
    kPeripheralDefaultTimeoutVisionMs = 200U,
    kPeripheralDefaultReconnectIntervalMs = 100U,
    kPeripheralMaxRegisteredCount = 32U,
    kPeripheralFlagHasRx = (1U << 0),
    kPeripheralFlagHasProbe = (1U << 1),
  };

  /**
 * @brief 外设静态操作虚表（常驻 Flash，PeripheralGuard 仅存 4 B 指针）
 * @note on_disable / on_offline / on_resync 在临界区内原子执行（仅修改状态标志/归零目标，严禁阻塞或发帧）；
 *       on_reconnect_probe 在临界区外调用，可用于低频总线唤醒。
 */
  typedef struct
  {
    void (*on_disable)(void *device_ptr);
    void (*on_offline)(void *device_ptr);
    void (*on_resync)(void *device_ptr);
    void (*on_reconnect_probe)(void *device_ptr);
  } PeripheralOps;

  /**
 * @brief 紧缩外设守护对象（ARM32 约 44 B）
 */
  typedef struct
  {
    const char *name;
    const PeripheralOps *ops;
    void *device_ptr;
    volatile uint32_t error_code;
    uint32_t last_rx_tick;
    uint32_t timeout_ms;
    uint32_t reconnect_interval_ms;
    uint32_t last_probe_tick;
    volatile uint8_t state; // PeripheralState
    uint8_t type;           // PeripheralType
    volatile uint8_t flags;
    uint8_t reserved;
  } PeripheralGuard;

  /**
 * @brief 初始化外设守护对象（ops 须指向静态生命周期常量表或 NULL）
 */
  void PeripheralGuardInit(PeripheralGuard *guard, const char *name, PeripheralType type,
                           uint32_t timeout_ms, void *device_ptr, const PeripheralOps *ops);

  /**
 * @brief 收到合法反馈帧时喂狗；Offline 态自动执行 on_resync 并流转至 Disabled
 */
  void PeripheralGuardFeed(PeripheralGuard *guard, uint32_t now_tick);

  /**
 * @brief 周期轮询超时判定与低频重连探测脉冲
 */
  void PeripheralGuardUpdate(PeripheralGuard *guard, uint32_t now_tick);

  /**
 * @brief 通知自检通过进入标定态（Probing -> Calibrating）
 */
  void PeripheralGuardNotifyProbingPassed(PeripheralGuard *guard);

  /**
 * @brief 通知标定完成进入安全待命态（Probing/Calibrating -> Disabled）
 */
  void PeripheralGuardNotifyCalibrated(PeripheralGuard *guard);

  /**
 * @brief 同步请求进入使能态（仅当处于 Disabled、无错误且未全局急停锁存时成功）
 */
  bool PeripheralGuardEnable(PeripheralGuard *guard);

  /**
 * @brief 由设备反馈确认进入使能态（适用于达妙等需总线回帧确认 ERR==0x01 的外设）
 */
  bool PeripheralGuardConfirmEnabled(PeripheralGuard *guard);

  /**
 * @brief 失能外设并原子执行 on_disable（Enabled -> Disabled）
 */
  bool PeripheralGuardDisable(PeripheralGuard *guard);

  /**
 * @brief 触发故障锁死并原子执行 on_disable（进入 Fault，记录非零 error_code）
 */
  void PeripheralGuardTriggerFault(PeripheralGuard *guard, uint32_t error_code);

  /**
 * @brief 清除故障并根据通信新鲜度安全退回 Disabled 或 Offline（严禁直跳 Enabled）
 */
  bool PeripheralGuardClearFault(PeripheralGuard *guard, uint32_t now_tick);

  /**
 * @brief 获取状态枚举的可读名称
 */
  const char *PeripheralGetStateName(PeripheralState state);

  static inline PeripheralState PeripheralGetState(const PeripheralGuard *guard)
  {
    if (guard == NULL)
    {
      return kPeripheralStateUninit;
    }
    return (PeripheralState)guard->state;
  }

  /**
 * @brief 真实在线判定：必须至少收到一帧合法报文且未处于 Offline / Fault / Uninit
 */
  static inline bool PeripheralIsOnline(const PeripheralGuard *guard)
  {
    if (guard == NULL)
    {
      return false;
    }
    PeripheralState st = (PeripheralState)guard->state;
    return ((guard->flags & kPeripheralFlagHasRx) != 0U) && (st != kPeripheralStateUninit) &&
           (st != kPeripheralStateOffline) && (st != kPeripheralStateFault);
  }

  static inline bool PeripheralIsReady(const PeripheralGuard *guard)
  {
    if (guard == NULL)
    {
      return false;
    }
    PeripheralState st = (PeripheralState)guard->state;
    return (st == kPeripheralStateDisabled) || (st == kPeripheralStateEnabled);
  }

  static inline bool PeripheralIsEnabled(const PeripheralGuard *guard)
  {
    if (guard == NULL)
    {
      return false;
    }
    return (PeripheralState)guard->state == kPeripheralStateEnabled;
  }

  static inline bool PeripheralIsFault(const PeripheralGuard *guard)
  {
    if (guard == NULL)
    {
      return false;
    }
    return (PeripheralState)guard->state == kPeripheralStateFault;
  }

  /* ======================== 全局集中管理器 (PeripheralManager) ======================== */

  void PeripheralManagerInit(void);
  void PeripheralManagerReset(void);
  bool PeripheralManagerRegister(PeripheralGuard *guard, bool is_critical);
  bool PeripheralManagerUnregister(PeripheralGuard *guard);
  void PeripheralManagerUpdateAll(uint32_t now_tick);
  bool PeripheralManagerIsAllCriticalOnline(void);
  bool PeripheralManagerHasCriticalFault(void);
  void PeripheralManagerEmergencyStopAll(void);
  void PeripheralManagerClearEmergencyStop(void);
  bool PeripheralManagerIsEmergencyStopped(void);
  uint32_t PeripheralManagerGetAbnormalCount(void);

#ifdef __cplusplus
}
#endif

#endif // DEV_PERIPHERAL_H
