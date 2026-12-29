/**
 * @file app_robot.h
 * @brief 机器人顶层监督与业务控制接口（真锁存急停复位请求与任务心跳门控）
 */

#ifndef APP_ROBOT_H
#define APP_ROBOT_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  /**
 * @brief 请求解除全局急停锁存（仅在所有关键外设恢复在线且无故障时，由 SupervisorTask 审核放行）
 */
  void AppSupervisorRequestClearEstop(void);

  /**
 * @brief 查询当前全局急停是否处于锁存态
 */
  bool AppSupervisorIsEstopLatched(void);

  /**
 * @brief 复位监督任务内部请求状态（主要用于主机单元测试隔离）
 */
  void AppSupervisorResetState(void);

#ifdef __cplusplus
}
#endif

#endif // APP_ROBOT_H
