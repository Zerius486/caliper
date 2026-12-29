/**
 * @file app_referee_defs.h
 * @brief RoboMaster 2027 裁判系统通信协议 V1.0.0 线协议结构体与命令码定义
 * @note 默认编译 RMUL（高校联盟赛），可通过 CMake -DREFEREE_MODE=RMUC 切换至超级对抗赛
 */

#ifndef APP_REFEREE_DEFS_H
#define APP_REFEREE_DEFS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0) && defined(REFEREE_MODE_RMUL) &&        \
    (REFEREE_MODE_RMUL != 0)
#error "REFEREE_MODE_RMUC and REFEREE_MODE_RMUL cannot both be enabled."
#endif

#if (!defined(REFEREE_MODE_RMUC) || (REFEREE_MODE_RMUC == 0)) &&                                   \
    (!defined(REFEREE_MODE_RMUL) || (REFEREE_MODE_RMUL == 0))
#undef REFEREE_MODE_RMUL
#define REFEREE_MODE_RMUL 1
#endif

  enum
  {
    kRefereeSof = 0xA5U,
    kRefereeHeaderLength = 5U,
    kRefereeCmdIdLength = 2U,
    kRefereeTailLength = 2U,
    kRefereeFrameMinLength = 9U,
    kRefereeDataOffset = 7U,
    kRefereeMaxFrameLength = 320U, // 覆盖 0x0310 (300B) + 9B 帧开销
    kRefereeMaxInteractiveDataLength = 112U,
    kRefereeCustomDataMaxLength = 300U,
    kRefereeCustomCmdMaxLength = 60U,
    kRefereeBaudrate = 115200U,
  };

  typedef enum
  {
    kRefereeCmdGameState = 0x0001U,
    kRefereeCmdGameResult = 0x0002U,
    kRefereeCmdGameRobotHp = 0x0003U,
    kRefereeCmdEventData = 0x0101U,
    kRefereeCmdRefereeWarning = 0x0104U,
    kRefereeCmdDartInfo = 0x0105U,
    kRefereeCmdGameRobotState = 0x0201U,
    kRefereeCmdPowerHeatData = 0x0202U,
    kRefereeCmdGameRobotPosition = 0x0203U,
    kRefereeCmdBuff = 0x0204U,
    kRefereeCmdRobotHurt = 0x0206U,
    kRefereeCmdShootData = 0x0207U,
    kRefereeCmdProjectileAllowance = 0x0208U,
    kRefereeCmdRfidStatus = 0x0209U,
    kRefereeCmdDartClientCmd = 0x020AU,
    kRefereeCmdGroundRobotPosition = 0x020BU,
    kRefereeCmdRadarMarkData = 0x020CU,
    kRefereeCmdSentryInfo = 0x020DU,
    kRefereeCmdRadarInfo = 0x020EU,
    kRefereeCmdStudentInteractive = 0x0301U,
    kRefereeCmdMapCommand = 0x0303U,
    kRefereeCmdMapRobotData = 0x0305U,
    kRefereeCmdMapData = 0x0307U,
    kRefereeCmdCustomInfo = 0x0308U,
    kRefereeCmdCustomRobotData = 0x0310U,
    kRefereeCmdCustomRobotCmd = 0x0311U,
  } RefereeCommandId;

  typedef enum
  {
    kRefereeSubCmdDeleteLayer = 0x0100U,
    kRefereeSubCmdDraw1Figure = 0x0101U,
    kRefereeSubCmdDraw2Figures = 0x0102U,
    kRefereeSubCmdDraw5Figures = 0x0103U,
    kRefereeSubCmdDraw7Figures = 0x0104U,
    kRefereeSubCmdDrawCharacter = 0x0110U,
    kRefereeSubCmdSentryCmd = 0x0120U,
    kRefereeSubCmdRadarCmd = 0x0121U,
  } RefereeInteractiveSubCmdId;

#pragma pack(push, 1)

  typedef struct
  {
    uint8_t sof;
    uint16_t data_length;
    uint8_t sequence;
    uint8_t crc8;
  } RefereeFrameHeader;

  typedef struct
  {
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t sync_timestamp;
  } RefereeGameState;

  typedef struct
  {
    uint8_t winner;
  } RefereeGameResult;

  typedef struct
  {
    uint16_t ally_1_robot_hp;
    uint16_t reserved;
    uint16_t ally_3_robot_hp;
    uint16_t ally_4_robot_hp;
    int16_t damage_difference;
    uint16_t ally_7_robot_hp;
    uint16_t outpost_r_hp;
    uint16_t ally_base_hp;
    uint16_t outpost_b_hp;
    uint16_t enemy_base_hp;
    uint16_t ally_control_degree;
    uint16_t enemy_control_degree;
  } RefereeGameRobotHp;

  typedef union
  {
    struct
    {
      uint32_t event_data;
      uint32_t event_data_2;
    } raw;
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
    struct
    {
      uint32_t supply_zone : 1;
      uint32_t small_rune : 2;
      uint32_t large_rune : 2;
      uint32_t fortress_r : 3;
      uint32_t fortress_b : 3;
      uint32_t base_r : 3;
      uint32_t base_b : 3;
      uint32_t highland_command : 1;
      uint32_t center_highland_r : 2;
      uint32_t center_highland_b : 2;
      uint32_t outpost_r_buff : 3;
      uint32_t outpost_b_buff : 3;
      uint32_t outpost_r_ctrl : 2;
      uint32_t outpost_b_ctrl : 2;

      uint32_t base_r_ctrl : 2;
      uint32_t base_b_ctrl : 2;
      uint32_t enemy_dart_hit_time : 9;
      uint32_t enemy_dart_hit_target : 3;
      uint32_t reserved : 16;
    } bits;
#elif defined(REFEREE_MODE_RMUL) && (REFEREE_MODE_RMUL != 0)
  struct
  {
    uint32_t supply_zone : 1;
    uint32_t reserved1 : 31;

    uint32_t reserved2 : 16;
    uint32_t highland_r_buff : 2;
    uint32_t highland_r_ctrl : 2;
    uint32_t highland_b_buff : 2;
    uint32_t highland_b_ctrl : 2;
    uint32_t center_ctrl_buff : 2;
    uint32_t center_ctrl : 2;
    uint32_t reserved3 : 4;
  } bits;
#endif
  } RefereeEventData;

  typedef struct
  {
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
  } RefereeWarning;

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  typedef struct
  {
    uint8_t dart_remaining_time;
    uint16_t dart_info;
  } RefereeDartInfo;
#endif

  typedef struct
  {
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_hp;
    uint16_t maximum_hp;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
    float bullet_speed_limit;
    uint8_t power_management_gimbal_output : 1;
    uint8_t power_management_chassis_output : 1;
    uint8_t power_management_shooter_output : 1;
    uint8_t reserved : 5;
  } RefereeGameRobotState;

  typedef struct
  {
    uint16_t reserved1;
    uint16_t reserved2;
    float reserved3;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
  } RefereePowerHeatData;

  typedef struct
  {
    float x;
    float y;
    float angle;
  } RefereeGameRobotPosition;

  typedef struct
  {
    uint8_t recovery_buff;
    uint16_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
  } RefereeBuff;

  typedef struct
  {
    uint8_t armor_id : 4;
    uint8_t hp_deduction_reason : 4;
    uint16_t hit_sequence;
    int16_t hit_position_x;
    int16_t hit_position_y;
  } RefereeRobotHurt;

  typedef struct
  {
    uint8_t bullet_type;
    uint8_t shooter_number;
    uint8_t launching_frequency;
    float initial_speed;
  } RefereeShootData;

  typedef struct
  {
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
    uint16_t projectile_allowance_fortress;
  } RefereeProjectileAllowance;

  typedef union
  {
    struct
    {
      uint32_t rfid_status;
      uint16_t rfid_status_2;
    } raw;
#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
    struct
    {
      uint32_t supply_zone : 1;
      uint32_t uc_zones_1_10 : 10;
      uint32_t reserved_ul : 3;
      uint32_t terrain_cross_low : 17;
      uint32_t reserved : 1;

      uint16_t terrain_cross_high : 9;
      uint16_t reserved2 : 7;
    } bits;
#elif defined(REFEREE_MODE_RMUL) && (REFEREE_MODE_RMUL != 0)
  struct
  {
    uint32_t supply_zone : 1;
    uint32_t reserved_uc : 10;
    uint32_t highland_r : 1;
    uint32_t highland_b : 1;
    uint32_t center_ctrl : 1;
    uint32_t terrain_cross_low : 17;
    uint32_t reserved : 1;

    uint16_t terrain_cross_high : 9;
    uint16_t reserved2 : 7;
  } bits;
#endif
  } RefereeRfidStatus;

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  typedef struct
  {
    uint8_t dart_launch_opening_status;
    uint8_t reserved;
    uint16_t target_change_time;
    uint16_t latest_launch_cmd_time;
  } RefereeDartClientCmd;
#endif

  typedef struct
  {
    float heavyengineer_x;
    float heavyengineer_y;
    float reserved1;
    float reserved2;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    float reserved3;
    float reserved4;
  } RefereeGroundRobotPosition;

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  typedef struct
  {
    uint16_t mark_progress;
  } RefereeRadarMarkData;
#endif

  typedef struct
  {
    uint32_t sentry_info;
    uint16_t sentry_info_2;
    uint64_t sentry_info_3;
  } RefereeSentryInfo;

#if defined(REFEREE_MODE_RMUC) && (REFEREE_MODE_RMUC != 0)
  typedef struct
  {
    uint8_t radar_info;
    uint8_t radar_info_2;
    uint16_t fortify_center_x;
    uint16_t fortify_center_y;
    uint16_t fortify_radius;
  } RefereeRadarInfo;
#endif

  typedef struct
  {
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
  } RefereeInteractiveHeader;

  typedef struct
  {
    uint8_t delete_type;
    uint8_t layer;
  } RefereeInteractionLayerDelete;

  typedef struct
  {
    uint8_t figure_name[3];
    uint32_t operate_type : 3;
    uint32_t figure_type : 3;
    uint32_t layer : 4;
    uint32_t color : 4;
    uint32_t details_a : 9;
    uint32_t details_b : 9;
    uint32_t width : 10;
    uint32_t start_x : 11;
    uint32_t start_y : 11;
    uint32_t details_c : 10;
    uint32_t details_d : 11;
    uint32_t details_e : 11;
  } RefereeGraphicDataStruct;

  typedef struct
  {
    RefereeGraphicDataStruct figures[2];
  } RefereeInteractionFigure2;

  typedef struct
  {
    RefereeGraphicDataStruct figures[5];
  } RefereeInteractionFigure5;

  typedef struct
  {
    RefereeGraphicDataStruct figures[7];
  } RefereeInteractionFigure7;

  typedef struct
  {
    RefereeGraphicDataStruct graphic;
    uint8_t data[30];
  } RefereeInteractionCharacter;

  typedef struct
  {
    uint32_t sentry_cmd;
  } RefereeSentryCmd;

  typedef struct
  {
    uint8_t radar_cmd;
    uint8_t password_cmd;
    uint8_t password_1;
    uint8_t password_2;
    uint8_t password_3;
    uint8_t password_4;
    uint8_t password_5;
    uint8_t password_6;
    uint16_t fortify_center_x;
    uint16_t fortify_center_y;
    uint8_t fortify_flag;
  } RefereeRadarCmd;

  typedef struct
  {
    float target_position_x;
    float target_position_y;
    uint8_t cmd_keyboard;
    uint8_t target_robot_id;
    uint16_t cmd_source;
  } RefereeMapCommand;

  typedef struct
  {
    uint16_t coordinates[24];
  } RefereeMapRobotData;

  typedef struct
  {
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
    uint16_t sender_id;
  } RefereeMapData;

  typedef struct
  {
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30];
  } RefereeCustomInfo;

#pragma pack(pop)

  typedef struct
  {
    uint8_t data[kRefereeMaxInteractiveDataLength];
    uint16_t length;
  } RefereeInteractiveData;

  typedef struct
  {
    uint8_t data[kRefereeCustomDataMaxLength];
    uint16_t length;
  } RefereeCustomRobotData;

  typedef struct
  {
    uint8_t data[kRefereeCustomCmdMaxLength];
    uint16_t length;
  } RefereeCustomRobotCmd;

#ifdef __cplusplus
}
#endif

#endif // APP_REFEREE_DEFS_H
