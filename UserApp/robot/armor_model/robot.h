//
// Created by PC on 2025/12/22.
//
#ifndef CONTROL_2026_ROBOT_H
#define CONTROL_2026_ROBOT_H

#include "remote_control.h"
#include "dji_motor.h"
#include "general_def.h"
#include <stdint.h>
#include <stdbool.h>

/* 机器人模式 */
typedef enum {
  MODE_HS_DEBUG = 0,    // 下档：调试 (手动)
  MODE_HS_CALI,         // 中档：校准 (自动找零)
  MODE_HS_AUTO          // 上档：自动 (往复运动)
} Robot_Mode_e;

/* 往复运动状态机 */
typedef enum {
  TRACK_STATE_IDLE = 0,
  TRACK_STATE_FORWARD,  // 去终点
  TRACK_STATE_BACKWARD  // 回零点
} TrackState_e;

/* 校准步骤 */
typedef enum {
  CALI_START = 0,
  CALI_FINDING_ZERO,  // 正在撞墙
  CALI_DONE           // 完成
} CaliStep_e;

/* 高速任务实例 */
typedef struct {
  // 电机
  DJIMotorInstance* track_motor;
  DJIMotorInstance* spin_motor;

  // 状态机变量
  TrackState_e track_state;
  CaliStep_e   cali_step;

  bool is_calibrated;   // 是否已校准标志
  float zero_ecd;       // 记录下的绝对零点 (Total Angle)
  float target_ecd;     // 当前目标位置
  float spin_lock_angle; // 记录要锁定的那个角度
  bool  spin_is_locked;  // 当前是否处于锁定状态
  bool is_first_loop;
} HighSpeedInstance;

typedef struct {
  HighSpeedInstance* hs_task;
  RC_ctrl_t* rc_data;
  Robot_Mode_e current_mode;
} RobotInstance;

extern RobotInstance* robot;

void RobotInit(void);
void RobotTask(void);

#endif