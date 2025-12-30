//
// Created by PC on 2025/12/22.
//
#include "robot.h"
#include "robot_config.h"
#include "user_lib.h"

RobotInstance* robot = NULL;
static HighSpeedInstance* hs = NULL;
static RC_ctrl_t* rc_data = NULL;

// 辅助：死区处理
static float GetStickSpeed(int16_t stick, float max_speed) {
  if (abs(stick) < 50) return 0.0f;
  return ((float)stick / 660.0f) * max_speed;
}

// 辅助：检测电机是否堵转 (完全照搬 Dart)
static bool IsMotorBlocked(DJIMotorInstance *motor) {
  if (motor == NULL) return false;
  // 读取底层PID错误状态 (需要 robot_config.h 开启 PID_ErrorHandle)
  if (motor->motor_controller.speed_PID.ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR) {
    // 清除错误，防止死锁
    motor->motor_controller.speed_PID.ERRORHandler.ERRORType = PID_ERROR_NONE;
    motor->motor_controller.speed_PID.ERRORHandler.ERRORCount = 0;
    return true;
  }
  return false;
}

void RobotInit(void) {
  robot = (RobotInstance*)zmalloc(sizeof(RobotInstance));
  hs = (HighSpeedInstance*)zmalloc(sizeof(HighSpeedInstance));
  robot->hs_task = hs;

  rc_data = RemoteControlInit(&huart3);
  robot->rc_data = rc_data;

  Motor_Init_Config_s track_conf = TRACK_3508_CONFIG(&hcan1, TRACK_MOTOR_ID, MOTOR_DIRECTION_NORMAL);
  hs->track_motor = DJIMotorInit(&track_conf);

  Motor_Init_Config_s spin_conf = SPIN_6020_CONFIG(&hcan1, SPIN_MOTOR_ID);
  hs->spin_motor = DJIMotorInit(&spin_conf);

  robot->current_mode = MODE_HS_DEBUG;
  hs->is_calibrated = false;
  hs->cali_step = CALI_START;

  // 标记这是第一次运行
  hs->is_first_loop = true;

  // 初始化时不要给固定目标值，或者给0也没关系，因为后面会被覆盖
  hs->spin_lock_angle = 0.0f;
}

/* ================= 1. 调试模式 (Debug) ================= */
void HighSpeedDebugHandler(void) {
  DJIMotorOuterLoop(hs->track_motor, SPEED_LOOP);
  // 左摇杆控制速度，用于测试或手动复位
  float track_ref = GetStickSpeed(rc_data->rc.rocker_l1, 60000.0f);
  DJIMotorSetPIDRef(hs->track_motor, track_ref);

//  // 切到 Debug 就重置校准状态，防止误操作
//  hs->is_calibrated = false;
//  hs->cali_step = CALI_START;
}

/* ================= 2. 校准模式 (Cali) ================= */
void HighSpeedCalibrationHandler(void) {
  switch (hs->cali_step) {
    case CALI_START:
      // 1. 清空 PID 积分残留 (重要！)
      hs->track_motor->motor_controller.speed_PID.ITerm = 0;
      hs->track_motor->motor_controller.speed_PID.Output = 0;

      // 2. 准备开始撞墙
      hs->cali_step = CALI_FINDING_ZERO;
      break;

    case CALI_FINDING_ZERO:
      // 使用速度环，给一个反向速度 (往回退)
      DJIMotorOuterLoop(hs->track_motor, SPEED_LOOP);
      // 负数代表往回跑，如果不对应，请在这里加负号或者改 Config
      DJIMotorSetPIDRef(hs->track_motor, TRACK_CALI_SPEED);

      // 检测是否撞墙 (IsMotorBlocked)
      if (IsMotorBlocked(hs->track_motor)) {
        // 撞到了！记录当前位置为零点
        hs->zero_ecd = hs->track_motor->measure.total_angle;

        // 刹车
        DJIMotorSetPIDRef(hs->track_motor, 0);

        // 标记完成
        hs->is_calibrated = true;
        hs->cali_step = CALI_DONE;
      }
      break;

    case CALI_DONE:
      // 校准完成，锁住位置 (给 0 速度或锁当前位置)
      DJIMotorOuterLoop(hs->track_motor, SPEED_LOOP);
      DJIMotorSetPIDRef(hs->track_motor, 0);

      // 可以在这里重置自动模式的状态
      hs->track_state = TRACK_STATE_IDLE;
      break;
  }
}

/* ================= 3. 自动模式 (Auto) ================= */
void HighSpeedAutoHandler(void) {
  // 安全检查：如果没校准，啥都不干 (或者强制去校准)
  if (!hs->is_calibrated) {
    // 可以选择闪灯报错，这里简单处理为停车
    DJIMotorOuterLoop(hs->track_motor, SPEED_LOOP);
    DJIMotorSetPIDRef(hs->track_motor, 0);
    return;
  }


  // 正常跑：位置环
  DJIMotorOuterLoop(hs->track_motor, ANGLE_LOOP);
  float current_pos = hs->track_motor->measure.total_angle;

  switch (hs->track_state) {
    case TRACK_STATE_IDLE:
      float mid_point = hs->zero_ecd + TRACK_DISTANCE_DELTA / 2.0f;

      if (current_pos < mid_point) {
        // 靠近起点，向前跑
        hs->track_state = TRACK_STATE_FORWARD;
      } else {
        // 靠近终点，向后跑
        hs->track_state = TRACK_STATE_BACKWARD;
      }
      break;

    case TRACK_STATE_FORWARD:
      // 目标：零点 + 161700
      hs->target_ecd = hs->zero_ecd + TRACK_DISTANCE_DELTA;
      DJIMotorSetPIDRef(hs->track_motor, hs->target_ecd);

      // 判断到位 (误差 < 500)
      if (hs->target_ecd - current_pos < 500.0f) {
        hs->track_state = TRACK_STATE_BACKWARD;
      }
      break;

    case TRACK_STATE_BACKWARD:
      // 目标：回到零点
      hs->target_ecd = hs->zero_ecd + 3000; // 或者 zero_ecd + 100 留点余量
      DJIMotorSetPIDRef(hs->track_motor, hs->target_ecd);

      // 判断到位 (误差 < 500)
      if (current_pos - hs->target_ecd < 500.0f) {
        hs->track_state = TRACK_STATE_FORWARD;
      }
      break;
  }
}

void RobotTask(void) {
  if (hs->spin_motor != NULL) {
    if (hs->is_first_loop) {
      // 1. 检查电机是否已经回传了数据 (msg_cnt > 0 说明收到了CAN包)
      // 如果还没收到数据，千万别赋值，否则读到的是 0，又会乱转
      if (hs->spin_motor->motor_can_instance->rx_id != 0 && hs->spin_motor->measure.ecd != 0) {

        // 2. 将当前的“实际总角度”赋值给“锁定目标”
        hs->spin_lock_angle = hs->spin_motor->measure.total_angle;

        // 3. 将当前的“实际总角度”赋值给 PID 内部的 Ref (防止积分器在 0 处积累)
        hs->spin_motor->motor_controller.pid_ref = hs->spin_motor->measure.total_angle;

        // 4. 标记初始化完成，以后不再执行这段
        hs->is_first_loop = false;

        // 5. 顺便把锁定位也置为 true，让它默认就是锁住当前姿态
        hs->spin_is_locked = true;
      } else {
        // 如果还没收到电机数据，就直接 return，不要执行后面的 PID 计算
        // 等下一轮循环再来看
        DJIMotorTask();
        return;
      }
    }
    // 读取左侧拨杆状态 (switch_left)
    if (switch_is_mid(rc_data->rc.switch_left)) {
      // ===========================
      // 【中档】：自动旋转 (速度环)
      // ===========================
      // 1. 解锁标志位，这样下次停车时会重新记录角度
      hs->spin_is_locked = false;

      // 2. 切到速度环
      DJIMotorOuterLoop(hs->spin_motor, SPEED_LOOP);

      // 3. 设定旋转速度
      DJIMotorSetPIDRef(hs->spin_motor, SPIN_TARGET_SPEED);

    }
    else if (switch_is_up(rc_data->rc.switch_left)){
      hs->spin_is_locked = false;

      // 2. 切到速度环
      DJIMotorOuterLoop(hs->spin_motor, SPEED_LOOP);

      // 3. 设定旋转速度
      DJIMotorSetPIDRef(hs->spin_motor, SPIN_TARGET_SPEED_LOW);
    }
    else {
      // ===========================
      // 【上/下档】：大力锁死 (角度环)
      // ===========================

      // 1. 如果还没锁住（刚从旋转状态切过来），立刻捕获当前位置
      if (hs->spin_is_locked == false) {
        hs->spin_lock_angle = hs->spin_motor->measure.total_angle;
        hs->spin_is_locked = true;
      }

      // 2. 切到角度环 (Position Loop)
      DJIMotorOuterLoop(hs->spin_motor, ANGLE_LOOP);

      // 3. 设定目标为刚才记录的角度
      DJIMotorSetPIDRef(hs->spin_motor, hs->spin_lock_angle);
    }
  }

  // -------------------------------------------
  // 状态机切换逻辑 (仿照 Dart)
  // -------------------------------------------
  // 下档：Debug (复位/手动)
  if (switch_is_down(rc_data->rc.switch_right)) {
    robot->current_mode = MODE_HS_DEBUG;
  }
  // 中档：校准 (自动找零)
  else if (switch_is_mid(rc_data->rc.switch_right)) {
    robot->current_mode = MODE_HS_CALI;
  }
  // 上档：自动 (往复跑)
  else if (switch_is_up(rc_data->rc.switch_right)) {
    robot->current_mode = MODE_HS_AUTO;
  }

  // 执行对应逻辑
  switch (robot->current_mode) {
    case MODE_HS_DEBUG:
      HighSpeedDebugHandler();
      break;
    case MODE_HS_CALI:
      HighSpeedCalibrationHandler();
      break;
    case MODE_HS_AUTO:
      HighSpeedAutoHandler();
      break;
  }

  // 发送 CAN
  DJIMotorTask();
}