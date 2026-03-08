//
// Created by PC on 2025/12/22.
//
#ifndef CONTROL_2026_ROBOT_CONFIG_H
#define CONTROL_2026_ROBOT_CONFIG_H

/* ================= 硬件 ID 配置 ================= */
#define TRACK_MOTOR_ID 2  // 3508 履带电机 (CAN1)
#define SPIN_MOTOR_ID  3  // 6020 旋转电机 (CAN1)

/* ================= 运动参数 ================= */
// 你测出来的 3米行程 (Delta ECD)
#define TRACK_DISTANCE_DELTA  272000.0f //161700
// 6020 恒定转速 (0.4 rev/s)
// 0.4 * 360 = 144 deg/s
#define SPIN_TARGET_SPEED     300.0f //改这个 目标252 改大一下
#define SPIN_TARGET_SPEED_LOW 160.0f //

// 校准参数
#define TRACK_CALI_SPEED      -4000.0f   // 撞墙速度 (不要太快，也不要太慢)

/* ================= 3508 履带电机配置 ================= */
#define TRACK_3508_CONFIG(can_h, _id, _reverse)                                      \
  {                                                                                  \
      .motor_type = M3508,                                                           \
      .can_init_config = {.can_handle = can_h, .tx_id = _id},                        \
      .controller_setting_init_config = {                                            \
          .angle_feedback_source = MOTOR_FEED,                                       \
          .speed_feedback_source = MOTOR_FEED,                                       \
          .outer_loop_type = SPEED_LOOP,                                             \
          .close_loop_type = SPEED_LOOP | ANGLE_LOOP,                                \
          .motor_reverse_flag = _reverse,                                            \
          .feedback_reverse_flag = (_reverse == MOTOR_DIRECTION_REVERSE) ? FEEDBACK_DIRECTION_REVERSE : FEEDBACK_DIRECTION_NORMAL, \
      },                                                                             \
      .controller_param_init_config = {                                              \
          .speed_PID = {                                                             \
              .Kp = 2.0f, .Ki = 0.0f, .Kd = 0.0f,                                    \
              .MaxOut = 30000.0f, .IntegralLimit = 8000.0f,                                            \
              .Improve = PID_Integral_Limit | PID_Trapezoid_Intergral | PID_ErrorHandle, \
          },                                                                         \
          .angle_PID = {                                                             \
              .Kp = 10.0f, .Ki = 0.0f, .Kd = 0.0f,                                    \
              .MaxOut = 100000.0f, /* 限制自动模式最大速度45000 */                           \
              .Improve = PID_Integral_Limit,                                         \
          },                                                                         \
      },                                                                             \
  }

/* ================= 6020 旋转电机配置 (单环速度) ================= */
#define SPIN_6020_CONFIG(can_h, _id)                                                 \
  {                                                                                  \
      .motor_type = GM6020,                                                          \
      .can_init_config = {.can_handle = can_h, .tx_id = _id},                        \
      .controller_setting_init_config = {                                            \
          .angle_feedback_source = MOTOR_FEED,                                       \
          .speed_feedback_source = MOTOR_FEED,                                       \
          .outer_loop_type = SPEED_LOOP,                                           \
          .close_loop_type = SPEED_LOOP | ANGLE_LOOP,                                \
          .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,                              \
          .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,                        \
      },                                                                             \
      .controller_param_init_config = {                                              \
          .speed_PID = {                                                             \
              .Kp = 60.0f, .Ki = 4.1f, .Kd = 0.0f,                                   \
              .MaxOut = 20000.0f, .IntegralLimit = 5000.0f,                          \
              .Improve = PID_Integral_Limit,                                         \
          },                                                                         \
              .angle_PID = {                                                             \
              .Kp = 45.0f, .Ki = 0.0f, .Kd = 0.5f,                                   \
              .MaxOut = 10000.0f, /* 限制纠偏时的最大速度 */                          \
              .Improve = PID_Integral_Limit,                                         \
          },                                                                         \
      },                                                                             \
  }

#endif