/**
 * @file referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */
#include "referee_task.h"
#include "rm_referee.h"
#include "referee_UI.h"
#include "string.h"
#include "cmsis_os.h"

static referee_info_t *referee_recv_info;            // 接收到的裁判系统数据
uint8_t UI_Seq;                                      // 包序号，供整个referee文件使用
// @todo 不应该使用全局变量

// 添加共享数据变量
static Referee_Interactive_info_t ui_shared_data = {0};

/**
 * @brief  判断各种ID，选择客户端ID
 * @param  referee_info_t *referee_recv_info
 * @retval none
 * @attention
 */
static void DeterminRobotID()
{
    // id小于7是红色,大于7是蓝色,0为红色，1为蓝色   #define Robot_Red 0    #define Robot_Blue 1
    referee_recv_info->referee_id.Robot_Color = referee_recv_info->GameRobotState.robot_id > 7 ? Robot_Blue : Robot_Red;
    referee_recv_info->referee_id.Robot_ID = referee_recv_info->GameRobotState.robot_id;
    referee_recv_info->referee_id.Cilent_ID = 0x0100 + referee_recv_info->referee_id.Robot_ID; // 计算客户端ID
    referee_recv_info->referee_id.Receiver_Robot_ID = 0;
}


static Graph_Data_t UI_shoot_line[10]; // 射击准线
static Graph_Data_t UI_Energy[3];      // 电容能量条
static String_Data_t UI_State_sta[6];  // 机器人状态,静态只需画一次
static String_Data_t UI_State_dyn[6];  // 机器人状态,动态先add才能change
static uint32_t shoot_line_location[10] = {540, 960, 490, 515, 565};

// 云台俯仰角表盘
// static Graph_Data_t UI_pitch_arc;          // 半圆弧
static Graph_Data_t UI_pitch_ticks[7];     // 刻度线（-90, -60, -30, 0, 30, 60, 90）
static String_Data_t UI_pitch_labels[7];   // 刻度标签
static Graph_Data_t UI_pitch_needle;       // 指针
static String_Data_t UI_pitch_value;       // 当前角度值显示

void MyUIInit()
{
    if (!referee_recv_info->init_flag)
        vTaskDelete(NULL); // 如果没有初始化裁判系统则直接删除ui任务
    while (referee_recv_info->GameRobotState.robot_id == 0)
        osDelay(100); // 若还未收到裁判系统数据,等待一段时间后再检查

    DeterminRobotID();                                            // 确定ui要发送到的目标客户端
    UIDelete(&referee_recv_info->referee_id, UI_Data_Del_ALL, 0); // 清空UI

    // 绘制发射基准线
    UILineDraw(&UI_shoot_line[0], "sl0", UI_Graph_ADD, 7, UI_Color_White, 3, 710, shoot_line_location[0], 1210, shoot_line_location[0]);
    UILineDraw(&UI_shoot_line[1], "sl1", UI_Graph_ADD, 7, UI_Color_White, 3, shoot_line_location[1], 340, shoot_line_location[1], 740);
    UILineDraw(&UI_shoot_line[2], "sl2", UI_Graph_ADD, 7, UI_Color_Yellow, 2, 810, shoot_line_location[2], 1110, shoot_line_location[2]);
    UILineDraw(&UI_shoot_line[3], "sl3", UI_Graph_ADD, 7, UI_Color_Yellow, 2, 810, shoot_line_location[3], 1110, shoot_line_location[3]);
    UILineDraw(&UI_shoot_line[4], "sl4", UI_Graph_ADD, 7, UI_Color_Yellow, 2, 810, shoot_line_location[4], 1110, shoot_line_location[4]);
    UIGraphRefresh(&referee_recv_info->referee_id, 5, UI_shoot_line[0], UI_shoot_line[1], UI_shoot_line[2], UI_shoot_line[3], UI_shoot_line[4]);

    // 绘制车辆状态标志指示
    UICharDraw(&UI_State_sta[0], "ss0", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 150, 750, "chassis:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[0]);
    UICharDraw(&UI_State_sta[1], "ss1", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 150, 700, "gimbal:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[1]);
    UICharDraw(&UI_State_sta[2], "ss2", UI_Graph_ADD, 8, UI_Color_Orange, 15, 2, 150, 650, "shoot:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[2]);
    UICharDraw(&UI_State_sta[3], "ss3", UI_Graph_ADD, 8, UI_Color_Pink, 15, 2, 150, 600, "frict:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[3]);
    UICharDraw(&UI_State_sta[4], "ss4", UI_Graph_ADD, 8, UI_Color_Pink, 15, 2, 150, 550, "lid:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[4]);

    // 绘制车辆状态标志，动态
    // 由于初始化时xxx_last_mode默认为0，所以此处对应UI也应该设为0时对应的UI，防止模式不变的情况下无法置位flag，导致UI无法刷新
    UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 270, 750, "zeroforce");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[0]);
    UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 270, 700, "zeroforce");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[1]);
    UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_ADD, 8, UI_Color_Orange, 15, 2, 270, 650, "off");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[2]);
    UICharDraw(&UI_State_dyn[3], "sd3", UI_Graph_ADD, 8, UI_Color_Pink, 15, 2, 270, 600, "off");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[3]);
    UICharDraw(&UI_State_dyn[4], "sd4", UI_Graph_ADD, 8, UI_Color_Pink, 15, 2, 270, 550, "open ");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[4]);

    // 底盘功率显示，静态
    UICharDraw(&UI_State_sta[5], "ss5", UI_Graph_ADD, 7, UI_Color_Green, 18, 2, 620, 230, "Power:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[5]);
    // 能量条框
    UIRectangleDraw(&UI_Energy[0], "ss6", UI_Graph_ADD, 7, UI_Color_Green, 2, 720, 140, 1220, 180);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_Energy[0]);

    // 底盘功率显示,动态
    UIFloatDraw(&UI_Energy[1], "sd5", UI_Graph_ADD, 8, UI_Color_Green, 18, 2, 2, 750, 230, 24000);
    // 能量条初始状态
    UILineDraw(&UI_Energy[2], "sd6", UI_Graph_ADD, 8, UI_Color_Pink, 30, 720, 160, 1020, 160);
    UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_Energy[1], UI_Energy[2]);
}

/**
 * @brief 检测UI相关数据的变化
 */
static void UIChangeCheck(Referee_Interactive_info_t *_Interactive_data)
{
    // 底盘模式变化
    if (_Interactive_data->chassis_mode != _Interactive_data->chassis_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.chassis_flag = 1;
        _Interactive_data->chassis_last_mode = _Interactive_data->chassis_mode;
    }

    // 云台模式变化
    if (_Interactive_data->gimbal_mode != _Interactive_data->gimbal_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.gimbal_flag = 1;
        _Interactive_data->gimbal_last_mode = _Interactive_data->gimbal_mode;
    }

    // 发射模式变化
    if (_Interactive_data->shoot_mode != _Interactive_data->shoot_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.shoot_flag = 1;
        _Interactive_data->shoot_last_mode = _Interactive_data->shoot_mode;
    }

    // 摩擦轮模式变化
    if (_Interactive_data->friction_mode != _Interactive_data->friction_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.friction_flag = 1;
        _Interactive_data->friction_last_mode = _Interactive_data->friction_mode;
    }

    // 功率变化
    if (_Interactive_data->Chassis_Power_Data.chassis_power_mx !=
        _Interactive_data->Chassis_last_Power_Data.chassis_power_mx)
    {
        _Interactive_data->Referee_Interactive_Flag.Power_flag = 1;
        _Interactive_data->Chassis_last_Power_Data.chassis_power_mx =
            _Interactive_data->Chassis_Power_Data.chassis_power_mx;
    }

    // 俯仰角变化
    if (fabsf(_Interactive_data->pitch_angle - _Interactive_data->last_pitch_angle) > 0.1f)
    {
      _Interactive_data->Referee_Interactive_Flag.pitch_flag = 1;
      _Interactive_data->last_pitch_angle = _Interactive_data->pitch_angle;
    }
}

/**
 * @brief 刷新动态UI
 */
void MyUIRefresh(Referee_Interactive_info_t *_Interactive_data)
{
    // 1. 检测变化
    UIChangeCheck(_Interactive_data);

    // 2. 根据标志位刷新对应的UI

    // 底盘模式变化
    if (_Interactive_data->Referee_Interactive_Flag.chassis_flag == 1)
    {
        const char* mode_str = "zeroforce";
        if (_Interactive_data->chassis_mode == CHASSIS_ROTATE) {
            mode_str = "rotate";
        } else if (_Interactive_data->chassis_mode == CHASSIS_FOLLOW) {
            mode_str = "follow";
        } else if (_Interactive_data->chassis_mode == CHASSIS_POWER_OFF) {
            mode_str = "off";
        }

        UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_Change, 8, UI_Color_Main,
                   15, 2, 270, 750, mode_str);
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[0]);
        _Interactive_data->Referee_Interactive_Flag.chassis_flag = 0;
    }

    // 云台模式变化
    if (_Interactive_data->Referee_Interactive_Flag.gimbal_flag == 1)
    {
        const char* mode_str = "zeroforce";
        if (_Interactive_data->gimbal_mode == GIMBAL_ON) {
            mode_str = "normal";
        } else if (_Interactive_data->gimbal_mode == GIMBAL_VISION) {
            mode_str = "vision";
        } else if (_Interactive_data->gimbal_mode == GIMBAL_POWER_OFF) {
            mode_str = "off";
        }

        UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Yellow,
                   15, 2, 270, 700, mode_str);
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[1]);
        _Interactive_data->Referee_Interactive_Flag.gimbal_flag = 0;
    }

    // 发射模式变化
    if (_Interactive_data->Referee_Interactive_Flag.shoot_flag == 1)
    {
        const char* mode_str = "off";
        if (_Interactive_data->shoot_mode == SHOOT_ON) {
            mode_str = "on";
        }

        UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_Change, 8, UI_Color_Orange,
                   15, 2, 270, 650, mode_str);
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[2]);
        _Interactive_data->Referee_Interactive_Flag.shoot_flag = 0;
    }

    // 摩擦轮模式变化
    if (_Interactive_data->Referee_Interactive_Flag.friction_flag == 1)
    {
        const char* mode_str = "off";
        if (_Interactive_data->friction_mode == FRICTION_ON) {
            mode_str = "on";
        }

        UICharDraw(&UI_State_dyn[3], "sd3", UI_Graph_Change, 8, UI_Color_Pink,
                   15, 2, 270, 600, mode_str);
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[3]);
        _Interactive_data->Referee_Interactive_Flag.friction_flag = 0;
    }

    // 功率变化
    if (_Interactive_data->Referee_Interactive_Flag.Power_flag == 1)
    {
        // 更新功率数值显示
        uint32_t power_value = (uint32_t)(_Interactive_data->Chassis_Power_Data.chassis_power_mx * 1000);
        UIFloatDraw(&UI_Energy[1], "sd5", UI_Graph_Change, 8, UI_Color_Green,
                    18, 2, 2, 750, 230, power_value);

        // 更新能量条长度
        uint32_t energy_end_x = 720 + (uint32_t)(_Interactive_data->Chassis_Power_Data.chassis_power_mx * 30);
        if (energy_end_x > 1220) energy_end_x = 1220;
        if (energy_end_x < 720) energy_end_x = 720;

        UILineDraw(&UI_Energy[2], "sd6", UI_Graph_Change, 8, UI_Color_Pink,
                   30, 720, 160, energy_end_x, 160);

        // 使用UIGraphRefresh发送两个图形
        UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_Energy[1], UI_Energy[2]);
        _Interactive_data->Referee_Interactive_Flag.Power_flag = 0;
    }
}

// 添加数据更新接口
void UpdateUIData(Chassis_Mode_e chassis_mode, Gimbal_Mode_e gimbal_mode,
                  Shoot_Mode_e shoot_mode, Friction_Mode_e friction_mode,float pitch_angle) {
  ui_shared_data.chassis_mode = chassis_mode;
  ui_shared_data.gimbal_mode = gimbal_mode;
  ui_shared_data.shoot_mode = shoot_mode;
  ui_shared_data.friction_mode = friction_mode;
}

/**
 * @brief UI任务，10Hz频率运行
 */
// 添加UITask函数
void UITask() {
  static uint8_t ui_task_init = 0;
  static uint32_t last_update_time = 0;

  // 控制刷新频率为10Hz（100ms）
  uint32_t current_time = HAL_GetTick();
  if (current_time - last_update_time < 100) {
    return;
  }
  last_update_time = current_time;

  // 等待裁判系统初始化完成
  if (!ui_task_init) {
    if (referee_recv_info && referee_recv_info->init_flag) {
      ui_task_init = 1;
    }
    return;
  }

  // 复制共享数据到局部变量
  Referee_Interactive_info_t local_data = ui_shared_data;

  // 从裁判系统获取功率数据
  if (referee_recv_info) {
    local_data.Chassis_Power_Data.chassis_power_mx =
        referee_recv_info->PowerHeatData.chassis_power;
  }

  // 刷新UI
  MyUIRefresh(&local_data);
}