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
static Graph_Data_t UI_pitch_ticks[7];     // 刻度线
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

    // 俯仰角仪表盘刻度线和指针初始化
    // 圆心：(960, 540)，半径为394
    uint32_t center_x = 960;  // 圆心X坐标
    uint32_t center_y = 540;  // 圆心Y坐标
    uint32_t radius = 394;    // 半径

    // 主刻度：50、70、90、110、130度
    const int main_ticks[] = {50, 70, 90, 110, 130};
    const char* main_labels[] = {"50", "70", "90", "110", "130"};
    // 中间小刻度：60、80、100、120度
    const int sub_ticks[] = {60, 80, 100, 120};

    // 绘制主刻度线和标签
    for (int i = 0; i < 5; i++) {
      // 角度转换：将刻度角度转换为UI角度（正右方为90°）
      // 在UI中，0度对应正右方，顺时针为正
      // 所以：ui_angle = 90 - main_ticks[i] + 90 = 180 - main_ticks[i]
      float ui_angle = 180.0f - (float)main_ticks[i];
      float angle_rad = ui_angle * 3.1415926535f / 180.0f;
      uint32_t tick_length = 20; // 主刻度线长度

      // 刻度线起点（圆弧上的点）
      uint32_t start_x = center_x + (uint32_t)(radius * cosf(angle_rad));
      uint32_t start_y = center_y - (uint32_t)(radius * sinf(angle_rad));
      // 刻度线终点（向内延伸）
      uint32_t end_x = center_x + (uint32_t)((radius - tick_length) * cosf(angle_rad));
      uint32_t end_y = center_y - (uint32_t)((radius - tick_length) * sinf(angle_rad));

      // 绘制主刻度线
      char graph_name[3] = {0};
      graph_name[0] = 'p';
      graph_name[1] = 't';
      graph_name[2] = '0' + i;

      UILineDraw(&UI_pitch_ticks[i], graph_name, UI_Graph_ADD, 8, UI_Color_Green,
                 2, start_x, start_y, end_x, end_y);

      // 绘制刻度标签（在刻度线内侧）
      uint32_t label_x = center_x + (uint32_t)((radius - tick_length - 25) * cosf(angle_rad)) - 8;
      uint32_t label_y = center_y - (uint32_t)((radius - tick_length - 25) * sinf(angle_rad)) - 6;

      char label_name[3] = {0};
      label_name[0] = 'p';
      label_name[1] = 'l';
      label_name[2] = '0' + i;

      UICharDraw(&UI_pitch_labels[i], label_name, UI_Graph_ADD, 8, UI_Color_Green,
                 12, 1, label_x, label_y, main_labels[i]);
    }

  // 绘制中间小刻度线（60、80、100、120度）
  for (int i = 0; i < 4; i++) {
    float ui_angle = 180.0f - (float)sub_ticks[i];
    float angle_rad = ui_angle * 3.1415926535f / 180.0f;
    uint32_t tick_length = 10; // 小刻度线长度

    uint32_t start_x = center_x + (uint32_t)(radius * cosf(angle_rad));
    uint32_t start_y = center_y - (uint32_t)(radius * sinf(angle_rad));
    uint32_t end_x = center_x + (uint32_t)((radius - tick_length) * cosf(angle_rad));
    uint32_t end_y = center_y - (uint32_t)((radius - tick_length) * sinf(angle_rad));
    char graph_name[3] = {0};
    graph_name[0] = 'p';
    graph_name[1] = 's';
    graph_name[2] = '0' + i;

    // 使用临时变量存储小刻度线
    static Graph_Data_t UI_sub_ticks[4];
    UILineDraw(&UI_sub_ticks[i], graph_name, UI_Graph_ADD, 8, UI_Color_Green,
               1, start_x, start_y, end_x, end_y);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_sub_ticks[i]);
  }

  // 发送主刻度线和标签
  for (int i = 0; i < 5; i++) {
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_pitch_ticks[i]);
    UICharRefresh(&referee_recv_info->referee_id, UI_pitch_labels[i]);
  }
  // 初始化指针（指向90度，即正右方）
  float angle_rad_90 = (180.0f - 90.0f) * 3.1415926535f / 180.0f;
  uint32_t needle_end_x = center_x + (uint32_t)(radius * cosf(angle_rad_90));
  uint32_t needle_end_y = center_y - (uint32_t)(radius * sinf(angle_rad_90));

  UILineDraw(&UI_pitch_needle, "pn0", UI_Graph_ADD, 9, UI_Color_Pink,
             3, center_x, center_y, needle_end_x, needle_end_y);
  UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_pitch_needle);

  // 初始化角度值显示（放在圆心下方）
  UICharDraw(&UI_pitch_value, "pv0", UI_Graph_ADD, 9, UI_Color_White,
             18, 2, center_x - 30, center_y + 50, "90.0°");
  UICharRefresh(&referee_recv_info->referee_id, UI_pitch_value);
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
        // uint32_t energy_end_x = 720 + (uint32_t)(_Interactive_data->Chassis_Power_Data.chassis_power_mx * 30);

        // 修正：绿框范围720-1220，宽度500像素
        // 假设最大功率为200W，每瓦对应2.5像素
        float power = _Interactive_data->Chassis_Power_Data.chassis_power_mx;
        float max_power = 200.0f;

        // 计算功率条长度（720到1220之间）
        uint32_t energy_end_x;
        if (power <= 0) {
          energy_end_x = 720;
        } else if (power >= max_power) {
          energy_end_x = 1220;
        } else {
          // 线性映射：720 + (power/max_power) * 500
          energy_end_x = 720 + (uint32_t)((power / max_power) * 500.0f);
        }
        // if (energy_end_x > 1220) energy_end_x = 1220;
        // if (energy_end_x < 720) energy_end_x = 720;

        UILineDraw(&UI_Energy[2], "sd6", UI_Graph_Change, 8, UI_Color_Pink,
                   30, 720, 160, energy_end_x, 160);

        // 使用UIGraphRefresh发送两个图形
        UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_Energy[1], UI_Energy[2]);
        _Interactive_data->Referee_Interactive_Flag.Power_flag = 0;
    }

    // 俯仰角变化
    if (_Interactive_data->Referee_Interactive_Flag.pitch_flag == 1)
    {
        float pitch = _Interactive_data->pitch_angle;

        // 注意：这里的pitch是云台实际的俯仰角
        // 我们需要将其映射到50-130度的显示范围

        // 圆心坐标和半径
        uint32_t center_x = 960;
        uint32_t center_y = 540;
        uint32_t radius = 394;

        // 将实际俯仰角映射到50-130度范围
        // 假设云台实际俯仰角范围是[-40°, 40°]，映射到[50°, 130°]
        // 可以根据实际情况调整映射关系
        float min_pitch = -40.0f;   // 云台最小俯仰角
        float max_pitch = 40.0f;    // 云台最大俯仰角
        float display_angle;

        // 限制实际俯仰角范围
        if (pitch < min_pitch) pitch = min_pitch;
        if (pitch > max_pitch) pitch = max_pitch;

        // 线性映射：将[min_pitch, max_pitch]映射到[50, 130]
        display_angle = 50.0f + ((pitch - min_pitch) / (max_pitch - min_pitch)) * 80.0f;

        // 限制显示角度在50-130范围内
        if (display_angle < 50.0f) display_angle = 50.0f;
        if (display_angle > 130.0f) display_angle = 130.0f;

        // 更新指针位置
        // 角度转换：将显示角度转换为UI角度
        // ui_angle = 180 - display_angle
        float ui_angle = 180.0f - display_angle;
        float angle_rad = ui_angle * 3.1415926535f / 180.0f;

        // 指针端点坐标
        uint32_t end_x = center_x + (uint32_t)(radius * cosf(angle_rad));
        uint32_t end_y = center_y - (uint32_t)(radius * sinf(angle_rad));

        // 根据实际俯仰角改变指针颜色
        uint32_t needle_color = UI_Color_Pink; // 默认粉色
        if (fabsf(pitch) > 30.0f) {
            needle_color = UI_Color_Purplish_red; // 红色警告
        } else if (fabsf(pitch) > 15.0f) {
            needle_color = UI_Color_Orange; // 橙色
        }

        UILineDraw(&UI_pitch_needle, "pn0", UI_Graph_Change, 9, needle_color,
                   3, center_x, center_y, end_x, end_y);

        // 更新角度值显示（显示实际俯仰角）
        char pitch_str[10];
        int len = snprintf(pitch_str, sizeof(pitch_str), "%.1f°", pitch);
        if (len < 0 || len >= sizeof(pitch_str)) {
            strcpy(pitch_str, "ERR");
        }

        UICharDraw(&UI_pitch_value, "pv0", UI_Graph_Change, 9, UI_Color_White,
                   18, 2, center_x - 30, center_y + 50, pitch_str);

        // 发送更新
        UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_pitch_needle);
        UICharRefresh(&referee_recv_info->referee_id, UI_pitch_value);

        _Interactive_data->Referee_Interactive_Flag.pitch_flag = 0;
    }

}

// 添加数据更新接口
void UpdateUIData(Chassis_Mode_e chassis_mode, Gimbal_Mode_e gimbal_mode,
                  Shoot_Mode_e shoot_mode, Friction_Mode_e friction_mode,float pitch_angle) {
  ui_shared_data.chassis_mode = chassis_mode;
  ui_shared_data.gimbal_mode = gimbal_mode;
  ui_shared_data.shoot_mode = shoot_mode;
  ui_shared_data.friction_mode = friction_mode;
  ui_shared_data.pitch_angle = pitch_angle;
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