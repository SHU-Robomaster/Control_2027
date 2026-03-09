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
#include "robot.h"

static referee_info_t *referee_recv_info;            // 接收到的裁判系统数据
RobotInstance* robotdata;
uint8_t UI_Seq;                                      // 包序号，供整个referee文件使用
// @todo 不应该使用全局变量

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
static String_Data_t UI_State_sta[6];  // 机器人状态，静态只需画一次
static String_Data_t UI_State_dyn[6];  // 机器人状态，动态先 add 才能 change
static uint32_t shoot_line_location[10] = {540, 960, 490, 515, 565};

static Graph_Data_t Line_DecoMid;
static Graph_Data_t Arc_DecoUp;
static Graph_Data_t Arc_DecoDown;

// === 工程机器人 UI 变量 ===
static String_Data_t UI_engineer_mode_text[3];   // 机器人模式显示 (G 键控制)
static String_Data_t UI_grab_control_text[3];    // 机械臂控制模式显示 (F 键控制)
static String_Data_t UI_gripper_status_text[2];  // 夹爪状态显示
static Graph_Data_t UI_motor_angle_bar[5];       // 5 个电机角度条
static String_Data_t UI_motor_angle_value[5];    // 5 个电机角度数值

typedef enum
{
    LID_CLOSE = 0,
    LID_OPEN
} lid_mode_e;

typedef struct
{
    float chassis_power_mx; // 最大功率限制
    float chassis_power;    // 当前功率
} Chassis_Power_Data_s;

// typedef struct
// {
//     uint32_t chassis_flag : 1;
//     uint32_t gimbal_flag : 1;
//     uint32_t shoot_flag : 1;
//     uint32_t lid_flag : 1;
//     uint32_t friction_flag : 1;
//     uint32_t Power_flag : 1;
// } Referee_Interactive_Flag_t;

typedef struct
{
    Referee_Interactive_Flag_t Referee_Interactive_Flag;
    // 为 UI 绘制以及交互数据所用
    Chassis_Mode_e chassis_mode;    // 底盘模式
    
    // === 工程机器人数据 ===
    Robot_Mode_e robot_mode;         // 机器人模式 (G 键控制): 0-断电，1-行车，2-兑换，3-上台阶，4-急停
    GrabControlMode_e grab_control_mode;  // 机械臂控制模式 (F 键控制): 0-键鼠，1-自定义，2-半自动
    uint8_t gripper_opened;          // 夹爪状态：0-关闭，1-打开
    float motor_angles[5];           // 5 个电机的角度

    // 上一次的模式，用于 flag 判断
    Chassis_Mode_e chassis_last_mode;
    
    // === 工程机器人上一次状态 ===
    Robot_Mode_e last_robot_mode;           // 上一次机器人模式
    GrabControlMode_e last_grab_control_mode;  // 上一次机械臂控制模式
    uint8_t last_gripper_opened;            // 上一次夹爪状态
    float last_motor_angles[5];             // 上一次电机角度
} Referee_Interactive_info_t;

static Referee_Interactive_info_t interactive_data;

// 检测 UI 变化的函数
static void UIChangeCheck(Referee_Interactive_info_t *_Interactive_data)
{
    // 底盘模式变化检测
    if (_Interactive_data->chassis_mode != _Interactive_data->chassis_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.chassis_flag = 1;
        _Interactive_data->chassis_last_mode = _Interactive_data->chassis_mode;
    }
    
    // === 工程机器人变化检测 ===
    
    // 机器人模式变化检测 (G 键控制)
    if (_Interactive_data->robot_mode != _Interactive_data->last_robot_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.robot_mode_flag = 1;
        _Interactive_data->last_robot_mode = _Interactive_data->robot_mode;
    }
    
    // 机械臂控制模式变化检测 (F 键控制)
    if (_Interactive_data->grab_control_mode != _Interactive_data->last_grab_control_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.grab_control_flag = 1;
        _Interactive_data->last_grab_control_mode = _Interactive_data->grab_control_mode;
    }
    
    // 夹爪状态变化检测
    if (_Interactive_data->gripper_opened != _Interactive_data->last_gripper_opened)
    {
        _Interactive_data->Referee_Interactive_Flag.gripper_flag = 1;
        _Interactive_data->last_gripper_opened = _Interactive_data->gripper_opened;
    }
    
    // 电机角度变化检测 (任意一个电机角度变化超过 1 度)
    for (int i = 0; i < 5; i++)
    {
        if (fabsf(_Interactive_data->motor_angles[i] - _Interactive_data->last_motor_angles[i]) > 1.0f)
        {
            _Interactive_data->Referee_Interactive_Flag.motor_angle_flag = 1;
            for (int j = 0; j < 5; j++)
            {
                _Interactive_data->last_motor_angles[j] = _Interactive_data->motor_angles[j];
            }
            break;
        }
    }
}

// UI更新函数
static void MyUIRefresh(Referee_Interactive_info_t *interactive_data)
{
    // 更新底盘状态
    if (interactive_data->Referee_Interactive_Flag.chassis_flag == 1)
    {
        char *chassis_str;
        switch(interactive_data->chassis_mode)
        {
            case CHASSIS_POWER_OFF:
                chassis_str = "PowerOff";
                break;
            case CHASSIS_FOLLOW:
                chassis_str = "Follow";
                break;
            default:
                chassis_str = "unknown";
                break;
        }
        UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_Change, 8, UI_Color_Main, 15, 2, 270, 750, chassis_str);
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[0]);
        interactive_data->Referee_Interactive_Flag.chassis_flag = 0;
    }
      
      // === 工程机器人 UI 刷新 ===
      
      // 1. 机器人模式显示 (G 键控制)
      if (interactive_data->Referee_Interactive_Flag.robot_mode_flag == 1)
      {
          char *mode_str;
          uint32_t mode_color;
          switch (interactive_data->robot_mode)
          {
              case ROBOT_POWER_OFF:
                  mode_str = "PWR OFF";
                  mode_color = UI_Color_Orange;
                  break;
              case ROBOT_POWER_ON:
                  mode_str = "NORMAL";
                  mode_color = UI_Color_Green;
                  break;
              case ROBOT_EXCHANGE_MODE:
                  mode_str = "EXCHANGE";
                  mode_color = UI_Color_Cyan;
                  break;
              case ROBOT_CLIMB_MODE:
                  mode_str = "CLIMB";
                  mode_color = UI_Color_Yellow;
                  break;
              case ROBOT_EMERGENCY_STOP:
                  mode_str = "E-STOP";
                  mode_color = UI_Color_Orange;
                  break;
              default:
                  mode_str = "UNKNOWN";
                  mode_color = UI_Color_White;
                  break;
          }
          UICharDraw(&UI_engineer_mode_text[0], "em0", UI_Graph_Change, 7, mode_color, 20, 3, 100, 100, mode_str);
          UICharRefresh(&referee_recv_info->referee_id, UI_engineer_mode_text[0]);
          interactive_data->Referee_Interactive_Flag.robot_mode_flag = 0;
      }
      
      // 2. 机械臂控制模式显示 (F 键控制)
      if (interactive_data->Referee_Interactive_Flag.grab_control_flag == 1)
      {
          char *ctrl_str;
          uint32_t ctrl_color;
          switch (interactive_data->grab_control_mode)
          {
              case GRAB_CONTROL_KEYBOARD:
                  ctrl_str = "KEYBOARD";
                  ctrl_color = UI_Color_Green;
                  break;
              case GRAB_CONTROL_CUSTOM:
                  ctrl_str = "CUSTOM";
                  ctrl_color = UI_Color_Cyan;
                  break;
              case GRAB_CONTROL_HALF_AUTO:
                  ctrl_str = "HALF-AUTO";
                  ctrl_color = UI_Color_Yellow;
                  break;
              default:
                  ctrl_str = "UNKNOWN";
                  ctrl_color = UI_Color_White;
                  break;
          }
          UICharDraw(&UI_grab_control_text[0], "gc0", UI_Graph_Change, 7, ctrl_color, 18, 2, 100, 140, ctrl_str);
          UICharRefresh(&referee_recv_info->referee_id, UI_grab_control_text[0]);
          interactive_data->Referee_Interactive_Flag.grab_control_flag = 0;
      }
      
      // 3. 夹爪状态显示
      if (interactive_data->Referee_Interactive_Flag.gripper_flag == 1)
      {
          char *gripper_str;
          uint32_t gripper_color;
          if (interactive_data->gripper_opened)
          {
              gripper_str = "OPEN";
              gripper_color = UI_Color_Green;
          }
          else
          {
              gripper_str = "CLOSED";
              gripper_color = UI_Color_Pink;
          }
          UICharDraw(&UI_gripper_status_text[0], "gs0", UI_Graph_Change, 7, gripper_color, 18, 2, 100, 180, gripper_str);
          UICharRefresh(&referee_recv_info->referee_id, UI_gripper_status_text[0]);
          interactive_data->Referee_Interactive_Flag.gripper_flag = 0;
      }

      // 4. 5 个电机角度显示
      if (interactive_data->Referee_Interactive_Flag.motor_angle_flag == 1)
      {
          for (int i = 0; i < 5; i++)
          {
              // 绘制角度条背景框
              UIRectangleDraw(&UI_motor_angle_bar[i], "mb0", UI_Graph_Change, 7, UI_Color_White, 2,
                             100 + i * 120, 220, 200 + i * 120, 240);

              // 绘制角度数值
              char angle_buf[10];
              snprintf(angle_buf, sizeof(angle_buf), "%.1f°", interactive_data->motor_angles[i]);
              UICharDraw(&UI_motor_angle_value[i], "mv0", UI_Graph_Change, 7, UI_Color_Green, 16, 2,
                        100 + i * 120, 250, angle_buf);
          }

          // 批量发送图形更新
          UIGraphRefresh(&referee_recv_info->referee_id, 5,
                        UI_motor_angle_bar[0], UI_motor_angle_bar[1], UI_motor_angle_bar[2],
                        UI_motor_angle_bar[3], UI_motor_angle_bar[4]);

          // 发送文字更新
          for (int i = 0; i < 5; i++)
          {
              UICharRefresh(&referee_recv_info->referee_id, UI_motor_angle_value[i]);
          }

          interactive_data->Referee_Interactive_Flag.motor_angle_flag = 0;
      }
}

/**
 * @brief 初始化俯仰角仪表盘UI组件
 * @param[in] center_x 仪表盘圆心X坐标
 * @param[in] center_y 仪表盘圆心Y坐标
 * @param[in] radius 仪表盘半径
 * @return void
 */
void UIPitchGaugeInit(uint32_t center_x,uint32_t center_y,uint32_t radius) {
  // 主刻度：50、70、90、110、130度
  const int main_ticks[] = {50, 70, 90, 110, 130};
  const char* main_labels[] = {"50", "70", "90", "110", "130"};
  // 中间小刻度：60、80、100、120度
  const int sub_ticks[] = {60, 80, 100, 120};

  // 绘制主刻度线和标签
  for (int i = 0; i < 5; i++) {
    // 角度转换：UI角度 = 实际角度 - 90
    float ui_angle = 90.0f - (float)main_ticks[i];
    float angle_rad = ui_angle * 3.1415926535f / 180.0f;
    uint32_t tick_length = 27; // 主刻度线长度

    // 计算刻度线位置
    int32_t start_x = center_x + (int32_t)(radius * cosf(angle_rad));
    int32_t start_y = center_y - (int32_t)(radius * sinf(angle_rad));
    int32_t end_x = center_x + (int32_t)((radius - tick_length) * cosf(angle_rad));
    int32_t end_y = center_y - (int32_t)((radius - tick_length) * sinf(angle_rad));

    // 绘制主刻度线
    char graph_name[3] = {0};
    graph_name[0] = 'p';
    graph_name[1] = 't';
    graph_name[2] = '0' + i;

    UILineDraw(&UI_pitch_ticks[i], graph_name, UI_Graph_ADD, 8, UI_Color_White,
               7, start_x, start_y, end_x, end_y);

    // 绘制主刻度标签
    // int32_t label_x = center_x + (int32_t)((radius - tick_length - 25) * cosf(angle_rad)) - 8;
    // int32_t label_y = center_y - (int32_t)((radius - tick_length - 25) * sinf(angle_rad)) - 6;
    // 绘制主刻度标签
    // 方案3：根据角度动态计算标签位置，使标签贴合刻度线
    int32_t label_x, label_y;

    // 1. 计算标签基准位置（在刻度线末端）
    int32_t label_distance = radius - tick_length - 25;  // 标签离圆心的距离
    int32_t base_x = center_x + (int32_t)(label_distance * cosf(angle_rad));
    int32_t base_y = center_y - (int32_t)(label_distance * sinf(angle_rad));

    // 2. 估算文本大小（根据你的12号字体）
    int32_t text_width = 18;  // "130"这样的3个字符，每个大约6像素
    int32_t text_height = 12; // 12号字体高度大约12像素

    // 3. 根据角度动态调整标签位置
    // 使用cos和sin值判断刻度线的方向
    float cos_val = cosf(angle_rad);
    float sin_val = sinf(angle_rad);

    // 水平方向调整
    if (cos_val > 0.7f) { // 右侧（cos接近1）
      // 右侧刻度：文本应该左对齐，让文本在刻度线左边
      label_x = base_x - text_width;  // 文本宽度向左偏移
    } else if (cos_val < -0.7f) { // 左侧（cos接近-1）
      // 左侧刻度：文本应该右对齐
      label_x = base_x;  // 从基准点开始
    } else if (cos_val > 0.3f) { // 右偏中
      // 稍微向右偏：文本中心对齐
      label_x = base_x - text_width / 2;
    } else if (cos_val < -0.3f) { // 左偏中
      // 稍微向左偏：文本中心对齐
      label_x = base_x - text_width / 2;
    } else { // 中间区域（cos接近0）
      // 正上方或正下方：文本居中对齐
      label_x = base_x - text_width / 2;
    }

    // 垂直方向调整
    if (sin_val > 0.7f) { // 上方（sin接近1）
      // 上方刻度：文本应该在刻度线下方
      label_y = base_y;  // 从基准点开始（文本顶部在基准点）
    } else if (sin_val < -0.7f) { // 下方（sin接近-1）
      // 下方刻度：文本应该在刻度线上方
      label_y = base_y - text_height;  // 向上偏移文本高度
    } else if (sin_val > 0.3f) { // 上偏中
      // 稍微向上偏：文本垂直居中
      label_y = base_y - text_height / 2;
    } else if (sin_val < -0.3f) { // 下偏中
      // 稍微向下偏：文本垂直居中
      label_y = base_y - text_height / 2;
    } else { // 中间区域（sin接近0）
      // 正左或正右：文本垂直居中
      label_y = base_y - text_height / 2;
    }

    // 4. 微调：根据具体刻度进一步优化
    switch (main_ticks[i]) {
      case 50:  // 左上区域
        label_x -= 2;  // 稍微向左调整
        label_y += 4;  // 稍微向下调整
        break;
      case 70:  // 左中上
        label_x -= 1;
        label_y += 2;
        break;
      case 90:  // 正右
        // 已经调整得很好，保持
        break;
      case 110: // 右中下
        label_x -= 1;
        label_y -= 2;
        break;
      case 130: // 右下
        label_x -= 2;
        label_y -= 4;
        break;
    }

    char label_name[3] = {0};
    label_name[0] = 'p';
    label_name[1] = 'l';
    label_name[2] = '0' + i;

    UICharDraw(&UI_pitch_labels[i], label_name, UI_Graph_ADD, 8, UI_Color_White,
               12, 2, label_x, label_y, main_labels[i]);
  }

  // 绘制中间小刻度线（60、80、100、120度）
  for (int i = 0; i < 4; i++) {
    float ui_angle = 90.0f - (float)sub_ticks[i];
    float angle_rad = ui_angle * 3.1415926535f / 180.0f;
    uint32_t tick_length = 13; // 小刻度线长度

    int32_t start_x = center_x + (int32_t)(radius * cosf(angle_rad));
    int32_t start_y = center_y - (int32_t)(radius * sinf(angle_rad));
    int32_t end_x = center_x + (int32_t)((radius - tick_length) * cosf(angle_rad));
    int32_t end_y = center_y - (int32_t)((radius - tick_length) * sinf(angle_rad));

    // 绘制小刻度线
    char graph_name[3] = {0};
    graph_name[0] = 'p';
    graph_name[1] = 's';
    graph_name[2] = '0' + i;

    static Graph_Data_t UI_sub_ticks[4];
    UILineDraw(&UI_sub_ticks[i], graph_name, UI_Graph_ADD, 8, UI_Color_White,
               7, start_x, start_y, end_x, end_y);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_sub_ticks[i]);

    // 绘制短刻度标签
    // int32_t label_x = center_x + (int32_t)((radius - tick_length - 25) * cosf(angle_rad)) - 6;
    // int32_t label_y = center_y - (int32_t)((radius - tick_length - 25) * sinf(angle_rad)) - 5;
    //
    // char label_name[3] = {0};
    // label_name[0] = 'p';
    // label_name[1] = 'b';  // 'b' for sub label
    // label_name[2] = '0' + i;
    //
    // // 创建标签文本
    // char sub_label_text[4];
    // snprintf(sub_label_text, sizeof(sub_label_text), "%d", sub_ticks[i]);
    //
    // // 使用UI_pitch_labels数组的后面4个元素（假设有9个元素）
    // // 或者如果你不想用UI_pitch_labels，可以这样：
    // UICharDraw(&UI_pitch_labels[5 + i], label_name, UI_Graph_ADD, 8, UI_Color_White,
    //            12, 2, label_x, label_y, sub_label_text);
    // UICharRefresh(&referee_recv_info->referee_id, UI_pitch_labels[5 + i]);
  }

  // 发送主刻度线和标签
  for (int i = 0; i < 5; i++) {
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_pitch_ticks[i]);
    UICharRefresh(&referee_recv_info->referee_id, UI_pitch_labels[i]);
  }
}

//newend
void MyUIInit()
{
  robotdata=RobotGet();
  referee_recv_info=robotdata->referee_data;
     // if (!referee_recv_info->init_flag)
     //     vTaskDelete(NULL); // 如果没有初始化裁判系统则直接删除ui任务
    while (referee_recv_info->GameRobotState.robot_id == 0)
        osDelay(100); // 若还未收到裁判系统数据,等待一段时间后再检查
    DeterminRobotID();                                            // 确定ui要发送到的目标客户端
    UIDelete(&referee_recv_info->referee_id, UI_Data_Del_ALL, 0); // 清空UI

    // === 工程机器人 UI 初始化 ===
    
    // 1. 机器人模式显示 (G 键控制) - 静态标签
    UICharDraw(&UI_engineer_mode_text[1], "em1", UI_Graph_ADD, 7, UI_Color_White, 16, 2, 100, 70, "Robot Mode:");
    UICharRefresh(&referee_recv_info->referee_id, UI_engineer_mode_text[1]);
    // 动态值初始化为 PWR OFF
    UICharDraw(&UI_engineer_mode_text[0], "em0", UI_Graph_ADD, 7, UI_Color_Orange, 20, 3, 100, 100, "PWR OFF");
    UICharRefresh(&referee_recv_info->referee_id, UI_engineer_mode_text[0]);
    
    // 2. 机械臂控制模式显示 (F 键控制) - 静态标签
    UICharDraw(&UI_grab_control_text[1], "gc1", UI_Graph_ADD, 7, UI_Color_White, 16, 2, 100, 110, "Grab Control:");
    UICharRefresh(&referee_recv_info->referee_id, UI_grab_control_text[1]);
    // 动态值初始化为 KEYBOARD
    UICharDraw(&UI_grab_control_text[0], "gc0", UI_Graph_ADD, 7, UI_Color_Green, 18, 2, 100, 140, "KEYBOARD");
    UICharRefresh(&referee_recv_info->referee_id, UI_grab_control_text[0]);
    
    // 3. 夹爪状态显示 - 静态标签
    UICharDraw(&UI_gripper_status_text[1], "gs1", UI_Graph_ADD, 7, UI_Color_White, 16, 2, 100, 150, "Gripper:");
    UICharRefresh(&referee_recv_info->referee_id, UI_gripper_status_text[1]);
    // 动态值初始化为 CLOSED
    UICharDraw(&UI_gripper_status_text[0], "gs0", UI_Graph_ADD, 7, UI_Color_Pink, 18, 2, 100, 180, "CLOSED");
    UICharRefresh(&referee_recv_info->referee_id, UI_gripper_status_text[0]);
    
    // 4. 电机角度显示标题
    UICharDraw(&UI_motor_angle_value[5], "mt0", UI_Graph_ADD, 7, UI_Color_Cyan, 18, 3, 100, 190, "Motor Angles:");
    UICharRefresh(&referee_recv_info->referee_id, UI_motor_angle_value[5]);
    
    // 初始化 5 个电机角度条和数值
    for (int i = 0; i < 5; i++)
    {
        // 绘制角度条背景框
        UIRectangleDraw(&UI_motor_angle_bar[i], "mb0", UI_Graph_ADD, 7, UI_Color_White, 2, 
                       100 + i * 120, 220, 200 + i * 120, 240);
        
        // 绘制电机编号标签
        char motor_label[20];
        snprintf(motor_label, sizeof(motor_label), "M%d", i + 1);
        UICharDraw(&UI_motor_angle_value[i], "mv0", UI_Graph_ADD, 7, UI_Color_Green, 16, 2, 
                  100 + i * 120, 250, motor_label);
    }
    
    // 批量发送图形更新
    UIGraphRefresh(&referee_recv_info->referee_id, 5, 
                  UI_motor_angle_bar[0], UI_motor_angle_bar[1], UI_motor_angle_bar[2], 
                  UI_motor_angle_bar[3], UI_motor_angle_bar[4]);
    
    // 发送文字更新
    for (int i = 0; i < 5; i++)
    {
        UICharRefresh(&referee_recv_info->referee_id, UI_motor_angle_value[i]);
    }
}

// 实现缺失的UITask函数
void UITask()
{
    // 首次运行时初始化指针
    // if (referee_recv_info == NULL) {
    //     referee_recv_info = RefereeInit(&huart6); // 假设使用默认串口
    // }

    // 更新交互数据（模拟从系统其他部分获取数据）
    // 这些值应该从实际的机器人系统中获取
    interactive_data.chassis_mode = robotdata->chassis->chassis_ctrl_cmd.chassis_mode;
        
    // === 获取工程机器人数据 ===
    interactive_data.robot_mode = robotdata->robot_mode;  // 机器人模式 (G 键控制)
    interactive_data.grab_control_mode = robotdata->grab->grab_control_mode;  // 机械臂控制模式 (F 键控制)
        
    // 获取夹爪状态 (从自定义控制器)
    if (robotdata->self_control != NULL && robotdata->self_control->unpacked_data.gripper_opened != 0)
    {
        interactive_data.gripper_opened = 1;
    }
    else
    {
        interactive_data.gripper_opened = 0;
    }
        
    // 获取 5 个电机角度 (从自定义控制器)
    for (int i = 0; i < 5; i++)
    {
        if (robotdata->self_control != NULL && 
            robotdata->self_control->unpacked_data.motors[i].is_online)
        {
            interactive_data.motor_angles[i] = robotdata->self_control->unpacked_data.motors[i].angle;
        }
        else
        {
            interactive_data.motor_angles[i] = 0.0f;
        }
    }

    // 检查是否有变化
    UIChangeCheck(&interactive_data);

    // 执行 UI 刷新
    MyUIRefresh(&interactive_data);
}