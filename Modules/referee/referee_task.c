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


// static Graph_Data_t UI_shoot_line[10]; // 射击准线
// static String_Data_t UI_State_sta[6];  // 机器人状态，静态只需画一次
// static String_Data_t UI_State_dyn[6];  // 机器人状态，动态先 add 才能 change
// static uint32_t shoot_line_location[10] = {540, 960, 490, 515, 565};
//
// static Graph_Data_t Line_DecoMid;
// static Graph_Data_t Arc_DecoUp;
// static Graph_Data_t Arc_DecoDown;

// === 工程机器人 UI 变量 ===
static String_Data_t UI_engineer_mode_text[2];   // 机器人模式显示 (G 键控制): 标签 + 值
static String_Data_t UI_grab_control_text[2];    // 机械臂控制模式显示 (F 键控制): 标签 + 值
static String_Data_t UI_gripper_status_text[2];  // 夹爪状态显示：标签 + 值
static String_Data_t UI_chassis_state_text[2];   // 底盘状态显示：标签 + 值
static String_Data_t UI_motor_angle_name[5];     // 5 个控制器电机名称标签
static String_Data_t UI_motor_angle_value[6];    // 5 个控制器电机角度数值 +1 个标题
static String_Data_t UI_arm_angle_name[5];       // 5 个机械臂关节名称标签
static String_Data_t UI_arm_angle_value[6];      // 5 个机械臂关节角度数值 +1 个标题

// === 新增抬升显示 UI 变量 ===
static Graph_Data_t UI_lift_bar_chassis_bg;    // 底盘抬升进度条背景
static Graph_Data_t UI_lift_bar_chassis_fg;    // 底盘抬升进度条前景（动态值）
static Graph_Data_t UI_lift_bar_arm_bg;        // 机械臂抬升进度条背景
static Graph_Data_t UI_lift_bar_arm_fg;        // 机械臂抬升进度条前景（动态值）
static String_Data_t UI_lift_value_chassis[2]; // 底盘抬升数值 (标签 + 值)
static String_Data_t UI_lift_value_arm[2];     // 机械臂抬升数值 (标签 + 值)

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
    float motor_angles[5];           // 5 个控制器的角度
    float arm_angles[5];             // 5 个机械臂关节角度
    
    // === 新增抬升和方向数据 ===
    float lift_ratio;                // 底盘抬升比例 (0.0~1.0)
    float arm_lift;                  // 机械臂抬升高度

    // 上一次的模式，用于 flag 判断
    Chassis_Mode_e chassis_last_mode;
    
    // === 工程机器人上一次状态 ===
    Robot_Mode_e last_robot_mode;           // 上一次机器人模式
    GrabControlMode_e last_grab_control_mode;  // 上一次机械臂控制模式
    uint8_t last_gripper_opened;            // 上一次夹爪状态
    float last_motor_angles[5];             // 上一次控制器电机角度
    float last_arm_angles[5];               // 上一次机械臂关节角度
    
    // === 上一次抬升和方向数据 ===
    float last_lift_ratio;                  // 上一次底盘抬升比例
    float last_arm_lift;                    // 上一次机械臂抬升高度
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
    
    // 机械臂关节角度变化检测 (任意一个关节角度变化超过 1 度)
    for (int i = 0; i < 5; i++)
    {
        if (fabsf(_Interactive_data->arm_angles[i] - _Interactive_data->last_arm_angles[i]) > 1.0f)
        {
            _Interactive_data->Referee_Interactive_Flag.arm_angle_flag = 1;
            for (int j = 0; j < 5; j++)
            {
                _Interactive_data->last_arm_angles[j] = _Interactive_data->arm_angles[j];
            }
            break;
        }
    }

    // 底盘抬升变化检测
    if (fabsf(_Interactive_data->lift_ratio - _Interactive_data->last_lift_ratio) > 0.01f)
    {
        _Interactive_data->Referee_Interactive_Flag.lift_flag = 1;
        _Interactive_data->last_lift_ratio = _Interactive_data->lift_ratio;
    }
    
    // 机械臂抬升变化检测
    if (fabsf(_Interactive_data->arm_lift - _Interactive_data->last_arm_lift) > 1.0f)
    {
        _Interactive_data->Referee_Interactive_Flag.arm_lift_flag = 1;
        _Interactive_data->last_arm_lift = _Interactive_data->arm_lift;
    }
    
    // 车头方向偏差变化检测（已删除：方向区不使用）
}

// UI更新函数
static void MyUIRefresh(Referee_Interactive_info_t *interactive_data)
{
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
                  mode_color = UI_Color_Purplish_red;
                  break;
              case ROBOT_POWER_ON:
                  mode_str = "NORM";
                  mode_color = UI_Color_Green;
                  break;
              case ROBOT_EXCHANGE_MODE:
                  mode_str = "EXCH";
                  mode_color = UI_Color_Cyan;
                  break;
              case ROBOT_CLIMB_MODE:
                  mode_str = "CLMB";
                  mode_color = UI_Color_Yellow;
                  break;
              case ROBOT_EMERGENCY_STOP:
                  mode_str = "ESTOP";
                  mode_color = UI_Color_Purplish_red;
                  break;
              default:
                  mode_str = "UNKN";
                  mode_color = UI_Color_White;
                  break;
          }
          UICharDraw(&UI_engineer_mode_text[1], "rs1", UI_Graph_Change, 7, mode_color, 20, 3, 1200, 230, mode_str);
          UICharRefresh(&referee_recv_info->referee_id, UI_engineer_mode_text[1]);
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
                  ctrl_str = "KEY";
                  ctrl_color = UI_Color_Green;
                  break;
              case GRAB_CONTROL_CUSTOM:
                  ctrl_str = "CUST";
                  ctrl_color = UI_Color_Cyan;
                  break;
              case GRAB_CONTROL_HALF_AUTO:
                  ctrl_str = "HALF";
                  ctrl_color = UI_Color_Yellow;
                  break;
              default:
                  ctrl_str = "UNKN";
                  ctrl_color = UI_Color_White;
                  break;
          }
          UICharDraw(&UI_grab_control_text[1], "ct1", UI_Graph_Change, 7, ctrl_color, 18, 2, 1200, 290, ctrl_str);
          UICharRefresh(&referee_recv_info->referee_id, UI_grab_control_text[1]);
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
              gripper_str = "CLS";
              gripper_color = UI_Color_Pink;
          }
          UICharDraw(&UI_gripper_status_text[1], "gs1", UI_Graph_Change, 7, gripper_color, 18, 2, 1200, 350, gripper_str);
          UICharRefresh(&referee_recv_info->referee_id, UI_gripper_status_text[1]);
          interactive_data->Referee_Interactive_Flag.gripper_flag = 0;
      }
      
      // 4. 底盘状态显示（新增）
      if (interactive_data->Referee_Interactive_Flag.chassis_flag == 1)
      {
          char *chassis_str;
          uint32_t chassis_color;
          switch (interactive_data->chassis_mode)
          {
              case CHASSIS_POWER_OFF:
                  chassis_str = "PWR OFF";
                  chassis_color = UI_Color_Purplish_red;
                  break;
              case CHASSIS_CALIBRATING:
                  chassis_str = "CALIB";
                  chassis_color = UI_Color_Yellow;
                  break;
              case CHASSIS_CLIMB_IDLE:
              case CHASSIS_CLIMB_BOTH_EXTEND:
              case CHASSIS_CLIMB_FRONT_RETRACT:
              case CHASSIS_CLIMB_ALL_RETRACT:
                  chassis_str = "CLIMB";
                  chassis_color = UI_Color_Cyan;
                  break;
              default:
                  chassis_str = "UNKN";
                  chassis_color = UI_Color_White;
                  break;
          }
          UICharDraw(&UI_chassis_state_text[1], "ch1", UI_Graph_Change, 7, chassis_color, 18, 2, 1200, 410, chassis_str);
          UICharRefresh(&referee_recv_info->referee_id, UI_chassis_state_text[1]);
          interactive_data->Referee_Interactive_Flag.chassis_flag = 0;
      }

      // 4. 5 个电机角度显示（仅文字）- 竖向排列
      if (interactive_data->Referee_Interactive_Flag.motor_angle_flag == 1)
      {
      for (int i = 0; i < 5; i++)
        {
            // 绘制角度数值
   char angle_buf[10];
   char graph_name[4];
     snprintf(graph_name, sizeof(graph_name), "cv%d", i);  // 生成唯一图形名：cv0~cv4 (controller value)
            snprintf(angle_buf, sizeof(angle_buf), "%.1f", interactive_data->motor_angles[i]);
            UICharDraw(&UI_motor_angle_value[i], graph_name, UI_Graph_Change, 7, UI_Color_Green, 16, 2,
                    1200 + 80, 390 + i * 35, angle_buf);  // X: 1200+80, Y: 390+i*35（与初始化一致）
        }
             
       // 发送文字更新（角度值）
       for (int i = 0; i < 5; i++)
        {
           UICharRefresh(&referee_recv_info->referee_id, UI_motor_angle_value[i]);
        }
              
  interactive_data->Referee_Interactive_Flag.motor_angle_flag = 0;
      }
      
      // 5. 5 个机械臂关节角度显示（带箭头格式）- 竖向排列
      if (interactive_data->Referee_Interactive_Flag.arm_angle_flag == 1)
      {
      for (int i = 0; i < 5; i++)
        {
            // 绘制角度数值
   char angle_buf[10];
   char graph_name[4];
     snprintf(graph_name, sizeof(graph_name), "av%d", i);  // 生成唯一图形名：av0~av4 (arm value)
            snprintf(angle_buf, sizeof(angle_buf), "%.1f", interactive_data->arm_angles[i]);
            UICharDraw(&UI_arm_angle_value[i], graph_name, UI_Graph_Change, 7, UI_Color_Cyan, 16, 2,
                    1200 + 160, 390 + i * 35, angle_buf);  // X: 1200+160, Y: 390+i*35（与初始化一致）
        }
             
       // 发送文字更新（角度值）
       for (int i = 0; i < 5; i++)
        {
           UICharRefresh(&referee_recv_info->referee_id, UI_arm_angle_value[i]);
        }
              
  interactive_data->Referee_Interactive_Flag.arm_angle_flag = 0;
      }
      
      // === 6. 底盘抬升显示（进度条 + 文字） ===
      if (interactive_data->Referee_Interactive_Flag.lift_flag == 1)
      {
          // 计算进度条高度（总高度 100px，底部 y=600，顶部 y=500）
          float lift_percent = interactive_data->lift_ratio * 100.0f;
          int bar_height = (int)(lift_percent);
          if (bar_height < 0) bar_height = 0;
          if (bar_height > 100) bar_height = 100;
          
          // 绘制底盘抬升进度条前景（竖直矩形填充）
          UIRectangleDraw(&UI_lift_bar_chassis_fg, "lbf", UI_Graph_Change, 7, UI_Color_Cyan,
                         8, 20, 600 - bar_height, 35, 600);  // x1=20, y1=600-bar_height, x2=35, y2=600（与背景框一致）
          
          // 发送前景图形更新
          UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_lift_bar_chassis_fg);
          
          // 绘制底盘抬升数值文字
          char lift_buf[10];
          snprintf(lift_buf, sizeof(lift_buf), "CHS %.0f%%", lift_percent);
          UICharDraw(&UI_lift_value_chassis[1], "lc1", UI_Graph_Change, 7, UI_Color_Cyan, 14, 2,
                    40, 580, lift_buf);  // 在进度条右侧显示
          UICharRefresh(&referee_recv_info->referee_id, UI_lift_value_chassis[1]);
          
          interactive_data->Referee_Interactive_Flag.lift_flag = 0;
      }
      
      // === 7. 机械臂抬升显示（进度条 + 文字） ===
      if (interactive_data->Referee_Interactive_Flag.arm_lift_flag == 1)
      {
          // 使用标准归一化公式：(当前值 - 最小值) / (最大值 - 最小值)
          // 结果与 lift_ratio 保持一致，为 0~1 的比例值
          float arm_range = robotdata->grab->arm->arm_lift_max - robotdata->grab->arm->arm_lift_min;
          float arm_ratio = 0.0f;  // 0~1 的比例值
          
          if (arm_range > 0.0f)  // 防止除零
          {
              arm_ratio = (interactive_data->arm_lift - robotdata->grab->arm->arm_lift_min) / arm_range;
          }
          
          // 限制比例范围 0~1
          if (arm_ratio < 0.0f) arm_ratio = 0.0f;
          if (arm_ratio > 1.0f) arm_ratio = 1.0f;
          
          // 转换为百分比用于显示和绘制
          int bar_height = (int)(arm_ratio * 100.0f);
          
          // 绘制机械臂抬升进度条前景（竖直矩形填充）
          UIRectangleDraw(&UI_lift_bar_arm_fg, "laf", UI_Graph_Change, 7, UI_Color_Yellow,
                         8, 20, 720 - bar_height, 35, 720);  // x1=20, y1=720-bar_height, x2=35, y2=720（与背景框一致）
          
          // 发送前景图形更新
          UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_lift_bar_arm_fg);
          
          // 绘制机械臂抬升数值文字
          char arm_buf[10];
          snprintf(arm_buf, sizeof(arm_buf), "ARM %.0f%%", arm_ratio * 100.0f);
          UICharDraw(&UI_lift_value_arm[1], "ac1", UI_Graph_Change, 7, UI_Color_Yellow, 14, 2,
                    40, 620, arm_buf);  // 在进度条右侧显示（与 ARM 标签同一行）
          UICharRefresh(&referee_recv_info->referee_id, UI_lift_value_arm[1]);
          
          interactive_data->Referee_Interactive_Flag.arm_lift_flag = 0;
      }
}

// UIPitchGaugeInit 函数已删除，因为 UI_pitch_ticks 和 UI_pitch_labels 未定义
// void UIPitchGaugeInit(uint32_t center_x,uint32_t center_y,uint32_t radius) {...}

void MyUIInit()
{
  robotdata=RobotGet();
  referee_recv_info = GetRefereeInfo();  // 从裁判系统模块获取数据
     // if (!referee_recv_info->init_flag)
     //     vTaskDelete(NULL); // 如果没有初始化裁判系统则直接删除ui任务
    while (referee_recv_info->GameRobotState.robot_id == 0)
        osDelay(100); // 若还未收到裁判系统数据,等待一段时间后再检查
    DeterminRobotID();                                            // 确定ui要发送到的目标客户端
    UIDelete(&referee_recv_info->referee_id, UI_Data_Del_ALL, 0); // 清空UI

    // === 工程机器人 UI 初始化 ===
    
    // 1. 机器人模式显示 (G 键控制) - 静态标签和动态值
    UICharDraw(&UI_engineer_mode_text[0], "rs0", UI_Graph_ADD, 7, UI_Color_White, 16, 2, 1200, 200, "RBT:");
    UICharRefresh(&referee_recv_info->referee_id, UI_engineer_mode_text[0]);
    // 动态值初始化为 POWER OFF
    UICharDraw(&UI_engineer_mode_text[1], "rs1", UI_Graph_ADD, 7, UI_Color_Purplish_red, 20, 3, 1200, 230, "PWR OFF");
    UICharRefresh(&referee_recv_info->referee_id, UI_engineer_mode_text[1]);
    
    // 2. 机械臂控制模式显示 (F 键控制) - 静态标签和动态值
    UICharDraw(&UI_grab_control_text[0], "ct0", UI_Graph_ADD, 7, UI_Color_White, 16, 2, 1200, 260, "CTL:");
    UICharRefresh(&referee_recv_info->referee_id, UI_grab_control_text[0]);
    // 动态值初始化为 KEYBOARD
    UICharDraw(&UI_grab_control_text[1], "ct1", UI_Graph_ADD, 7, UI_Color_Green, 18, 2, 1200, 290, "KEY");
    UICharRefresh(&referee_recv_info->referee_id, UI_grab_control_text[1]);
    
    // 3. 夹爪状态显示 - 静态标签和动态值
    UICharDraw(&UI_gripper_status_text[0], "gs0", UI_Graph_ADD, 7, UI_Color_White, 16, 2, 1200, 320, "GRP:");
    UICharRefresh(&referee_recv_info->referee_id, UI_gripper_status_text[0]);
    // 动态值初始化为 CLOSED
    UICharDraw(&UI_gripper_status_text[1], "gs1", UI_Graph_ADD, 7, UI_Color_Pink, 18, 2, 1200, 350, "CLS");
    UICharRefresh(&referee_recv_info->referee_id, UI_gripper_status_text[1]);
    
    // 4. 底盘状态显示 - 静态标签和动态值
    UICharDraw(&UI_chassis_state_text[0], "ch0", UI_Graph_ADD, 7, UI_Color_White, 16, 2, 1200, 380, "CHS:");
    UICharRefresh(&referee_recv_info->referee_id, UI_chassis_state_text[0]);
    // 动态值初始化为 PowerOff
    UICharDraw(&UI_chassis_state_text[1], "ch1", UI_Graph_ADD, 7, UI_Color_Yellow, 18, 2, 1200, 410, "PWR OFF");
    UICharRefresh(&referee_recv_info->referee_id, UI_chassis_state_text[1]);
    
    
    // === 初始化右侧角度区（竖向 5 行排列） ===
   const char* motor_names[] = {"BAS", "ERL", "EPT", "WPT", "WRL"};
   for (int i = 0; i < 5; i++)
   {
       // 绘制左侧控制器角度标签
    char ctrl_name_graph[4];
     snprintf(ctrl_name_graph, sizeof(ctrl_name_graph), "cn%d", i);  // controller name
       UICharDraw(&UI_motor_angle_name[i], ctrl_name_graph, UI_Graph_ADD, 7, UI_Color_Yellow, 14, 2, 
                1200, 390 + i * 35, motor_names[i]);  // X: 1200固定，Y: 390起每行+35px
       
       // 初始化控制器角度数值为 0.0
    char ctrl_value_graph[4];
     snprintf(ctrl_value_graph, sizeof(ctrl_value_graph), "cv%d", i);  // controller value
       UICharDraw(&UI_motor_angle_value[i], ctrl_value_graph, UI_Graph_ADD, 7, UI_Color_Green, 16, 2,
                1200 + 80, 390 + i * 35, "0.0");  // X: 1200+80(标签右侧), Y: 与标签对齐
   }
   
   // 发送文字更新（控制器名称）
   for (int i = 0; i < 5; i++)
   {
       UICharRefresh(&referee_recv_info->referee_id, UI_motor_angle_name[i]);
   }
   
   // 发送文字更新（控制器角度初始值）
   for (int i = 0; i < 5; i++)
   {
       UICharRefresh(&referee_recv_info->referee_id, UI_motor_angle_value[i]);
   }
   
   // === 初始化机械臂关节角度（带箭头格式）- 竖向排列 ===
   for (int i = 0; i < 5; i++)
   {
       // 绘制中间箭头
    char arrow_graph[4];
     snprintf(arrow_graph, sizeof(arrow_graph), "ar%d", i);  // arrow
       UICharDraw(&UI_arm_angle_name[i], arrow_graph, UI_Graph_ADD, 7, UI_Color_White, 14, 2,
                 1200 + 120, 390 + i * 35, "->");  // Y: 与左侧对齐
       
       // 初始化机械臂角度数值为 0.0
    char arm_value_graph[4];
     snprintf(arm_value_graph, sizeof(arm_value_graph), "av%d", i);  // arm value
       UICharDraw(&UI_arm_angle_value[i], arm_value_graph, UI_Graph_ADD, 7, UI_Color_Cyan, 16, 2,
                1200 + 160, 390 + i * 35, "0.0");  // X: 箭头右侧，Y: 与左侧对齐
   }
   
   // 发送文字更新（箭头）
   for (int i = 0; i < 5; i++)
   {
       UICharRefresh(&referee_recv_info->referee_id, UI_arm_angle_name[i]);
   }
   
   // 发送文字更新（机械臂角度初始值）
   for (int i = 0; i < 5; i++)
   {
       UICharRefresh(&referee_recv_info->referee_id, UI_arm_angle_value[i]);
   }
   
   // === 初始化抬升显示 UI ===
   
   // 1. 底盘抬升标签
   UICharDraw(&UI_lift_value_chassis[0], "lc0", UI_Graph_ADD, 7, UI_Color_White, 14, 2,
             8, 580, "CHS");  // 底盘抬升标签
   UICharRefresh(&referee_recv_info->referee_id, UI_lift_value_chassis[0]);
   
   // 2. 底盘抬升进度条背景（细长的竖直矩形边框）
   UIRectangleDraw(&UI_lift_bar_chassis_bg, "lbb", UI_Graph_ADD, 7, UI_Color_Cyan,
                  3, 20, 500, 35, 600);  // x1=20, y1=500, x2=35, y2=600
   
   // 3. 机械臂抬升标签
   UICharDraw(&UI_lift_value_arm[0], "ac0", UI_Graph_ADD, 7, UI_Color_White, 14, 2,
             8, 620, "ARM");  // 机械臂抬升标签 (下移到 620，避免与 CHS 挤在一起)
   UICharRefresh(&referee_recv_info->referee_id, UI_lift_value_arm[0]);
   
   // 4. 机械臂抬升进度条背景（细长的竖直矩形边框）
   UIRectangleDraw(&UI_lift_bar_arm_bg, "lab", UI_Graph_ADD, 7, UI_Color_Yellow,
                  3, 20, 620, 35, 720);  // x1=20, y1=620, x2=35, y2=720
   
   // === 发送抬升条背景图形（必须显式刷新才能显示） ===
   UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_lift_bar_chassis_bg, UI_lift_bar_arm_bg);
}

void UITask()
{
    // 首次运行时初始化指针
    // if (referee_recv_info == NULL) {
    //     referee_recv_info = RefereeInit(&huart6); // 假设使用默认串口
    // }

    // 更新交互数据（模拟从系统其他部分获取数据）
    interactive_data.chassis_mode = robotdata->chassis->chassis_ctrl_cmd.chassis_mode;
    interactive_data.robot_mode = robotdata->robot_mode;  // 机器人模式 (G 键控制)
    interactive_data.grab_control_mode = GetGrabControlMode();  // 机械臂控制模式 (F 键控制)
        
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
    if (robotdata->self_control != NULL)
    {
  interactive_data.motor_angles[0] = robotdata->self_control->unpacked_data.motors[3].angle; // Base
  interactive_data.motor_angles[1] = robotdata->self_control->unpacked_data.motors[0].angle; // Elbow Roll
  interactive_data.motor_angles[2] = robotdata->self_control->unpacked_data.motors[1].angle; // Elbow Pitch
  interactive_data.motor_angles[3] = robotdata->self_control->unpacked_data.motors[2].angle; // Wrist Pitch
  interactive_data.motor_angles[4] = robotdata->self_control->unpacked_data.motors[4].angle; // Wrist Roll
    }
    else
    {
       for (int i = 0; i < 5; i++)
        {
     interactive_data.motor_angles[i] = 0.0f;
        }
    }
    
    // 获取 5 个机械臂关节角度 (从机械臂模块)
    if (robotdata->grab != NULL && robotdata->grab->arm != NULL)
    {
     interactive_data.arm_angles[0] = robotdata->grab->arm->base_joint;     // 基座旋转
     interactive_data.arm_angles[1] = robotdata->grab->arm->elbow_roll;     // 肘部旋转
     interactive_data.arm_angles[2] = robotdata->grab->arm->elbow_pitch;    // 肘部俯仰
     interactive_data.arm_angles[3] = robotdata->grab->actuator->wrist_pitch;  // 腕部俯仰 (需要根据实际硬件调整)
     interactive_data.arm_angles[4] = robotdata->grab->actuator->wrist_roll;  // 腕部旋转 (需要根据实际硬件调整)
    }
    else
    {
       for (int i = 0; i < 5; i++)
       {
        interactive_data.arm_angles[i] = 0.0f;
       }
    }
    
    // === 获取抬升数据 ===
    
    // 获取底盘抬升比例 (从底盘控制命令)
    if (robotdata->chassis != NULL){
        interactive_data.lift_ratio = robotdata->chassis->chassis_ctrl_cmd.lift_ratio;
    }
    else{
        interactive_data.lift_ratio = 0.0f;
    }
    
    // 获取机械臂抬升高度 (从 grab 模块的实际反馈数据)
    if (robotdata->grab != NULL){
        // 使用 grab_measure 中的 arm_lift 作为实际抬升高度
        interactive_data.arm_lift = robotdata->grab->grab_measure.arm_lift;
    }
    else{
        interactive_data.arm_lift = 0.0f;
    }

    // 检查是否有变化
    UIChangeCheck(&interactive_data);

    // 执行 UI 刷新
    MyUIRefresh(&interactive_data);
}
