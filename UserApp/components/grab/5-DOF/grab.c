//
// Created by ROG on 2025/11/17.
//
/* Private includes ----------------------------------------------------------*/
#include "grab.h"
#include "daemon.h"
#include "user_lib.h"

/* Private macro -------------------------------------------------------------*/
#define PULLEY_GEAR_RATIO 2.0f          // 带轮传动比
#define BEVEL_GEAR_RATIO 1.6667f        // 锥齿轮传动比 5:3
#define MOTOR2006_REDUCTION_RATIO 36.0f // 2006 ecd减速比36

// ==================== 【腕部差动标定参数】 ====================
#define WRIST_CALI_SPEED 0.15f           // 标定抬升速度：每次循环增加度数 (500Hz下约75度/秒，非常平滑)
#define WRIST_CALI_STALL_CURRENT 2000.0f // 2006电机堵转阈值 (满载10000，6000能干脆撞墙且不伤结构)
#define WRIST_CALI_CHECK_TICKS 250       // 0.5秒结算一次堵转 (500Hz * 0.5s)
#define WRIST_CALI_TOLERANCE 1500.0f     // 0.5秒内允许的抖动容差度数(电机输出轴角度累积)
#define DM_HOMING_TOLERANCE 2.0f         // 允许的物理到位误差(度)
// 在文件开头或头文件中定义超时阈值 (假设该Task调用频率为 1ms，即 1000 = 1秒)
#define DM_CALI_MAX_TICKS 5000    // 阶段一：大臂归零最大允许时间 5 秒
#define WRIST_CALI_MAX_TICKS 6000 // 阶段二：腕部抬头堵转最大允许时间 6 秒
/* Private variables ---------------------------------------------------------*/
static GrabInstance *grab;
static Grab_Ctrl_Cmd_s *grab_ctrl_cmd;
static float total_angle_init_L = 0;
static float total_angle_init_R = 0;
static float total_angle_init_Video_forward = 0;
static float total_angle_init_Video_pitch = 0;
// 全局变量，用于在 Ozone 的 Live Watch 中观察和控制
float current_target_pose[6] = {0};
float recorded_waypoints[20][6] = {0};
uint8_t point_index = 0;
uint8_t record_trigger = 0;

/* Private function prototypes -----------------------------------------------*/
GrabInstance *GrabInit(Grab_Init_Config_s *Grab_init_config);
void GrabTask();
static void GrabCmdTask();
static void MotorTask();
static void Grab_Position_Calculate(GrabInstance *grab);
static void Grab_Record_Task(void);
static void GrabCalibrationTask(void); // 腕部标定专属任务

/* Private user code ---------------------------------------------------------*/

/**
 * @brief 初始化机械臂
 */
GrabInstance *GrabInit(Grab_Init_Config_s *Grab_init_config)
{
    GrabInstance *grab_instance = (GrabInstance *)zmalloc(sizeof(GrabInstance));
    grab_instance->actuator = (ActuatorInstance *)zmalloc(sizeof(ActuatorInstance));
    grab_instance->arm = (ArmInstance *)zmalloc(sizeof(ArmInstance));
    grab_instance->video = (VideoInstance *)zmalloc(sizeof(VideoInstance));

    grab_instance->actuator->grab_djimotor[0] = DJIMotorInit(&Grab_init_config->Grab_motor_config[3]);
    grab_instance->actuator->grab_djimotor[1] = DJIMotorInit(&Grab_init_config->Grab_motor_config[4]);

    while (grab_instance->actuator->grab_djimotor[1]->measure.real_current == 0)
    {
        osDelay(10);
    }

    // 在没有上电的情况下先不发使能帧给dm电机，即不初始化
    grab_instance->actuator->grab_dmmotor[0] = DMMotorInit(&Grab_init_config->Grab_motor_config[5]); // v2
    grab_instance->arm->grab_dmmotor[0] = DMMotorInit(&Grab_init_config->Grab_motor_config[0]);      // v3
    grab_instance->arm->grab_dmmotor[1] = DMMotorInit(&Grab_init_config->Grab_motor_config[1]);      // v4
    grab_instance->arm->grab_dmmotor[2] = DMMotorInit(&Grab_init_config->Grab_motor_config[2]);      // v4

    // grab_instance->video->grab_djimotor[0] = DJIMotorInit(&Grab_init_config->Grab_motor_config[6]);
    // grab_instance->video->grab_djimotor[1] = DJIMotorInit(&Grab_init_config->Grab_motor_config[7]);

    // 先赋值grab指针，再访问grab_instance中的成员
    grab = grab_instance;
    grab_ctrl_cmd = &grab->grab_ctrl_cmd;

    // 初始化电机初始角度，必须要发生在grab的赋值之后
    osDelay(10);
    total_angle_init_L = grab->actuator->grab_djimotor[1]->measure.total_angle;
    total_angle_init_R = grab->actuator->grab_djimotor[0]->measure.total_angle;

    // total_angle_init_Video_forward = grab->video->grab_djimotor[0]->measure.total_angle;
    // total_angle_init_Video_pitch = grab->video->grab_djimotor[1]->measure.total_angle;

    if (Grab_init_config->Grab_cali_mode == GRAB_CALI_MODE)
    {
        DMMotorCaliEncoder(grab->arm->grab_dmmotor[0]);
        DMMotorCaliEncoder(grab->arm->grab_dmmotor[1]);
        DMMotorCaliEncoder(grab->arm->grab_dmmotor[2]);
        DMMotorCaliEncoder(grab->actuator->grab_dmmotor[0]);
    }
    return grab_instance;
}

/**
 * @brief 机械臂任务函数
 */
void GrabTask()
{
    grab_ctrl_cmd = &grab->grab_ctrl_cmd;

    if (grab->actuator->wrist_cali.state != CALI_SUCCESS)
    {
        GrabCalibrationTask();

        // 标定期间，依然允许 DM 电机（大臂）接收指令保持当前姿态，避免大臂软掉
        grab->arm->base_joint = grab_ctrl_cmd->base_joint;
        grab->arm->elbow_roll = grab_ctrl_cmd->elbow_roll;
        grab->arm->elbow_pitch = grab_ctrl_cmd->elbow_pitch;
        grab->actuator->torque = grab_ctrl_cmd->torque;

        // grab->video->video_forward = grab_ctrl_cmd->video_forward;
        // grab->video->video_pitch = grab_ctrl_cmd->video_pitch;
    }
    else
    {
        // 标定成功后，进入正常的常规全接管控制
        GrabCmdTask();
        Grab_Position_Calculate(grab);
    }

    MotorTask();
    Grab_Record_Task();
}

static void GrabCmdTask()
{
    grab->arm->base_joint = grab_ctrl_cmd->base_joint;
    grab->arm->elbow_roll = grab_ctrl_cmd->elbow_roll;
    grab->arm->elbow_pitch = grab_ctrl_cmd->elbow_pitch;
    grab->actuator->wrist_pitch = grab_ctrl_cmd->wrist_pitch;
    grab->actuator->wrist_roll = grab_ctrl_cmd->wrist_roll;
    grab->actuator->torque = grab_ctrl_cmd->torque;

    // 👇 Video 正常遥控下发（保留原注释状态）
    // grab->video->video_forward = grab_ctrl_cmd->video_forward;
    // grab->video->video_pitch = grab_ctrl_cmd->video_pitch;
}

static void MotorTask()
{
    if (grab_ctrl_cmd->grab_mode == GRAB_POWER_OFF)
    {
        DMMotorStop(grab->arm->grab_dmmotor[0]);
        DMMotorStop(grab->arm->grab_dmmotor[1]);
        DMMotorStop(grab->arm->grab_dmmotor[2]);

        DJIMotorStop(grab->actuator->grab_djimotor[0]);
        DJIMotorStop(grab->actuator->grab_djimotor[1]);
        DMMotorStop(grab->actuator->grab_dmmotor[0]);

        // 👇 Video 的安全断电（保留原注释状态）
        // DJIMotorStop(grab->video->grab_djimotor[0]);
        // DJIMotorStop(grab->video->grab_djimotor[1]);
    }
    else
    {
        // 循环处理所有DMMotor
        for (int i = 0; i < 3; i++)
        {
            if (DaemonIsOnline(grab->arm->grab_dmmotor[i]->daemon))
            {
                DMMotorEnable(grab->arm->grab_dmmotor[i]);
                switch (i)
                {
                case 0:
                    DMMotorSetPIDRef(grab->arm->grab_dmmotor[i], grab->arm->base_joint * DEGREE_2_RAD);
                    break;
                case 1:
                    DMMotorSetPIDRef(grab->arm->grab_dmmotor[i], grab->arm->elbow_roll * DEGREE_2_RAD);
                    break;
                case 2:
                    DMMotorSetPIDRef(grab->arm->grab_dmmotor[i], grab->arm->elbow_pitch * DEGREE_2_RAD);
                    break;
                }
            }
        }

        // 循环处理所有DJIMotor（actuator部分，0是右，1是左）
        for (int i = 0; i < 2; i++)
        {
            if (DaemonIsOnline(grab->actuator->grab_djimotor[i]->daemon))
            {
                DJIMotorEnable(grab->actuator->grab_djimotor[i]);
                switch (i)
                {
                case 0: // R
                    DJIMotorSetPIDRef(grab->actuator->grab_djimotor[i], grab->actuator->R_target);
                    break;
                case 1: // L
                    DJIMotorSetPIDRef(grab->actuator->grab_djimotor[i], grab->actuator->L_target);
                    break;
                }
            }
        }

        // 处理actuator夹爪的DMMotor
        if (DaemonIsOnline(grab->actuator->grab_dmmotor[0]->daemon))
        {
            DMMotorEnable(grab->actuator->grab_dmmotor[0]);
            DMMotorSetRef(grab->actuator->grab_dmmotor[0], grab->actuator->T_target);
        }

        //  循环处理所有DJIMotor（Video部分，保留原注释状态）
        // for (int i = 0; i < 2; i++) {
        //     if (DaemonIsOnline(grab->video->grab_djimotor[i]->daemon)) {
        //         DJIMotorEnable(grab->video->grab_djimotor[i]);
        //         switch (i) {
        //             case 0:
        //                 DJIMotorSetPIDRef(grab->video->grab_djimotor[i], grab->video->F_target);
        //                 break;
        //             case 1:
        //                 DJIMotorSetPIDRef(grab->video->grab_djimotor[i], grab->video->P_target);
        //                 break;
        //         }
        //     }
        // }
    }
}

/**
 * @brief 根据pitch和roll角度解算出电机的转动角度
 */
static void Grab_Position_Calculate(GrabInstance *grab)
{
    /**
     * L = -pitch + roll
     * R = +pitch + roll
     */
    grab->actuator->R_target =
        total_angle_init_R + (grab->actuator->wrist_pitch + grab->actuator->wrist_roll * BEVEL_GEAR_RATIO) *
                                 MOTOR2006_REDUCTION_RATIO * PULLEY_GEAR_RATIO;
    grab->actuator->L_target =
        total_angle_init_L + (-grab->actuator->wrist_pitch + grab->actuator->wrist_roll * BEVEL_GEAR_RATIO) *
                                 MOTOR2006_REDUCTION_RATIO * PULLEY_GEAR_RATIO;


    // grab->video->F_target = total_angle_init_Video_forward + grab->video->video_forward * MOTOR2006_REDUCTION_RATIO;
    // grab->video->P_target = total_angle_init_Video_pitch + grab->video->video_pitch;

    grab->actuator->T_target = grab->actuator->torque;
}

/**
 * @brief 两段式安全标定任务 (底层限速物理归零 -> 腕部差动抬头)
 */
static void GrabCalibrationTask(void)
{
    static float cali_pitch = 0.0f;
    static float last_r_angle = 0, last_l_angle = 0;
    static uint16_t block_cnt = 0;
    static uint32_t timeout_cnt = 0; // 新增：全局超时计数器
    static uint8_t first_run = 1;

    // 🚨 两段式标定状态机
    static GrabCaliStage_e cali_stage = CALI_STAGE_DM_WAIT_ZERO;

    // 1. 急停/未使能感知与记忆擦除
    if (grab_ctrl_cmd->grab_mode == GRAB_POWER_OFF)
    {
        first_run = 1;
        block_cnt = 0;
        timeout_cnt = 0; // 重置超时
        cali_stage = CALI_STAGE_DM_WAIT_ZERO;
        return;
    }

    // 2. 首次运行初始化
    if (first_run)
    {
        // 记录手腕 2006 的下垂坐标作为临时起跑线
        total_angle_init_R = grab->actuator->grab_djimotor[0]->measure.total_angle;
        total_angle_init_L = grab->actuator->grab_djimotor[1]->measure.total_angle;
        last_r_angle = total_angle_init_R;
        last_l_angle = total_angle_init_L;
        cali_pitch = 0.0f;

        timeout_cnt = 0;
        cali_stage = CALI_STAGE_DM_WAIT_ZERO; // 从第一阶段开始
        first_run = 0;
    }

    // 3. 核心状态机 (使用 Switch 结构更清晰)
    switch (cali_stage)
    {
    // ==============================================================
    // 阶段一：大臂归零 (依赖底层速度环平滑，读取真实物理角度判断到位)
    // ==============================================================
    case CALI_STAGE_DM_WAIT_ZERO: {
        timeout_cnt++; // 累加超时计时

        // 1. 直接下发绝对 0 度目标，依靠底层速度环截幅平滑
        grab_ctrl_cmd->base_joint = 0.0f;
        grab_ctrl_cmd->elbow_pitch = 0.0f;
        grab_ctrl_cmd->elbow_roll = 0.0f;

        // 🚨 2. 大臂展开期间，强行锁死手腕 2006 在原角度防干涉！
        grab->actuator->R_target = total_angle_init_R;
        grab->actuator->L_target = total_angle_init_L;

        // 3. 读取真实的物理姿态
        float curr_base = grab->arm->grab_dmmotor[0]->measure.total_angle * RAD_2_DEGREE;
        float curr_elbow_r = grab->arm->grab_dmmotor[1]->measure.total_angle * RAD_2_DEGREE;
        float curr_elbow_p = grab->arm->grab_dmmotor[2]->measure.total_angle * RAD_2_DEGREE;

        // 4. 到位检测
        if (fabsf(curr_base) < DM_HOMING_TOLERANCE && fabsf(curr_elbow_r) < DM_HOMING_TOLERANCE &&
            fabsf(curr_elbow_p) < DM_HOMING_TOLERANCE)
        {
            LOGINFO("[GRAB] DM Motors reached 0. Starting DJI Wrist Cali.");
            timeout_cnt = 0; // 成功进入下一阶段，清空超时计数
            cali_stage = CALI_STAGE_WRIST_STALL;
        }
        // 5. 超时判定！如果底盘或机构卡住，防止无限硬怼
        else if (timeout_cnt > DM_CALI_MAX_TICKS)
        {
            LOGERROR("[GRAB_CALI] TIMEOUT! DM Arm failed to reach 0.");
            cali_stage = CALI_STAGE_ERROR;
        }
        break;
    }

    // ==============================================================
    // 阶段二：腕部差动抬头撞墙标定 (DJI Calibration)
    // ==============================================================
    case CALI_STAGE_WRIST_STALL: {
        timeout_cnt++; // 累加超时计时

        // 确保 DM 电机死死定在 0 度安全姿态
        grab_ctrl_cmd->base_joint = 0.0f;
        grab_ctrl_cmd->elbow_pitch = 0.0f;
        grab_ctrl_cmd->elbow_roll = 0.0f;

        // 腕部虚拟 Pitch 角度不断增加
        cali_pitch += WRIST_CALI_SPEED;

        // 强行覆写 2006 目标位置
        grab->actuator->R_target = total_angle_init_R + (cali_pitch)*MOTOR2006_REDUCTION_RATIO * PULLEY_GEAR_RATIO;
        grab->actuator->L_target = total_angle_init_L + (-cali_pitch) * MOTOR2006_REDUCTION_RATIO * PULLEY_GEAR_RATIO;

        // 堵转特征累积检测逻辑
        block_cnt++;
        if (block_cnt >= WRIST_CALI_CHECK_TICKS)
        {
            float curr_r = grab->actuator->grab_djimotor[0]->measure.total_angle;
            float curr_l = grab->actuator->grab_djimotor[1]->measure.total_angle;

            float diff_r = fabsf(curr_r - last_r_angle);
            float diff_l = fabsf(curr_l - last_l_angle);

            float curr_amp_r = fabsf((float)grab->actuator->grab_djimotor[0]->measure.real_current);
            float curr_amp_l = fabsf((float)grab->actuator->grab_djimotor[1]->measure.real_current);

            // 检测到双边电机微小位移 + 大电流
            if (diff_r < WRIST_CALI_TOLERANCE && diff_l < WRIST_CALI_TOLERANCE &&
                curr_amp_r > WRIST_CALI_STALL_CURRENT && curr_amp_l > WRIST_CALI_STALL_CURRENT)
            {
                // 💥 撞死限位！逆向解算真实的初始零点
                float ratio_multiplier = MOTOR2006_REDUCTION_RATIO * PULLEY_GEAR_RATIO;

                total_angle_init_R = curr_r - (90.0f * ratio_multiplier);
                total_angle_init_L = curr_l - (-90.0f * ratio_multiplier);

                // 更新标定系统状态
                grab->actuator->wrist_cali.state = CALI_SUCCESS;

                // 强制对齐防抽搐
                grab_ctrl_cmd->base_joint = 0.0f;
                grab_ctrl_cmd->elbow_pitch = 0.0f;
                grab_ctrl_cmd->elbow_roll = 0.0f;
                grab_ctrl_cmd->wrist_pitch = 90.0f;
                grab_ctrl_cmd->wrist_roll = 0.0f;

                LOGINFO("[GRAB] Wrist Cali SUCCESS! Limit is 90 deg.");
                cali_stage = CALI_STAGE_DONE; // 切换到完成态
            }

            last_r_angle = curr_r;
            last_l_angle = curr_l;
            block_cnt = 0;
        }

        // 超时判定！防止 2006 齿轮滑丝或编码器异常导致一直推
        if (timeout_cnt > WRIST_CALI_MAX_TICKS && cali_stage != CALI_STAGE_DONE)
        {
            LOGERROR("[GRAB_CALI] TIMEOUT! Wrist stall not detected.");
            cali_stage = CALI_STAGE_ERROR;
        }
        break;
    }

    // ==============================================================
    // 阶段三：标定完成正常工作态
    // ==============================================================
    case CALI_STAGE_DONE: {
        // 标定完成了，可以直接 return 或者执行一些结束后的保持逻辑
        // 比如什么都不做，将控制权彻底交给主控 Task
        return;
    }

    // ==============================================================
    // 阶段四：异常超时保护态 (类似底盘脱困/断电)
    // ==============================================================
    case CALI_STAGE_ERROR: {
        // 发生异常了，切断动力或者让目标值归位，防止乱转烧毁电机
        grab_ctrl_cmd->base_joint = 0.0f;
        grab_ctrl_cmd->elbow_pitch = 0.0f;
        grab_ctrl_cmd->elbow_roll = 0.0f;

        // 手腕退回初始下垂点，或者直接给 0 电流卸力
        grab->actuator->R_target = total_angle_init_R;
        grab->actuator->L_target = total_angle_init_L;

        // 可以给外层状态机发一个异常信号，例如要求重新按一下遥控器复位
        // grab->actuator->wrist_cali.state = CALI_ERROR;

        return; // 停在报错状态，等待重新拨杆上电（触发 GRAB_POWER_OFF 重置）
    }

    default:
        cali_stage = CALI_STAGE_ERROR;
        break;
    }
}

/*
 * @brief 机械臂目标姿态记录任务 (Ozone 专用版)
 */
static void Grab_Record_Task(void)
{
    if (grab == NULL || grab->arm == NULL || grab->actuator == NULL)
        return;

    current_target_pose[0] = grab->arm->base_joint;
    current_target_pose[1] = grab->arm->elbow_roll;
    current_target_pose[2] = grab->arm->elbow_pitch;
    current_target_pose[3] = grab->actuator->wrist_roll;
    current_target_pose[4] = grab->actuator->wrist_pitch;
    current_target_pose[5] = grab->actuator->torque;

    if (record_trigger == 1)
    {
        if (point_index < 20)
        {
            for (int i = 0; i < 6; i++)
            {
                recorded_waypoints[point_index][i] = current_target_pose[i];
            }
            point_index++;
        }
        record_trigger = 0;
    }
}