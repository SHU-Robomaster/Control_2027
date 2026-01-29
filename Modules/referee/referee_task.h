#ifndef REFEREE_H
#define REFEREE_H

#include "rm_referee.h"

/**
 * @brief 初始化裁判系统交互任务(UI和多机通信)
 *
 */

/**
 * @brief 在referee task之前调用,添加在freertos.c中
 * 
 */
void MyUIInit();

/**
 * @brief 刷新动态UI
 */
void MyUIRefresh(Referee_Interactive_info_t *_Interactive_data);

void UpdateUIData(Chassis_Mode_e chassis_mode, Gimbal_Mode_e gimbal_mode,
                  Shoot_Mode_e shoot_mode, Friction_Mode_e friction_mode,float pitch_angle);

/**
 * @brief 裁判系统交互任务(UI和多机通信)
 *
 */
void UITask();

#endif // REFEREE_H
