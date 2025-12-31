#ifndef IMU_TASK_H
#define IMU_TASK_H

#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "task.h"
#include "bsp_flash.h"
#include "BMI088driver.h"
#include "ist8310driver.h"
#include "AHRS.h"
#include "controller.h"
#include "tim.h"
#include "bsp_spi_srm.h"

#define SPI_DMA_GYRO_LENGHT       8
#define SPI_DMA_ACCEL_LENGHT      9
#define SPI_DMA_ACCEL_TEMP_LENGHT 4

#define IMU_DR_SHFITS        0
#define IMU_SPI_SHFITS       1
#define IMU_UPDATE_SHFITS    2
#define IMU_NOTIFY_SHFITS    3

#define BMI088_GYRO_RX_BUF_DATA_OFFSET  1
#define BMI088_ACCEL_RX_BUF_DATA_OFFSET 2

#define TEMP_SET 50.0f

#define TEMPERATURE_PID_KP 1600.0f //温度控制PID的kp
#define TEMPERATURE_PID_KI 0.1f    //温度控制PID的ki
#define TEMPERATURE_PID_KD 0.0f    //温度控制PID的kd

#define TEMPERATURE_PID_MAX_OUT   4500.0f //温度控制PID的max_out
#define TEMPERATURE_PID_MAX_IOUT 4400.0f  //温度控制PID的max_iout

#define MPU6500_TEMP_PWM_MAX 5000 //mpu6500控制温度的设置TIM的重载值，即给PWM最大为 MPU6500_TEMP_PWM_MAX - 1

#define INS_TASK_INIT_TIME 7 //任务开始初期 delay 一段时间

#define INS_YAW_ADDRESS_OFFSET    2
#define INS_PITCH_ADDRESS_OFFSET  0
#define INS_ROLL_ADDRESS_OFFSET   1

#define INS_GYRO_X_ADDRESS_OFFSET 0
#define INS_GYRO_Y_ADDRESS_OFFSET 1
#define INS_GYRO_Z_ADDRESS_OFFSET 2

#define INS_ACCEL_X_ADDRESS_OFFSET 0
#define INS_ACCEL_Y_ADDRESS_OFFSET 1
#define INS_ACCEL_Z_ADDRESS_OFFSET 2

#define INS_MAG_X_ADDRESS_OFFSET 0
#define INS_MAG_Y_ADDRESS_OFFSET 1
#define INS_MAG_Z_ADDRESS_OFFSET 2

#define FLASH_USER_ADDR ADDR_FLASH_SECTOR_9
#define FLASH_LENGTH    9

extern const fp32 *get_INS_quat_point(void);
extern const fp32 *get_INS_angle_point(void);
extern const fp32 *get_gyro_data_point(void);
extern const fp32 *get_accel_data_point(void);
extern const fp32 *get_mag_data_point(void);

extern void ChangeSPiFrequency(uint32_t frequency);
extern void imu_cmd_spi_dma(void);
extern void IMU_DMA_IRQHandler(void);

extern void Start_IMU_Task(void const * argument);

extern TaskHandle_t IMU_Task_local_handler;
extern volatile uint8_t gyro_update_flag;
extern volatile uint8_t accel_update_flag;
extern volatile uint8_t accel_temp_update_flag;
extern volatile uint8_t mag_update_flag;
extern __IO uint8_t camera_trigger_flag;
extern __IO uint8_t camera_offline_count;
extern __IO uint16_t num;
extern fp32 INS_angle[3];


#endif
