/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       INS_task.c/h
    *
  * @brief      主要利用陀螺仪bmi088，磁力计ist8310，完成姿态解算，得出欧拉角，
  *             提供通过bmi088的data ready 中断完成外部触发，减少数据等待延迟
  *             通过DMA的SPI传输节约CPU时间.
    *
  * @note				当前C板安装方式Angle与轴对应关系
  *             |----Angle----|-----轴------|
  *             |      0      |     YAW     |
  *             |      1      |     ROLL    |
  *             |      2      |     PITCH   |
  *             |-------------|-------------|
  *            当前C板安装方式与Gyro对应关系
  *             |----GYRO-----|-----轴------|
  *             |      0      |     PITCH   |
  *             |      1      |     ROLL    |
  *             |      2      |     YAW     |
  *             |-------------|-------------|
  *            当前C板安装方式与Accel对应关系
  *             |----Accel----|-----轴------|
  *             |      0      |     ROLL    |
  *             |      1      |     PITCH   |
  *             |      2      |     YAW     |
  *             |-------------|-------------|
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V2.0.0     Nov-11-2019     RM              1. support bmi088, but don't support mpu6500
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "imu_task.h"

__IO uint32_t uwTick_last = 0;            // 记录时间片起始点时刻的时间
__IO uint8_t camera_trigger_flag = 0;     // 相机触发标志位
__IO uint8_t camera_offline_count = 0xFF; // 相机离线检测计时器
//__IO uint16_t num;

// 安装位置旋转矩阵
#define BMI088_BOARD_INSTALL_SPIN_MATRIX \
    {0.0f, 1.0f, 0.0f},                  \
        {-1.0f, 0.0f, 0.0f},             \
    {                                    \
        0.0f, 0.0f, 1.0f                 \
    }

// 安装位置旋转矩阵
#define IST8310_BOARD_INSTALL_SPIN_MATRIX \
    {1.0f, 0.0f, 0.0f},                   \
        {0.0f, 1.0f, 0.0f},               \
    {                                     \
        0.0f, 0.0f, 1.0f                  \
    }

static void imu_get_value(void);
static void Offset_Cal(void);
static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088, ist8310_real_data_t *ist8310);
static void imu_temp_control(fp32 temp);
static void Offset_Getdata(uint16_t zeroTime);
static void imu_data_update(void);
static void WriteOffsetFromFlash(const float accOFFSet_flash[3], const float gyroOFFSet_flash[3], const float magOFFset_flash[3]);
static void GetOffsetFromFlash(float *accOFFSet_flash, float *gyroOFFSet_flash, float *magOFFset_flash);
void ChangeSPiFrequency(uint32_t frequency);
void imu_cmd_spi_dma(void);

extern SPI_HandleTypeDef hspi1;
TaskHandle_t IMU_Task_local_handler;

uint8_t gyro_dma_rx_buf[SPI_DMA_GYRO_LENGHT];
uint8_t gyro_dma_tx_buf[SPI_DMA_GYRO_LENGHT] = {0x82, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t accel_dma_rx_buf[SPI_DMA_ACCEL_LENGHT];
uint8_t accel_dma_tx_buf[SPI_DMA_ACCEL_LENGHT] = {0x92, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint8_t accel_temp_dma_rx_buf[SPI_DMA_ACCEL_TEMP_LENGHT];
uint8_t accel_temp_dma_tx_buf[SPI_DMA_ACCEL_TEMP_LENGHT] = {0xA2, 0xFF, 0xFF, 0xFF};

volatile uint8_t gyro_update_flag = 0;
volatile uint8_t accel_update_flag = 0;
volatile uint8_t accel_temp_update_flag = 0;
volatile uint8_t mag_update_flag = 0;

fp32 gyro_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 mag_scale_factor[3][3] = {IST8310_BOARD_INSTALL_SPIN_MATRIX};

static float  temperature;
static uint8_t first_temperate;
static PIDInstance imu_temp_pid;
static PID_Init_Config_s imu_temp_pid_config = {
    .Improve = PID_IMPROVE_NONE,
    .IntegralLimit = 1500.0f,
    .MaxOut = 2500.0f,
    .Kd = 0.0f,
    .Ki = 20.0f,
    .Kp = 1500.0f,
};
static const float timing_time = 0.001f; // tast run time , unit s.任务运行的时间 单位 s

// 加速度计低通滤波
static fp32 accel_fliter_1[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_2[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_3[3] = {0.0f, 0.0f, 0.0f};
static const fp32 fliter_num[3] = {1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};

// 该数据用于存放从IMU读取的角速度，加速度，磁力计值和计算出来的四元数
static fp32 INS_gyro[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_accel[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_mag[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f}; // euler angle, unit rad.欧拉角 单位 rad

bmi088_real_data_t bmi088;
static ist8310_real_data_t ist8310;

static int count = 0;

// 该数据用于存零漂
float accOFFSet[3] = {0, 0, 0};
float gyroOFFSet[3] = {0, 0, 0};
float magOFFSet[3] = {0, 0, 0};

// #define RESET_OFFSET

void Start_IMU_Task(void const *argument)
{
    // 红灯亮，代表c板启动
    osDelay(INS_TASK_INIT_TIME);

    // 陀螺仪磁力计初始化
    while (BMI088_init())
    {
        osDelay(100);
    }
    while (ist8310_init())
    {
        osDelay(100);
    }

  PIDInit(&imu_temp_pid,&imu_temp_pid_config);

// 清除flash
#ifdef RESET_OFFSET
    flash_erase_address(FLASH_USER_ADDR, 1);
    // 判断看门狗是否时间设置不够导致超时。若超时，红灯灭掉后会重新点亮
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
    // 获取矫正量
    Offset_Getdata(0);
    /* 矫正量放入flash中 */
    WriteOffsetFromFlash(accOFFSet, gyroOFFSet, magOFFSet);
#else
    GetOffsetFromFlash((float *)accOFFSet, (float *)gyroOFFSet, (float *)magOFFSet);
#endif

    // 从寄存器中读取陀螺仪数据
    BMI088_read(bmi088.gyro, bmi088.accel, &bmi088.temp);
    Offset_Cal();
    imu_cali_slove(INS_gyro, INS_accel, INS_mag, &bmi088, &ist8310);

    AHRS_init(INS_quat, INS_accel, INS_mag);

    accel_fliter_1[0] = accel_fliter_2[0] = accel_fliter_3[0] = INS_accel[0];
    accel_fliter_1[1] = accel_fliter_2[1] = accel_fliter_3[1] = INS_accel[1];
    accel_fliter_1[2] = accel_fliter_2[2] = accel_fliter_3[2] = INS_accel[2];

    // get the handle of task
    // 获取当前任务的任务句柄
    IMU_Task_local_handler = xTaskGetHandle(pcTaskGetName(NULL));
    // set spi frequency
    ChangeSPiFrequency(SPI_BAUDRATEPRESCALER_8);

    SPI1_DMA_init((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);

#ifndef RESET_OFFSET
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
#endif
    for (;;)
    {
        HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, GPIO_PIN_SET);
        // wait spi DMA tansmit done
        // 等待SPI DMA传输完毕
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS)
        {
        }

        imu_data_update();
        temperature = bmi088.temp;
        Offset_Cal();
		imu_cali_slove(INS_gyro, INS_accel, INS_mag, &bmi088, &ist8310);
        imu_get_value();


        // 结束imu任务红灯灭
        HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, GPIO_PIN_RESET);
    }
}

/**
 * @brief 更新四元数、欧拉角
 *
 */
static void imu_get_value(void)
{
    // 加速度计低通滤波
    // accel low-pass filter
    accel_fliter_1[0] = accel_fliter_2[0];
    accel_fliter_2[0] = accel_fliter_3[0];
    accel_fliter_3[0] = accel_fliter_2[0] * fliter_num[0] + accel_fliter_1[0] * fliter_num[1] + INS_accel[0] * fliter_num[2];

    accel_fliter_1[1] = accel_fliter_2[1];
    accel_fliter_2[1] = accel_fliter_3[1];
    accel_fliter_3[1] = accel_fliter_2[1] * fliter_num[0] + accel_fliter_1[1] * fliter_num[1] + INS_accel[1] * fliter_num[2];

    accel_fliter_1[2] = accel_fliter_2[2];
    accel_fliter_2[2] = accel_fliter_3[2];
    accel_fliter_3[2] = accel_fliter_2[2] * fliter_num[0] + accel_fliter_1[2] * fliter_num[1] + INS_accel[2] * fliter_num[2];

    AHRS_update(INS_quat, timing_time, INS_gyro, accel_fliter_3, INS_mag);
    get_angle(INS_quat, INS_angle + 2, INS_angle + 1, INS_angle);
}

// 从BMI088读数据
void imu_data_update(void)
{
    if (gyro_update_flag & (1 << IMU_NOTIFY_SHFITS))
    {
        gyro_update_flag &= ~(1 << IMU_NOTIFY_SHFITS);
        BMI088_gyro_read_over(gyro_dma_rx_buf + BMI088_GYRO_RX_BUF_DATA_OFFSET, bmi088.gyro);
    }

    if (accel_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        BMI088_accel_read_over(accel_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET, bmi088.accel, &bmi088.time);
    }

    if (accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_temp_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        BMI088_temperature_read_over(accel_temp_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET, &bmi088.temp);
        imu_temp_control(bmi088.temp);
    }
    // because no use ist8310 and save time, can no use ist8310readmag
    if (mag_update_flag &= 1 << IMU_DR_SHFITS)
    {
        mag_update_flag &= ~(1 << IMU_DR_SHFITS); // 获得标志位
        mag_update_flag |= (1 << IMU_SPI_SHFITS); // 清除标志位
        //        ist8310_read_mag(ist8310.mag);
    }
}

/**
 * @brief 减去零漂
 *
 */
static void Offset_Cal(void)
{
    for (int i = 0; i < 3; i++)
    {
        bmi088.gyro[i] -= gyroOFFSet[i];
        bmi088.accel[i] -= accOFFSet[i];
    }
}

/**
 * @brief          旋转陀螺仪,加速度计和磁力计,因为设备有不同安装方式
 * @param[out]     gyro: 旋转过后的角速度
 * @param[out]     accel: 旋转过后的加速度
 * @param[out]     mag: 旋转过后的磁力计数据
 * @param[in]      bmi088: 陀螺仪和加速度计数据
 * @param[in]      ist8310: 磁力计数据
 * @retval         none
 */
static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088, ist8310_real_data_t *ist8310)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i] = bmi088->gyro[0] * gyro_scale_factor[i][0] + bmi088->gyro[1] * gyro_scale_factor[i][1] + bmi088->gyro[2] * gyro_scale_factor[i][2];
        accel[i] = bmi088->accel[0] * accel_scale_factor[i][0] + bmi088->accel[1] * accel_scale_factor[i][1] + bmi088->accel[2] * accel_scale_factor[i][2];
        mag[i] = ist8310->mag[0] * mag_scale_factor[i][0] + ist8310->mag[1] * mag_scale_factor[i][1] + ist8310->mag[2] * mag_scale_factor[i][2];
    }
}

/**
 * @brief          控制bmi088的温度
 * @param[in]      temp:bmi088的温度
 * @retval         none
 */
static void imu_temp_control(fp32 temp)
{
    uint16_t tempPWM;
    static uint8_t temp_constant_time = 0;
    if (first_temperate)
    {
        PIDCalculate(&imu_temp_pid, temp, TEMP_SET);
        if (imu_temp_pid.Output < 0.0f)
        {
            imu_temp_pid.Output = 0.0f;
        }
        tempPWM = (uint16_t)imu_temp_pid.Output;
        __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, tempPWM);
    }
    else
    {
        // 在没有达到设置的温度，一直最大功率加热
        // in beginning, max power
        if (temp > TEMP_SET)
        {
            temp_constant_time++;
            if (temp_constant_time > 200)
            {
                // 达到设置温度，将积分项设置为一半最大功率，加速收敛
                first_temperate = 1;
                imu_temp_pid.Iout = MPU6500_TEMP_PWM_MAX / 2.0f;
            }
        }
        __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, MPU6500_TEMP_PWM_MAX - 1);
    }
}

/**
 * @Description: 得到零漂数据 同时也需要对温度进行控制
 * @Auther: zd
 * @Date: 2021-01-16 12:07:31
 * @param {uint16_t} zeroTime
 */
void Offset_Getdata(uint16_t zeroTime)
{
    // 当温度稳定之后 才会进行计数
    uint16_t timeToStable = 0;
    uint16_t timeCount = zeroTime;

    for (;;)
    {

        // 获取偏置数据
        BMI088_read(bmi088.gyro, bmi088.accel, &bmi088.temp);
        // 温度控制
        imu_temp_control(bmi088.temp);
        // 当温度达到了之后才会累计偏移值
        if ((bmi088.temp < (TEMP_SET + 0.2f)) && (bmi088.temp > (TEMP_SET - 0.2f)))
        {
            // 先稳定一段时间
            if (timeToStable < 5000)
            {
                timeToStable++;
            }
            else
            {
                // 然后进行偏移值的获取
                for (int i = 0; i < 3; i++)
                {
                    gyroOFFSet[i] += bmi088.gyro[i];
                }
                timeCount++;
            }
        }
        else
        {
            timeToStable = 0;
        }
        if (timeCount == 5000)
        {
            break;
        }
        osDelay(1);
    }
    for (int i = 0; i < 3; i++)
    {
        gyroOFFSet[i] /= 5000;
    }
}

// 改变SPI的频率
void ChangeSPiFrequency(uint32_t frequency)
{
    hspi1.Init.BaudRatePrescaler = frequency;

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}

/**
 * @brief          获取四元数
 * @param[in]      none
 * @retval         INS_quat的指针
 */
const fp32 *get_INS_quat_point(void)
{
    return INS_quat;
}

/**
 * @brief          获取欧拉角, 0:yaw, 1:pitch, 2:roll 单位 rad
 * @param[in]      none
 * @retval         INS_angle的指针
 */
const fp32 *get_INS_angle_point(void)
{
    return INS_angle;
}

/**
 * @brief          获取角速度,0:x轴, 1:y轴, 2:roll轴 单位 rad/s
 * @param[in]      none
 * @retval         INS_gyro的指针
 */
const fp32 *get_gyro_data_point(void)
{
    return INS_gyro;
}

/**
 * @brief          获取加速度,0:x轴, 1:y轴, 2:roll轴 单位 m/s2
 * @param[in]      none
 * @retval         INS_accel的指针
 */
const fp32 *get_accel_data_point(void)
{
    return INS_accel;
}

/**
 * @brief          获取加速度,0:x轴, 1:y轴, 2:roll轴 单位 ut
 * @param[in]      none
 * @retval         INS_mag的指针
 */
const fp32 *get_mag_data_point(void)
{
    return INS_mag;
}

/**
 * @brief          根据imu_update_flag的值开启SPI DMA
 * @param[in]      temp:bmi088的温度
 * @retval         none
 */
void imu_cmd_spi_dma(void)
{
    UBaseType_t uxSavedInterruptStatus;
    uxSavedInterruptStatus = taskENTER_CRITICAL_FROM_ISR();

    // 开启陀螺仪的DMA传输
    if ((gyro_update_flag & (1 << IMU_DR_SHFITS)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN) && !(accel_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        gyro_update_flag &= ~(1 << IMU_DR_SHFITS);
        gyro_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }

    // 开启加速度计的DMA传输
    if ((accel_update_flag & (1 << IMU_DR_SHFITS)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN) && !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)accel_dma_tx_buf, (uint32_t)accel_dma_rx_buf, SPI_DMA_ACCEL_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }
    if ((accel_temp_update_flag & (1 << IMU_DR_SHFITS)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN) && !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_temp_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_temp_update_flag |= (1 << IMU_SPI_SHFITS);

        HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_RESET);
        SPI1_DMA_enable((uint32_t)accel_temp_dma_tx_buf, (uint32_t)accel_temp_dma_rx_buf, SPI_DMA_ACCEL_TEMP_LENGHT);
        taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
        return;
    }

    taskEXIT_CRITICAL_FROM_ISR(uxSavedInterruptStatus);
}

// IMU的DMA中断配置，在it.c中调用
void IMU_DMA_IRQHandler(void)
{

    if (__HAL_DMA_GET_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx)) != RESET)
    {
        __HAL_DMA_CLEAR_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));

        // gyro read over
        // 陀螺仪读取完毕
        if (gyro_update_flag & (1 << IMU_SPI_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_SPI_SHFITS);
            gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
        }

        // accel read over
        // 加速度计读取完毕
        if (accel_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
        }
        // temperature read over
        // 温度读取完毕
        if (accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_temp_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
        }

        imu_cmd_spi_dma();

        if (gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            gyro_update_flag |= (1 << IMU_NOTIFY_SHFITS);

            // 开启IMU的内部软件中断
            __HAL_GPIO_EXTI_GENERATE_SWIT(IMU_INT_Pin);
        }
    }
}
/**
 * @Description: 将校准数值写入Flash
 * @Auther: zd
 * @Date: 2021-01-16 13:28:16
 * @param {int32_t} accOFFSet_flash 	加速度偏移
 * @param {int32_t} gyroOFFSet_flash	角速度偏移
 * @param {int32_t} magOFFset_flash	磁力计偏移
 */
void WriteOffsetFromFlash(const float accOFFSet_flash[3], const float gyroOFFSet_flash[3], const float magOFFset_flash[3])
{
    float writeBuffer[FLASH_LENGTH];
    uint8_t i;
    for (i = 0; i < FLASH_LENGTH; i++)
    {
        if (i < FLASH_LENGTH / 3)
        {
            writeBuffer[i] = accOFFSet_flash[i];
        }
        else if (i < 2 * FLASH_LENGTH / 3)
        {
            writeBuffer[i] = gyroOFFSet_flash[i - 3];
        }
        else
        {
            writeBuffer[i] = magOFFset_flash[i - 6];
        }
    }
    // 写入flash前要先清除数据
    flash_erase_address(FLASH_USER_ADDR, 1);
    /* flash写入好像是32位的 所以需要除四 */
    flash_write_single_address(FLASH_USER_ADDR, (uint32_t *)writeBuffer, sizeof(writeBuffer) / 4U);
}

/**
 * @Description: 从flash得到陀螺仪数值
 * @Auther: zd
 * @Date: 2021-01-16 13:28:16
 * @param {int32_t} accOFFSet_flash 	加速度偏移
 * @param {int32_t} gyroOFFSet_flash	角速度偏移
 * @param {int32_t} magOFFset_flash	磁力计偏移
 */
void GetOffsetFromFlash(float *accOFFSet_flash, float *gyroOFFSet_flash, float *magOFFset_flash)
{
    uint8_t i;
    float getBuffer[FLASH_LENGTH];
    // 从flash中读取9个32位
    flash_read(FLASH_USER_ADDR, (uint32_t *)getBuffer, sizeof(getBuffer) / 4U);
    for (i = 0; i < FLASH_LENGTH; i++)
    {
        if (i < FLASH_LENGTH / 3)
        {
            *(accOFFSet_flash + i) = getBuffer[i];
        }
        else if (i < 2 * FLASH_LENGTH / 3)
        {
            *(gyroOFFSet_flash + i - 3) = getBuffer[i];
        }
        else
        {
            *(magOFFset_flash + i - 6) = getBuffer[i];
        }
    }
}

