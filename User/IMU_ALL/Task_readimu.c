#include "Task_readimu.h"
#include "FreeRTOS.h"
#include "task.h"
#include "spi.h"

// 俯仰角初始值（用于记录初始化后的基准俯仰角）
float Pitch_Initail = 0;
// 偏航角速度缓存数组（可用于历史数据对比或扩展滤波）
float Yaw_Speed[2] = {0};
// 偏航角初始值（用于记录初始化后的基准偏航角）
float Yaw_Initail = 0;

// 偏航角速度一阶低通滤波系数（0~1，值越大响应越快，滤波效果越弱）
#define YAW_GYRO_ALPHA   0.15f

// 滤波后的偏航角速度（deg/s）
float Yaw_Speed_Filtered = 0.0f;

/**
 * @brief  偏航角速度一阶低通滤波更新（内联函数，减少函数调用开销）
 * @note   每次调用INS_Task()后执行，对原始Z轴角速度进行平滑处理
 * @param  无
 * @retval 无
 */
static inline void Update_Yaw_Speed_Filter(void)
{
    float gyro_z = INS.Gyro[2];   // 原始Z轴角速度（偏航方向，单位：deg/s）

    // 一阶低通滤波公式：output = 历史输出*(1-α) + 当前输入*α
    Yaw_Speed_Filtered =
        Yaw_Speed_Filtered * (1.0f - YAW_GYRO_ALPHA) +
        gyro_z * YAW_GYRO_ALPHA;

    // 将滤波后的偏航角速度存入全局速度数组（Z轴对应偏航方向）
    Velocity_Easy_Now[2] = Yaw_Speed_Filtered;
}

/**
 * @brief  IMU数据读取任务（FreeRTOS任务）
 * @param  pvParameters: 任务参数（未使用，FreeRTOS标准参数）
 * @retval 无
 */
void Task_IMU_Read(void* pvParameters)
{
    DWT_Init(168);  // 初始化DWT高精度计时器（内核时钟168MHz，用于精准计时/延时）
    
    // 等待BMI088传感器初始化成功（SPI1接口，执行零偏校准）
    while (BMI088_init(&hspi1, 1) != BMI088_NO_ERROR);
    
    INS_Init();     // 初始化惯性导航（INS）系统（姿态解算、数据融合等）
    // Initialization_Alert_Tone();  // 初始化提示音（注释未启用，需配合音频驱动）

    UBaseType_t highWaterMark = 0;  // 任务栈高水位线（用于栈空间优化）
    static portTickType currentTime; // 任务调度基准时间（用于固定周期调度）
    highWaterMark = uxTaskGetStackHighWaterMark(NULL); // 获取初始栈高水位线
    uint16_t a = 0;  // 计数变量（用于触发基准俯仰角记录）

    while (1)
    {
        currentTime = xTaskGetTickCount(); // 获取当前系统滴答计数

        INS_Task();  // 执行INS核心任务（读取IMU原始数据、更新姿态解算结果）
        // Update_Yaw_Speed_Filter();  // 偏航角速度滤波更新（注释未启用）

        // 计数达到50000次时，记录当前俯仰角作为初始基准值
        if (a == 50000)
        {
            Pitch_Initail = INS.Pitch;
        }

        // 固定周期延时：确保任务每3个系统滴答周期执行一次（需结合configTICK_RATE_HZ计算实际时间）
        vTaskDelayUntil(&currentTime, 3);
        a++;  // 计数自增
    }
}
