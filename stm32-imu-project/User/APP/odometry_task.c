/**
 * @file    odometry_task.c
 * @brief   里程计与ESP32数据发送
 * 输入：滤波速度、INS姿态及左右腿几何状态。
 * 输出：世界坐标位置、高度及UART7 DMA数据帧。
 * 调度/协作：每轮延时5ms；等待INS收敛。协议直接拷贝Odometer_t布局。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

/* ==================== 依赖头文件 ==================== */

#include "odometry_task.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "usart.h"

/* ==================== 文件数据与共享引用（保持原声明顺序） ==================== */
Odometer_t odom_data;

extern INS_t INS;
extern chassis_t chassis_move; // 获取 v_filter 和 腿长
extern vmc_leg_t left;
extern vmc_leg_t right; // 获取腿长计算高度

static uint8_t odom_tx_buf[sizeof(Odometer_t) + 2]; // 结构体大小 + 2字节帧头

/* ==================== 数据发送 ==================== */

/** @brief UART空闲时装填帧头和结构体数据，启动DMA发送。 */
void Send_Odom_To_ESP32(void)
{
    // 1. 检查上次 DMA 是否还没发完，没发完就跳过，防止冲突
    extern UART_HandleTypeDef huart7; // 你用的是串口7
    if (huart7.gState != HAL_UART_STATE_READY)
        return;

    // 2. 装填帧头
    odom_tx_buf[0] = 0x5A;
    odom_tx_buf[1] = 0xA5;

    // 3. 拷贝数据（保护现场，防止发送时数据被任务修改）
    memcpy(&odom_tx_buf[2], &odom_data, sizeof(Odometer_t));

    // 4. 开启 DMA 发送
    HAL_UART_Transmit_DMA(&huart7, odom_tx_buf, sizeof(odom_tx_buf));
}

/** @brief 持续解算世界坐标位置、机体状态和高度，并发送里程计。 */

/* ==================== 任务入口 ==================== */
void Odometry_task(void)
{
    // 等待INS收敛，与底盘任务保持一致
    while (INS.ins_flag == 0)
    {
        osDelay(1);
    }

    Odometry_Init();

    while (1)
    {
        // 1. 获取基础数据
        odom_data.vx_body = chassis_move.v_filter; // 来自观测器的滤波速度
        odom_data.vy_body = 0.0f; // 平衡轮足假设无侧向滑移，若有视觉观测可补充
        odom_data.wz_body = INS.Gyro[2]; // Z轴角速度

        // 2. 复制INS姿态（当前INS输出单位为rad，无额外角度转换）
        odom_data.roll = INS.Roll;
        odom_data.pitch = INS.Pitch;
        odom_data.yaw_world = INS.YawTotalAngle; // 累计弧度

        // 3. 高度计算 (用于3D模型展示)
        // 计算两腿垂直高度的平均值：L0 * cos(theta)
        float h_left = left.L0 * arm_cos_f32(left.theta);
        float h_right = right.L0 * arm_cos_f32(right.theta);
        odom_data.height = (h_left + h_right) / 2.0f;

        // 4. 航位推算 (Dead Reckoning)
        // dx = v * cos(yaw) * dt
        // dy = v * sin(yaw) * dt
        float dt = (float)ODOM_TASK_PERIOD / 1000.0f;
        float ds = odom_data.vx_body * dt; // 当前周期的位移增量

        odom_data.x_world += ds * arm_cos_f32(odom_data.yaw_world);
        odom_data.y_world += ds * arm_sin_f32(odom_data.yaw_world);

        Send_Odom_To_ESP32();
        osDelay(ODOM_TASK_PERIOD);
    }
}

/* ==================== 初始化与重置 ==================== */

/** @brief 初始化里程计中当前函数显式设置的字段。 */
void Odometry_Init(void)
{
    odom_data.x_world = 0.0f;
    odom_data.y_world = 0.0f;
    odom_data.yaw_world = 0.0f;
    odom_data.vx_body = 0.0f;
    odom_data.wz_body = 0.0f;
    odom_data.init_flag = 1;
}

// 提供给外部的重置接口，例如当激光雷达重定位成功后调用

/** @brief 重设x/y位置；当前实现未使用yaw参数。 */
void Odometry_Reset(float x, float y, float yaw)
{
    odom_data.x_world = x;
    odom_data.y_world = y;
    // 注意：INS的YawTotalAngle是累积的，这里只重置里程计的逻辑零点可能需要更复杂的处理
    // 简单做法是记录一个 offset，这里暂且直接赋值，实际使用可能需要减去 INS 的当前值作为 offset
    // 但为了适配现有 INS 结构，通常我们不动 INS，只改这里的 x_world, y_world
}
