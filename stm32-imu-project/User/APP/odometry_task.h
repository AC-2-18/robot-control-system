#ifndef __ODOMETRY_TASK_H
#define __ODOMETRY_TASK_H

#include "main.h"
#include "chassisR_task.h" // 需要引用v_filter
#include "INS_task.h"      // 需要引用Yaw和Gyro

// 任务周期，建议与Observe任务保持同步或略慢，例如 5ms
#define ODOM_TASK_PERIOD 5 
#define DEG_TO_RAD 0.0174532925f

typedef struct
{
    // --- 导航核心数据 (World Frame) ---
    float x_world;      // 世界坐标系 X (m)
    float y_world;      // 世界坐标系 Y (m)
    float yaw_world;    // 世界坐标系 Yaw (rad)
    
    // --- 速度信息 (Body Frame) ---
    float vx_body;      // 机体坐标系前进速度 (m/s)
    float vy_body;      // 机体坐标系横向速度 (m/s) (平衡车通常为0，除非考虑侧滑)
    float wz_body;      // 机体自转角速度 (rad/s)

    // --- 辅助显示数据 (用于 Web 端 3D 模型) ---
    float roll;         // (rad)
    float pitch;        // (rad)
    float height;       // 机体离地高度 (m)，取两腿平均
    
    // --- 标志位 ---
    uint8_t init_flag;  // 初始化完成标志

} Odometer_t;

extern Odometer_t odom_data;

void Send_Odom_To_ESP32(void);
extern void Odometry_Init(void);
extern void Odometry_task(void);
extern void Odometry_Reset(float x, float y, float yaw); // 重置坐标接口

#endif
