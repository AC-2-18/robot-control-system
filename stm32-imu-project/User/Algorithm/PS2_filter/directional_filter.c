#include "directional_filter.h"
//根据摇杆移动方向动态一阶低通滤波

// 静态变量：封装滤波状态，避免全局污染
static float filtered = 0.0f;
//static float last_raw = 0.0f;

/**
 * @brief 方向自适应滤波初始化
 * @param center: 滤波中心基准值
 */
void directional_filter_init(float center)
{
    filtered = center;
    //last_raw = center;
}

/**
 * @brief 方向感知滤波：向中心移动时用强滤波，远离中心时用弱滤波
 * @param raw_value: 原始输入值（如遥控摇杆原始值）
 * @param center: 滤波中心值（如摇杆中位值）
 * @return 滤波后的值
 */
float directional_adaptive_filter(float raw_value, float center)
{
//    // 判断移动方向
//    float raw_to_center = raw_value - center;
//    float filtered_to_center = filtered - center;
//    
//    // 方向标志：
//    // >0：向正方向移动（大于中心）
//    // <0：向负方向移动（小于中心）
//    // 如果raw和filtered在中心同侧，且都在远离中心
//    int direction_away = 0;
//    if(raw_to_center * filtered_to_center > 0)  // 同侧
//    {
//        if(fabs(raw_to_center) > fabs(filtered_to_center))
//        {
//            direction_away = 1;  // 正在远离中心
//        }
//        else
//        {
//            direction_away = -1; // 正在靠近中心
//        }
//    }
//    
//    // 自适应选择系数
    float alpha;
//    if(direction_away == 1)
//    {
//        // 远离中心：快速响应
//        alpha = 0.5;
//    }
//    else if(direction_away == -1)
//    {
//        // 靠近中心：中等速度
        alpha = 0.8f;
//    }
//    else 
//    {
//        // 跨越中心或抖动：强滤波
//        alpha = 0.9f;
//    }
    
    // 特别处理：如果原始值已经在中心附近，强制快速归中
    if(fabs(raw_value - center) < 5.0f)
    {
        alpha = 0.9f;
        raw_value = center;  // 直接使用中心值
    }
    
    // 一阶低通滤波核心计算
    filtered = filtered + alpha * (raw_value - filtered);
    
//    // 中心死区：避免微小抖动
//    if(fabs(filtered - center)< 5.0f)
//    {
//        filtered = center;
//    }
    
    // last_raw = raw_value;
    return filtered;
}
