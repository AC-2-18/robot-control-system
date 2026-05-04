#ifndef __DIRECTIONAL_FILTER_H
#define __DIRECTIONAL_FILTER_H

#include "main.h"

/**
 * @brief 方向自适应滤波初始化函数
 * @note 重置滤波静态变量为中心值，避免上电初值异常
 * @param center: 滤波中心基准值
 */
void directional_filter_init(float center);

/**
 * @brief 方向感知自适应滤波核心函数
 * @note 向中心移动时强滤波，远离中心时弱滤波，中心附近强制归中
 * @param raw_value: 原始输入值（如遥控摇杆AD值）
 * @param center: 滤波中心基准值（如摇杆中位值）
 * @return 滤波后的值
 */
float directional_adaptive_filter(float raw_value, float center);

#endif
