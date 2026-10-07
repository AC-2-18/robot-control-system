/**
 * @file    observe_task.h
 * @brief   机体速度与位置观测
 * 输入：左右轮速、腿部运动及机体加速度。
 * 输出：chassis_move.v_filter/x_filter。
 * 调度/协作：每轮延时3ms；等待INS收敛。人为提起状态暂停观测。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

#ifndef __OBSERVE_TASK_H
#define __OBSERVE_TASK_H

/* ==================== 依赖头文件 ==================== */

#include "stdint.h"
#include "ins_task.h"
#include "chassisL_task.h"
#include "main.h"

/* ==================== 函数接口 ==================== */
extern void Observe_task(void);
extern void xvEstimateKF_Init(KalmanFilter_t *EstimateKF);
extern void xvEstimateKF_Update(KalmanFilter_t *EstimateKF, float acc, float vel);
extern fp32 RAMP_float(fp32 final, fp32 now, fp32 ramp);

#endif
