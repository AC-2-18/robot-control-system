/**
 * @file    chassisL_task.h
 * @brief   左侧底盘控制
 * 输入：INS姿态、CAN2电机反馈及共享补偿。
 * 输出：左侧两个关节与轮毂力矩。
 * 调度/协作：名义约3ms；三次CAN发送分别延时1ms。左右共用chassis_move。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

#ifndef __CHASSISL_TASK_H
#define __CHASSISL_TASK_H

/* ==================== 依赖头文件 ==================== */

#include "main.h"
#include "dm4310_drv.h"
#include "chassisR_task.h"

/* ==================== 函数接口 ==================== */
extern void ChassisL_task(void);

extern void ChassisL_init(chassis_t *chassis, vmc_leg_t *vmc, PidTypeDef *legl);
extern void chassisL_feedback_update(chassis_t *chassis, vmc_leg_t *vmc, INS_t *ins);
extern void chassisL_control_loop(chassis_t *chassis, vmc_leg_t *vmcl, INS_t *ins, float *LQR_K, PidTypeDef *leg);

#endif
