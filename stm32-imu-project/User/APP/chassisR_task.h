/**
 * @file    chassisR_task.h
 * @brief   右侧底盘控制
 * 输入：INS姿态、CAN1电机反馈、遥控目标及左腿状态。
 * 输出：右侧关节与轮毂力矩；共享转向、横滚、防劈叉补偿。
 * 调度/协作：名义约3ms；三次CAN发送分别延时1ms。等待INS收敛后初始化。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

#ifndef __CHASSISR_TASK_H
#define __CHASSISR_TASK_H

/* ==================== 依赖头文件 ==================== */

#include "main.h"
#include "dm4310_drv.h"
#include "pid.h"
#include "VMC_calc.h"
#include "INS_task.h"
#include "landing_guard.h"

/* ==================== 参数与常量 ==================== */

/* ==================== 横滚补偿参数 ==================== */
#define ROLL_PID_KP 140.0f
#define ROLL_PID_KI 0.0f
#define ROLL_PID_KD 10.0f
#define ROLL_PID_MAX_OUT 100.0f
#define ROLL_PID_MAX_IOUT 0.0f

/* ==================== 防劈叉补偿参数 ==================== */
#define TP_PID_KP 30.0f
#define TP_PID_KI 0.0f
#define TP_PID_KD 1.0f
#define TP_PID_MAX_OUT 2.0f
#define TP_PID_MAX_IOUT 0.0f

/* ==================== 偏航补偿参数 ==================== */
#define TURN_PID_KP 2.5f
#define TURN_PID_KI 0.0f
#define TURN_PID_KD 0.3f
#define TURN_PID_MAX_OUT 1.0f //轮毂电机的额定扭矩
#define TURN_PID_MAX_IOUT 0.0f

// 耦合运动控制参数
#define TURN_RATE_BASE 3.0f // 静止时最大转向率 (rad/s, 约172°/s)
#define TURN_SPEED_FACTOR 0.3f // 速度对转向率的限制系数（越大高速转向越保守）
#define MAX_AUTO_ROLL 0.45f // 最大自动侧倾角 (rad, 约26°)
#define AUTO_ROLL_DIR 1.0f // 侧倾方向：若实测向弯外侧倾，改为 -1.0f
#define AUTO_ROLL_GAIN 1.0f // 侧倾强度：0=关闭，1=理论值，>1 更大侧倾

// 行驶速度限幅（小场地调小）
#define MAX_FWD_SPEED 0.80f // 前进最大速度 (m/s)，当前满杆约1.02
#define MAX_REV_SPEED 0.50f // 后退最大速度 (m/s)
#define TURN_REV_INVERT 1 // 后退时转向反向：1=启用，0=关闭

/* ==================== 数据类型（字段布局保持不变） ==================== */
typedef struct
{

    /* ==================== 电机反馈与指令 ==================== */
    Joint_Motor_t joint_motor[4];
    Wheel_Motor_t wheel_motor[2];

    /* ==================== 运动目标 ==================== */
    float v_set; //期望速度，单位是m/s
    float x_set; //期望位置，单位是m
    float target_v;

    float turn_set; //期望yaw轴弧度
    float roll_set; //期望roll轴弧度
    float roll_x;
    float phi_set;
    float theta_set;

    /* ==================== 腿长目标 ==================== */
    float leg_set; //期望腿长，单位是m
    float last_leg_set;

    /* ==================== 速度与位置观测 ==================== */
    float v_filter; //滤波后的车体速度，单位是m/s
    float x_filter; //滤波后的车体位置，单位是m

    /* ==================== 左右姿态反馈 ==================== */
    float myPithR;
    float myPithGyroR;
    float myPithL;
    float myPithGyroL;
    float roll;
    float total_yaw;
    float theta_err; //两腿夹角误差

    /* ==================== 共享补偿输出 ==================== */
    float turn_T; //yaw轴补偿
    float roll_f0; //roll轴补偿
    float roll_auto; //自动侧倾角

    float leg_tp; //防劈叉补偿

    /* ==================== 动作与保护状态 ==================== */
    volatile landing_guard_t landing_guard; // 提起/落地恢复状态
    uint8_t start_flag; //启动标志

    uint8_t jump_flag; //右腿跳跃标志
    uint8_t jump_flag2; //左腿跳跃标志

    uint8_t prejump_flag; //预跳跃标志
    uint8_t recover_flag; //一种情况下的倒地自起标志

    uint32_t jump_end_timer; //放大扭矩时间

    uint32_t recover_timer; //倒地自启计时器
    uint8_t recover_num; //倒地自起次数

    uint8_t jump_lock; //左右用一个

} chassis_t;

/* ==================== 函数接口 ==================== */
extern void ChassisR_init(chassis_t *chassis, vmc_leg_t *vmc, PidTypeDef *legr);
extern void ChassisR_task(void);
extern void Pensation_init(PidTypeDef *roll, PidTypeDef *Tp, PidTypeDef *turn);
extern void mySaturate(float *in, float min, float max);
extern void chassisR_feedback_update(chassis_t *chassis, vmc_leg_t *vmc, INS_t *ins);
extern void chassisR_control_loop(chassis_t *chassis, vmc_leg_t *vmcr, INS_t *ins, float *LQR_K, PidTypeDef *leg);

#endif
