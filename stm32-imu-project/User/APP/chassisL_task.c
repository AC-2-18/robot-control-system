/**
 * @file    chassisL_task.c
 * @brief   左侧底盘控制
 * 输入：INS姿态、CAN2电机反馈及共享补偿。
 * 输出：左侧两个关节与轮毂力矩。
 * 调度/协作：名义约3ms；三次CAN发送分别延时1ms。左右共用chassis_move。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

/* ==================== 依赖头文件 ==================== */

#include "chassisL_task.h"
#include "fdcan.h"
#include "VMC_calc.h"

#include "INS_task.h"
#include "cmsis_os.h"
#include "pid.h"

// 超时阈值：6ms一次循环，500次约1500ms

/* ==================== 跳跃参数（沿用当前实机设置） ==================== */
#define JUMP_TIMEOUT_THRESHOLD_L 200
// 前馈力矩：建议先从 0.5f 开始
#define JUMP_PITCH_BACK_FORCE_L 0.05f

/* ==================== 文件数据与共享引用（保持原声明顺序） ==================== */
uint32_t jump_error_time_L = 0; // 强制起跳计时器
extern uint32_t jump_error_time_R;

vmc_leg_t left;

// clang-format off
float LQR_K_L[12]={  
  -3.3259  , -0.2272,   -1.2959,   -1.2122 ,   3.3133,    0.3249,
    2.5219 ,   0.2142 ,   1.8118 ,   1.6073 ,   8.2857 ,   0.4180
};
// clang-format on

extern float Poly_Coefficient[12][4];

extern chassis_t chassis_move;

float jump_time2;
extern float jump_time;

PidTypeDef LegL_Pid;

extern INS_t INS;
uint32_t CHASSL_TIME = 1;

/** @brief 左腿任务入口：等待INS、初始化、反馈更新、控制计算及CAN2发送。 */

/* ==================== 任务入口 ==================== */
void ChassisL_task(void)
{
    while (INS.ins_flag == 0)
    { //等待加速度收敛
        osDelay(1);
    }
    ChassisL_init(&chassis_move, &left, &LegL_Pid); //初始化左边两个关节电机和左边轮毂电机的id和控制模式、初始化腿部

    while (1)
    {
        chassisL_feedback_update(&chassis_move, &left, &INS); //更新数据

        chassisL_control_loop(&chassis_move, &left, &INS, LQR_K_L, &LegL_Pid); //控制计算

        if (chassis_move.start_flag == 1)
        {
            mit_ctrl(&hfdcan2, 0x08, 0.0f, 0.0f, 0.0f, 0.0f, left.torque_set[1]); //left.torque_set[1]
            osDelay(CHASSL_TIME);
            mit_ctrl(&hfdcan2, 0x06, 0.0f, 0.0f, 0.0f, 0.0f, left.torque_set[0]);
            osDelay(CHASSL_TIME);
            mit_ctrl2(&hfdcan2, 0x01, 0.0f, 0.0f, 0.0f, 0.0f, chassis_move.wheel_motor[1].wheel_T); //左边边轮毂电机
            osDelay(CHASSL_TIME);
        }
        else if (chassis_move.start_flag == 0)
        {
            mit_ctrl(&hfdcan2, 0x08, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f); //left.torque_set[1]
            osDelay(CHASSL_TIME);
            mit_ctrl(&hfdcan2, 0x06, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            osDelay(CHASSL_TIME);
            mit_ctrl2(&hfdcan2, 0x01, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f); //左边轮毂电机
            osDelay(CHASSL_TIME);
        }
    }
}

/* ==================== 初始化 ==================== */

/** @brief 配置左侧电机ID、腿部几何和腿长PID，并发送电机使能命令。 */
void ChassisL_init(chassis_t *chassis, vmc_leg_t *vmc, PidTypeDef *legl)
{
    const static float legl_pid[3] = {LEG_PID_KP, LEG_PID_KI, LEG_PID_KD};

    joint_motor_init(&chassis->joint_motor[2], 6, MIT_MODE); //发送id为6
    joint_motor_init(&chassis->joint_motor[3], 8, MIT_MODE); //发送id为8

    wheel_motor_init(&chassis->wheel_motor[1], 1, MIT_MODE); //发送id为1

    VMC_init(vmc); //给杆长赋值

    PID_init(legl, PID_POSITION, legl_pid, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT); //腿长pid

    for (int j = 0; j < 10; j++)
    {
        enable_motor_mode(&hfdcan2, chassis->joint_motor[3].para.id, chassis->joint_motor[3].mode);
        osDelay(1);
    }
    for (int j = 0; j < 10; j++)
    {
        enable_motor_mode(&hfdcan2, chassis->joint_motor[2].para.id, chassis->joint_motor[2].mode);
        osDelay(1);
    }
    for (int j = 0; j < 10; j++)
    {
        enable_motor_mode(&hfdcan2, chassis->wheel_motor[1].para.id, chassis->wheel_motor[1].mode); //左边轮毂电机
        osDelay(1);
    }

    chassis->jump_end_timer = 0; //跳跃结束时间

    chassis->jump_lock = 0; //清零跳跃锁
}

/* ==================== 反馈更新 ==================== */

/** @brief 更新左腿关节角，并按左侧坐标约定转换俯仰反馈。 */
void chassisL_feedback_update(chassis_t *chassis, vmc_leg_t *vmc, INS_t *ins)
{
    vmc->phi1 = pi / 2.0f + chassis->joint_motor[2].para.pos;
    vmc->phi4 = pi / 2.0f + chassis->joint_motor[3].para.pos;

    chassis->myPithL = 0.0f - ins->Pitch;
    chassis->myPithGyroL = 0.0f - ins->Gyro[1];
}

extern uint8_t right_flag;
uint8_t left_flag;
extern float mg;
extern float jump_time;

/* ==================== 控制计算 ==================== */

/** @brief 计算左侧力矩，读取共享补偿并执行左侧动作分支。 */
void chassisL_control_loop(chassis_t *chassis, vmc_leg_t *vmcl, INS_t *ins, float *LQR_K, PidTypeDef *leg)
{

    /* ==================== 1. 腿部状态解算 ==================== */
    VMC_calc_1_left(vmcl, ins,
                    ((float)CHASSL_TIME) * 3.0f /
                        1000.0f); //计算theta和d_theta给lqr用，同时也计算左腿长L0,该任务控制周期是3*0.001秒
    //固定高度调试K
    for (int i = 0; i < 12; i++)
    {
        LQR_K[i] = LQR_K_calc(&Poly_Coefficient[i][0], vmcl->L0);
    }

    //		float fixed_LQR_K[12] = {
    //        -3.3259, -0.2272, -1.2959, -1.2122, 3.3133, 0.3249,     // 轮子控制
    //        2.5219, 0.2142, 1.8118, 1.6073, 8.2857, 0.4180          // 髋关节控制
    //    };
    //		memcpy(LQR_K, fixed_LQR_K, sizeof(fixed_LQR_K));
    //
    float motion_gain = chassis->landing_guard.gain;
    chassis->wheel_motor[1].wheel_T =
        (LQR_K[0] * (vmcl->theta - 0.0f) + LQR_K[1] * (vmcl->d_theta - 0.0f) +
         motion_gain * LQR_K[2] * (chassis->x_set - chassis->x_filter) +
         motion_gain * LQR_K[3] * (0.4f * chassis->v_set - chassis->v_filter) +
         LQR_K[4] * (chassis->myPithL - (-0.04f)) + LQR_K[5] * (chassis->myPithGyroL - 0.0f));

    //左侧髋部虚拟力矩
    vmcl->Tp = (LQR_K[6] * (vmcl->theta - 0.0f + chassis->theta_set) + LQR_K[7] * (vmcl->d_theta - 0.0f) +
                motion_gain * LQR_K[8] * (chassis->x_set - chassis->x_filter) +
                motion_gain * LQR_K[9] * (0.4f * chassis->v_set - chassis->v_filter) +
                LQR_K[10] * (chassis->myPithL - (-0.04f)) + LQR_K[11] * (chassis->myPithGyroL - 0.0f));

    vmcl->Tp = vmcl->Tp + chassis->leg_tp; //髋关节输出力矩

    chassis->wheel_motor[1].wheel_T = chassis->wheel_motor[1].wheel_T - chassis->turn_T; //轮毂电机输出力矩

    //	mySaturate(&chassis->wheel_motor[1].wheel_T,-2.0f,2.0f);

    /* ==================== 动作分支：跳跃与普通腿长控制 ==================== */
    if (chassis->jump_flag2 == 1 || chassis->jump_flag2 == 2 || chassis->jump_flag2 == 3 || chassis->jump_flag2 == 4)
    {
        if (chassis->jump_flag2 == 1)
        { //压缩阶段
            vmcl->F0 = mg / arm_cos_f32(vmcl->theta) + PID_Calc(leg, vmcl->L0, 0.08f); //前馈+pd

            if (vmcl->L0 < 0.105f)
            {
                jump_time2++;
            }

            // 异常计数：用于架空处理跳跃问题
            jump_error_time_L++;

            if ((jump_time2 >= 10 && jump_time >= 10) || (jump_error_time_L > JUMP_TIMEOUT_THRESHOLD_L) ||
                (jump_error_time_R > JUMP_TIMEOUT_THRESHOLD_L))
            {
                jump_time2 = 0;
                jump_time = 0;
                jump_error_time_R = 0; //重置错误时间
                jump_error_time_L = 0;
                chassis->jump_flag2 = 2;
                chassis->jump_flag = 2; //压缩完毕进入上升加速阶段
            }
        }
        else if (chassis->jump_flag2 == 2)
        { //上升加速阶段
            vmcl->F0 = mg / arm_cos_f32(vmcl->theta) + PID_Calc(leg, vmcl->L0, 0.40f); //前馈+pd

            /* --- 【关键】加入向前跳的前倾补偿 --- */
            if (chassis->v_set > 0.1f) // 只有当摇杆给向前的指令时才补偿
            {
                // 假设负数是机身后仰。如果实测是前倾，请将 -= 改为 +=
                vmcl->Tp -= JUMP_PITCH_BACK_FORCE_L;
            }
            else if (chassis->v_set < -0.1f)
            {
                // 假设负数是机身后仰。如果实测是前倾，请将 -= 改为 +=
                vmcl->Tp += JUMP_PITCH_BACK_FORCE_L;
            }

            if (vmcl->L0 > 0.18f)
            {
                jump_time2++;
            }
            if (jump_time2 >= 2 && jump_time >= 2)
            {
                jump_time2 = 0;
                jump_time = 0;
                chassis->jump_flag2 = 3;
                chassis->jump_flag = 3; //上升完毕进入缩腿阶段
            }
        }
        else if (chassis->jump_flag2 == 3)
        { //缩腿阶段  要退出后才判断落地足部才有扭矩
            vmcl->F0 = PID_Calc(leg, vmcl->L0, 0.10f); //pd
            chassis->theta_set = 0.0f;
            if (vmcl->L0 < 0.17f)
            {
                jump_time2++;
            }
            if (jump_time2 >= 3 && jump_time >= 3)
            {
                jump_time2 = 0;
                jump_time = 0;
                chassis->leg_set = 0.10f;
                chassis->last_leg_set = 0.10f;
                chassis->jump_flag2 = 0;
                chassis->jump_flag = 0;
                chassis->jump_lock = 0; //解锁

                //				// 1. 重置位移和速度估计，防止“积分风暴”
                //				 chassis->x_filter = 0.0f;
                //				 chassis->v_filter = 0.0f;
                //				 chassis->x_set = 0.0f;    // 落地位置即为新目标点
            }
        }
    }
    else
    {
        vmcl->F0 = mg / arm_cos_f32(vmcl->theta) + PID_Calc(leg, vmcl->L0, chassis->leg_set); //前馈+pd
        jump_error_time_R = 0; // 确保不跳时错误计数器不工作
        jump_error_time_L = 0;
    }

    /* ==================== 接触估计、离地保护与自起处理 ==================== */
    left_flag = ground_detectionL(vmcl, ins); //左腿支撑力估计与离地标志更新

    if (chassis->recover_flag == 0)
    { //倒地自起不需要检测是否离地
        if ((right_flag == 1 && left_flag == 1 && vmcl->leg_flag == 0 && chassis->jump_flag2 != 1 &&
             chassis->jump_flag != 1 && chassis->jump_flag2 != 2 && chassis->jump_flag != 2 &&
             chassis->jump_flag2 != 4 && chassis->jump_flag != 4) ||
            chassis->jump_flag2 == 3 || chassis->landing_guard.state == LANDING_AIR)
        { //当两腿同时离地并且遥控器没有在控制腿的伸缩时，才认为离地
            //排除跳跃的压缩阶段和跳跃的缩腿阶段
            chassis->wheel_motor[1].wheel_T = 0.0f;
            vmcl->Tp = LQR_K[6] * (vmcl->theta - 0.0f) + LQR_K[7] * (vmcl->d_theta - 0.0f);

            if (chassis->jump_flag2 == 3)
                chassis->x_filter = 0.0f; // 保留跳跃缩腿时的原位置处理
            chassis->x_set = chassis->x_filter; // 不反复清零共享位置

            vmcl->Tp = vmcl->Tp + chassis->leg_tp;
        }
        else
        { //没有离地
            vmcl->leg_flag = 0; //置为0

            if (chassis->jump_flag2 == 0)
            { //不跳跃的时候需要roll轴补偿

                vmcl->F0 = vmcl->F0 - chassis->roll_f0; //roll轴补偿取反然后加上去
            }
        }
    }
    else if (chassis->recover_flag == 1)
    {
        if (chassis->recover_num == 0)
        {
            vmcl->Tp = 0.0f;
            vmcl->F0 = 0.0f;
        }
        else
        {
            if (chassis->recover_timer < 312)
            {
                // 等待阶段：完全停止所有电机
                vmcl->Tp = 0.0f;
                vmcl->F0 = 0.0f;
                chassis->wheel_motor[1].wheel_T = 0.0f;
            }
            else
            {
                // 步骤3：当腿长接近0.08m时，退出恢复模式，让LQR接管
                /* 当前阈值0.85f按实机设置保留；与旧注释不一致处已登记，待核对。 */
                if (vmcl->L0 < 0.85f && chassis->recover_timer < 1600)
                {
                    // 等待阶段：完全停止所有电机
                    vmcl->Tp = 0.0f;
                    vmcl->F0 = 0.0f;
                    chassis->wheel_motor[1].wheel_T = 0.0f;
                }
                else if (chassis->recover_timer > 1800) //恢复LQR自起
                {
                    // 重置一些状态
                    chassis->x_filter = 0.0f;
                    chassis->v_filter = 0.0f;
                    chassis->x_set = chassis->x_filter;
                }
                else
                {
                    // 步骤2：确认倒地，开始缓慢缩腿
                    // 缓慢缩腿：每3ms缩0.0002m，大约1.5秒从0.20m缩到0.08m
                    float target_leg = 0.20f - (chassis->recover_timer - 312) * 0.0002f;
                    if (target_leg < 0.08f)
                        target_leg = 0.08f;

                    // 使用PID缩腿
                    vmcl->F0 = PID_Calc(leg, vmcl->L0, target_leg);

                    // 保持髋关节中性
                    vmcl->Tp = 0.0f;

                    // 轮子保持不动
                    chassis->wheel_motor[1].wheel_T = 0.0f;
                }
            }
        }
    }

    mySaturate(&vmcl->F0, -100.0f, 100.0f); //限幅

    /* ==================== 虚拟力到关节力矩映射 ==================== */
    VMC_calc_2(vmcl); //计算期望的关节输出力矩

    if (chassis->jump_flag2 == 1 || chassis->jump_flag2 == 2 || chassis->jump_flag2 == 3 ||
        chassis->jump_end_timer != 0)
    { //跳跃的时候需要更大扭矩
        mySaturate(&vmcl->torque_set[1], -6.0f, 6.0f);
        mySaturate(&vmcl->torque_set[0], -6.0f, 6.0f);

        // 2. 轮毂电机 (临时加大到 3.0，请确保硬件支持)
        mySaturate(&chassis->wheel_motor[1].wheel_T, -3.0f, 3.0f);
    }
    else
    { //不跳跃的时候最大为额定扭矩
        mySaturate(&vmcl->torque_set[1], -3.0f, 3.0f);
        mySaturate(&vmcl->torque_set[0], -3.0f, 3.0f);

        mySaturate(&chassis->wheel_motor[1].wheel_T, -2.0f, 2.0f);
    }
}
