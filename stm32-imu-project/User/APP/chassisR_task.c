/**
 * @file    chassisR_task.c
 * @brief   右侧底盘控制
 * 输入：INS姿态、CAN1电机反馈、遥控目标及左腿状态。
 * 输出：右侧关节与轮毂力矩；共享转向、横滚、防劈叉补偿。
 * 调度/协作：名义约3ms；三次CAN发送分别延时1ms。等待INS收敛后初始化。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

/* ==================== 依赖头文件 ==================== */

#include "chassisR_task.h"
#include <math.h>
#include "fdcan.h"
#include "cmsis_os.h"

// 超时阈值：3ms一次循环，166次约500ms

/* ==================== 跳跃参数（沿用当前实机设置） ==================== */
#define JUMP_TIMEOUT_THRESHOLD_R 200
// 前馈力矩：建议先从 0.5f 开始
#define JUMP_PITCH_BACK_FORCE_R 0.05f

/* ==================== 文件数据与共享引用（保持原声明顺序） ==================== */
uint32_t jump_error_time_R = 0; // 强制起跳计时器
extern uint32_t jump_error_time_L;

// clang-format off
float LQR_K_R[12]={      //固定腿高的k

  -3.3259  , -0.2272,   -1.2959,   -1.2122 ,   3.3133,    0.3249,
    2.5219 ,   0.2142 ,   1.8118 ,   1.6073 ,   8.2857 ,   0.4180

};
// clang-format on

//三次多项式拟合系数		对应的a11~a16  a21~a26，十二个参数的拟合系数，三次到0次
// clang-format off
float Poly_Coefficient[12][4]={{-213.6885, 153.3306, -50.978, -0.13318},
{-1.1412, 1.2471, -3.633, 0.056666},
{-82.3054, 49.8361, -10.6676, -0.73082},
{-70.3514, 43.3124, -10.1995, -0.64679},
{-246.3632, 173.9108, -47.6573, 6.1294},
{-13.1949, 10.2265, -3.1718, 0.52012},
{114.4332, -51.7589, 2.8343, 2.599},
{14.4172, -8.5621, 1.6232, 0.13359},
{-154.0047, 107.3901, -28.8305, 3.5029},
{-128.9122, 90.0203, -24.2995, 3.035},
{577.6103, -351.5575, 75.9638, 4.2419},
{46.4618, -29.0229, 6.5446, 0.061617}
};
// clang-format on

vmc_leg_t right;

extern INS_t INS;
extern vmc_leg_t left;

chassis_t chassis_move;
float jump_time;
extern float jump_time2;

PidTypeDef LegR_Pid; //右腿的腿长pd

PidTypeDef Tp_Pid; //防劈叉补偿pd
PidTypeDef Turn_Pid; //转向pd
PidTypeDef Roll_Pid; //横滚角补偿pd

uint32_t CHASSR_TIME = 1;

/** @brief 右腿任务入口：等待INS、初始化、反馈更新、控制计算及CAN1发送。 */

/* ==================== 任务入口 ==================== */
void ChassisR_task(void)
{
    while (INS.ins_flag == 0)
    { //等待加速度收敛
        osDelay(1);
    }

    ChassisR_init(&chassis_move, &right, &LegR_Pid); //初始化右边两个关节电机和右边轮毂电机的id和控制模式、初始化腿部
    Pensation_init(&Roll_Pid, &Tp_Pid, &Turn_Pid); //补偿pid初始化

    while (1)
    {
        chassisR_feedback_update(&chassis_move, &right, &INS); //更新数据

        chassisR_control_loop(&chassis_move, &right, &INS, LQR_K_R, &LegR_Pid); //控制计算

        if (chassis_move.start_flag == 1)
        {
            mit_ctrl(&hfdcan1, 0x08, 0.0f, 0.0f, 0.0f, 0.0f, right.torque_set[1]); //right.torque_set[1]
            osDelay(CHASSR_TIME);
            mit_ctrl(&hfdcan1, 0x06, 0.0f, 0.0f, 0.0f, 0.0f, right.torque_set[0]); //right.torque_set[0]
            osDelay(CHASSR_TIME);
            mit_ctrl2(&hfdcan1, 0x01, 0.0f, 0.0f, 0.0f, 0.0f, chassis_move.wheel_motor[0].wheel_T); //右边轮毂电机
            osDelay(CHASSR_TIME);
        }
        else if (chassis_move.start_flag == 0)
        {
            mit_ctrl(&hfdcan1, 0x08, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f); //right.torque_set[1]
            osDelay(CHASSR_TIME);
            mit_ctrl(&hfdcan1, 0x06, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f); //right.torque_set[0]
            osDelay(CHASSR_TIME);
            mit_ctrl2(&hfdcan1, 0x01, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f); //右边轮毂电机
            osDelay(CHASSR_TIME);
        }
    }
}

/* ==================== 初始化 ==================== */

/** @brief 配置右侧电机ID、腿部几何和腿长PID，并发送电机使能命令。 */
void ChassisR_init(chassis_t *chassis, vmc_leg_t *vmc, PidTypeDef *legr)
{
    const static float legr_pid[3] = {LEG_PID_KP, LEG_PID_KI, LEG_PID_KD};

    joint_motor_init(&chassis->joint_motor[0], 6, MIT_MODE); //发送id为6
    joint_motor_init(&chassis->joint_motor[1], 8, MIT_MODE); //发送id为8

    wheel_motor_init(&chassis->wheel_motor[0], 1, MIT_MODE); //发送id为1

    VMC_init(vmc); //给杆长赋值

    PID_init(legr, PID_POSITION, legr_pid, LEG_PID_MAX_OUT, LEG_PID_MAX_IOUT); //腿长pid

    for (int j = 0; j < 10; j++)
    {
        enable_motor_mode(&hfdcan1, chassis->joint_motor[1].para.id, chassis->joint_motor[1].mode);
        osDelay(1);
    }
    for (int j = 0; j < 10; j++)
    {
        enable_motor_mode(&hfdcan1, chassis->joint_motor[0].para.id, chassis->joint_motor[0].mode);
        osDelay(1);
    }

    for (int j = 0; j < 10; j++)
    {
        enable_motor_mode(&hfdcan1, chassis->wheel_motor[0].para.id, chassis->wheel_motor[0].mode); //右边轮毂电机
        osDelay(1);
    }

    chassis->jump_end_timer = 0; //跳跃结束时间
    chassis->jump_lock = 0;
    chassis->roll_auto = 0.0f; //清零跳跃锁
}

/** @brief 初始化横滚、腿间角度和偏航补偿PID参数。 */
void Pensation_init(PidTypeDef *roll, PidTypeDef *Tp, PidTypeDef *turn)
{ //补偿pid初始化：横滚角补偿、防劈叉补偿、偏航角补偿
    const static float roll_pid[3] = {ROLL_PID_KP, ROLL_PID_KI, ROLL_PID_KD};
    const static float tp_pid[3] = {TP_PID_KP, TP_PID_KI, TP_PID_KD};
    const static float turn_pid[3] = {TURN_PID_KP, TURN_PID_KI, TURN_PID_KD};

    PID_init(roll, PID_POSITION, roll_pid, ROLL_PID_MAX_OUT, ROLL_PID_MAX_IOUT);
    PID_init(Tp, PID_POSITION, tp_pid, TP_PID_MAX_OUT, TP_PID_MAX_IOUT);
    PID_init(turn, PID_POSITION, turn_pid, TURN_PID_MAX_OUT, TURN_PID_MAX_IOUT);
}

/* ==================== 反馈更新 ==================== */

/** @brief 更新右腿关节角及机体反馈，维护共享姿态与自起状态。 */
void chassisR_feedback_update(chassis_t *chassis, vmc_leg_t *vmc, INS_t *ins)
{
    vmc->phi1 = pi / 2.0f + chassis->joint_motor[0].para.pos;
    vmc->phi4 = pi / 2.0f + chassis->joint_motor[1].para.pos;

    chassis->myPithR = ins->Pitch;
    chassis->myPithGyroR = ins->Gyro[1];

    chassis->total_yaw = ins->YawTotalAngle;
    chassis->roll = ins->Roll;
    chassis->theta_err = 0.0f - (vmc->theta + left.theta);

    if (ins->Pitch < (3.1415926f / 6.0f) && ins->Pitch > (-3.1415926f / 6.0f))
    { //根据pitch角度判断倒地自起是否完成
        if (chassis->jump_lock == 0)
            chassis->recover_flag = 0;
        if (chassis->start_flag == 1)
        {
            chassis->recover_num++; //增加次数,暂时只用于判断首次分0和非0
            if (chassis->recover_num > 10)
                chassis->recover_num = 10;
        }
    }
}

uint8_t right_flag = 0;
extern uint8_t left_flag;
float mg = 21.0f;
//float mg=18.0f;

/* ==================== 控制计算 ==================== */

/** @brief 计算右侧力矩及共享补偿；执行跳跃、自起和落地恢复处理。 */
void chassisR_control_loop(chassis_t *chassis, vmc_leg_t *vmcr, INS_t *ins, float *LQR_K, PidTypeDef *leg)
{

    /* ==================== 1. 腿部状态解算 ==================== */
    VMC_calc_1_right(vmcr, ins,
                     ((float)CHASSR_TIME) * 3.0f /
                         1000.0f); //计算theta和d_theta给lqr用，同时也计算右腿长L0,该任务控制周期是3*0.001秒
    //固定高度调试K
    for (int i = 0; i < 12; i++)
    {
        LQR_K[i] = LQR_K_calc(&Poly_Coefficient[i][0], vmcr->L0);
    }
    //		float fixed_LQR_K[12] = {
    //        -3.3259, -0.2272, -1.2959, -1.2122, 3.3133, 0.3249,     // 轮子控制
    //        2.5219, 0.2142, 1.8118, 1.6073, 8.2857, 0.4180          // 髋关节控制
    //    };memcpy(LQR_K, fixed_LQR_K, sizeof(fixed_LQR_K));
    //
    /* 上一控制周期的左右离地结果；右侧统一推进，避免双侧重复计时。 */

    /* ==================== 2. 人为提起与落地恢复 ==================== */
    uint8_t guard_enabled =
        chassis->start_flag && !chassis->recover_flag && !chassis->jump_flag && !chassis->jump_flag2;
    uint8_t stable = fabsf(ins->Gyro[2]) < LANDING_MAX_YAW_RATE && fabsf(ins->Pitch) < LANDING_MAX_TILT &&
                     fabsf(ins->Roll) < LANDING_MAX_TILT;
    uint8_t both_air = right_flag && left_flag && !vmcr->leg_flag && !left.leg_flag;
    LandingGuard_Update(&chassis->landing_guard, HAL_GetTick(), guard_enabled, both_air, !right_flag && !left_flag,
                        stable);
    if (chassis->landing_guard.state != LANDING_NORMAL)
    {
        /* 放下时以当前位置和朝向为新目标，不追赶提起前的误差。 */
        chassis->x_set = chassis->x_filter;
        chassis->turn_set = ins->YawTotalAngle;
        chassis->v_set = 0.0f;
        chassis->roll_set = 0.0f;
        chassis->roll_auto = 0.0f;
    }
    float motion_gain = chassis->landing_guard.gain;
    //chassis->turn_T=PID_Calc(&Turn_Pid, chassis->total_yaw, chassis->turn_set);//yaw轴pid计算

    /* ==================== 3. 共享转向与姿态补偿 ==================== */
    chassis->turn_T = motion_gain * (Turn_Pid.Kp * (chassis->turn_set - chassis->total_yaw) -
                                     Turn_Pid.Kd * ins->Gyro[2]); //这样计算更稳一点

    mySaturate(&chassis->turn_T, -Turn_Pid.max_out, Turn_Pid.max_out);

    // 耦合运动：自动侧倾补偿（离心力平衡）
    // 实际转向角速度取自陀螺仪，比指令估算更接近物理真值
    float yaw_rate = ins->Gyro[2];
    if (yaw_rate > 5.0f)
        yaw_rate = 5.0f;
    if (yaw_rate < -5.0f)
        yaw_rate = -5.0f;
    float auto_roll = AUTO_ROLL_DIR * atanf(chassis->v_filter * yaw_rate / 9.81f) * AUTO_ROLL_GAIN;
    if (auto_roll > MAX_AUTO_ROLL)
        auto_roll = MAX_AUTO_ROLL;
    if (auto_roll < -MAX_AUTO_ROLL)
        auto_roll = -MAX_AUTO_ROLL;
    chassis->roll_auto = chassis->roll_auto * 0.9f + auto_roll * 0.1f; // 一阶低通滤波

    if (chassis->landing_guard.state != LANDING_NORMAL)
        chassis->roll_auto = 0.0f;
    chassis->roll_f0 =
        Roll_Pid.Kp * (chassis->roll_set + chassis->roll_auto - chassis->roll) - Roll_Pid.Kd * ins->Gyro[0];

    mySaturate(&chassis->roll_f0, -Roll_Pid.max_out, Roll_Pid.max_out);

    chassis->leg_tp = PID_Calc(&Tp_Pid, chassis->theta_err, 0.0f); //防劈叉pid计算

    /* ==================== 4. 轮毂与髋部LQR输出 ==================== */
    chassis->wheel_motor[0].wheel_T =
        (LQR_K[0] * (vmcr->theta - 0.0f) + LQR_K[1] * (vmcr->d_theta - 0.0f) +
         motion_gain * LQR_K[2] * (chassis->x_filter - chassis->x_set) +
         motion_gain * LQR_K[3] * (chassis->v_filter - 0.4f * chassis->v_set) +
         LQR_K[4] * (chassis->myPithR - 0.04f - chassis->phi_set) + LQR_K[5] * (chassis->myPithGyroR - 0.0f));

    //右边髋关节输出力矩
    vmcr->Tp = (LQR_K[6] * (vmcr->theta - 0.0f) + LQR_K[7] * (vmcr->d_theta - 0.0f) +
                motion_gain * LQR_K[8] * (chassis->x_filter - chassis->x_set) +
                motion_gain * LQR_K[9] * (chassis->v_filter - 0.4f * chassis->v_set) +
                LQR_K[10] * (chassis->myPithR - 0.04f - chassis->phi_set) + LQR_K[11] * (chassis->myPithGyroR - 0.0f));

    vmcr->Tp = vmcr->Tp + chassis->leg_tp; //髋关节输出力矩

    chassis->wheel_motor[0].wheel_T = chassis->wheel_motor[0].wheel_T - chassis->turn_T; //轮毂电机输出力矩

    //	mySaturate(&chassis->wheel_motor[0].wheel_T,-2.0f,2.0f);

    /* ==================== 动作分支：跳跃与普通腿长控制 ==================== */
    if (chassis->jump_flag == 1 || chassis->jump_flag == 2 || chassis->jump_flag == 3 || chassis->jump_flag == 4)
    {
        if (chassis->jump_flag == 1)
        { //压缩阶段
            vmcr->F0 = mg / arm_cos_f32(vmcr->theta) + PID_Calc(leg, vmcr->L0, 0.08f); //前馈+pd

            // 正常计数：如果腿长确实压缩到了 0.10m 以下
            if (vmcr->L0 < 0.105f)
            {
                jump_time++;
            }

            // 异常计数：用于架空处理跳跃问题          后续 需要计算时间
            jump_error_time_R++;

            if ((jump_time >= 10 && jump_time2 >= 10) || (jump_error_time_R > JUMP_TIMEOUT_THRESHOLD_R) ||
                (jump_error_time_L > JUMP_TIMEOUT_THRESHOLD_R))
            {
                jump_time = 0;
                jump_time2 = 0;
                jump_error_time_R = 0; //重置错误时间
                jump_error_time_L = 0;
                chassis->jump_flag = 2; //压缩完毕进入上升加速阶段
                chassis->jump_flag2 = 2; //压缩完毕进入上升加速阶段
            }
        }
        else if (chassis->jump_flag == 2)
        { //上升加速阶段
            vmcr->F0 = mg / arm_cos_f32(vmcr->theta) + PID_Calc(leg, vmcr->L0, 0.40f); //前馈+pd

            /* --- 【关键】加入向前跳的前倾补偿 --- */
            if (chassis->v_set > 0.1f) // 只有当摇杆给向前的指令时才补偿
            {
                // 假设负数是机身后仰。如果实测是前倾，请将 -= 改为 +=
                vmcr->Tp -= JUMP_PITCH_BACK_FORCE_R;
            }
            else if (chassis->v_set < -0.1f)
            {
                // 假设负数是机身后仰。如果实测是前倾，请将 -= 改为 +=
                vmcr->Tp += JUMP_PITCH_BACK_FORCE_R;
            }

            if (vmcr->L0 > 0.18f)
            {
                jump_time++;
            }
            if (jump_time >= 2 && jump_time2 >= 2)
            {
                jump_time = 0;
                jump_time2 = 0;
                chassis->jump_flag = 3; //上升完毕进入缩腿阶段
                chassis->jump_flag2 = 3;
            }
        }
        else if (chassis->jump_flag == 3)
        { //缩腿阶段
            vmcr->F0 = PID_Calc(leg, vmcr->L0, 0.10f); //pd
            chassis->theta_set = 0.0f;
            if (vmcr->L0 < 0.17f)
            {
                jump_time++;
            }
            if (jump_time >= 3 && jump_time2 >= 3)
            {
                jump_time = 0;
                jump_time2 = 0;
                chassis->leg_set = 0.10f;
                chassis->last_leg_set = 0.10f;
                chassis->jump_flag = 0;
                chassis->jump_flag2 = 0;

                chassis->jump_lock = 0; //解锁

                // 启动扭矩衰减计时器：200次×3ms=600ms单边就行
                chassis->jump_end_timer = 200;

                //		// 1. 重置位移和速度估计，防止“积分风暴”
                //       chassis->x_filter = 0.0f;
                //       chassis->v_filter = 0.0f;
                //       chassis->x_set = 0.0f;    // 落地位置即为新目标点
            }
        }
    }
    else
    {
        vmcr->F0 = mg / arm_cos_f32(vmcr->theta) + PID_Calc(leg, vmcr->L0, chassis->leg_set); //前馈+pd
        jump_error_time_R = 0; // 确保不跳时错误计数器不工作
        jump_error_time_L = 0;
    }

    /* ==================== 接触估计、离地保护与自起处理 ==================== */
    right_flag = ground_detectionR(vmcr, ins); //右腿离地检测

    if (chassis->recover_flag == 0)
    { //倒地自起不需要检测是否离地
        if ((right_flag == 1 && left_flag == 1 && vmcr->leg_flag == 0 && chassis->jump_flag != 1 &&
             chassis->jump_flag2 != 1 && chassis->jump_flag != 2 && chassis->jump_flag2 != 2) ||
            chassis->jump_flag == 3 || chassis->landing_guard.state == LANDING_AIR)
        { //当两腿同时离地并且遥控器没有在控制腿的伸缩时，才认为离地
            //排除跳跃的压缩阶段、上升阶段、跳跃的缩腿阶段
            chassis->wheel_motor[0].wheel_T = 0.0f;
            vmcr->Tp = LQR_K[6] * (vmcr->theta - 0.0f) + LQR_K[7] * (vmcr->d_theta - 0.0f);

            if (chassis->jump_flag == 3)
                chassis->x_filter = 0.0f; // 保留跳跃缩腿时的原位置处理
            chassis->x_set = chassis->x_filter; // 保持当前位置，不与观测器争抢清零
            vmcr->Tp = vmcr->Tp + chassis->leg_tp;
        }
        else
        { //没有离地
            vmcr->leg_flag = 0; //置为0

            if (chassis->jump_flag == 0)
            { //不跳跃的时候需要roll轴补偿
                vmcr->F0 = vmcr->F0 + chassis->roll_f0; //roll轴补偿取反然后加上去
            }
        }
    }
    else if (chassis->recover_flag == 1)
    {
        if (chassis->recover_num == 0)
        {
            vmcr->Tp = 0.0f;
            vmcr->F0 = 0.0f;
        }
        else
        {
            // 步骤1：停止所有控制，等待确认倒地
            if (chassis->start_flag == 1)
            {
                chassis->recover_timer++; /*recover_timer仅在此处递增，左侧不再重复*/ //防止上电未启动就加
            }
            else if (chassis->recover_timer > 2000)
                chassis->recover_timer = 2000;
            if (chassis->recover_timer < 312)
            { // 大约1秒等待
                // 等待阶段：完全停止所有电机
                vmcr->Tp = 0.0f;
                vmcr->F0 = 0.0f;
                chassis->wheel_motor[0].wheel_T = 0.0f;
            }
            else
            {

                // 步骤3：当腿长接近0.08m时，退出恢复模式，让LQR接管
                /* 当前阈值0.85f按实机设置保留；与旧注释不一致处已登记，待核对。 */
                if (vmcr->L0 < 0.85f && chassis->recover_timer < 1600)
                {
                    // 等待阶段：完全停止所有电机
                    vmcr->Tp = 0.0f;
                    vmcr->F0 = 0.0f;
                    chassis->wheel_motor[0].wheel_T = 0.0f;
                }
                else if (chassis->recover_timer > 1800)
                { //恢复LQR自起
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
                    vmcr->F0 = PID_Calc(leg, vmcr->L0, target_leg);

                    // 保持髋关节中性
                    vmcr->Tp = 0.0f;

                    // 轮子保持不动
                    chassis->wheel_motor[0].wheel_T = 0.0f;
                }
            }
        }
    }

    mySaturate(&vmcr->F0, -100.0f, 100.0f); //限幅

    /* ==================== 虚拟力到关节力矩映射 ==================== */
    VMC_calc_2(vmcr); //计算期望的关节输出力矩

    // 在控制循环中更新计时器
    if (chassis->jump_end_timer > 0)
    {
        chassis->jump_end_timer--;
    }

    if (chassis->jump_flag == 1 || chassis->jump_flag == 2 || chassis->jump_flag == 3 || chassis->jump_end_timer != 0)
    { //跳跃的时候需要更大扭矩
        mySaturate(&vmcr->torque_set[1], -6.0f, 6.0f);
        mySaturate(&vmcr->torque_set[0], -6.0f, 6.0f);

        // 2. 轮毂电机 (临时加大到 3.0，请确保硬件支持)
        mySaturate(&chassis->wheel_motor[0].wheel_T, -3.0f, 3.0f);
    }
    else
    { //不跳跃的时候最大为额定扭矩
        mySaturate(&vmcr->torque_set[1], -3.0f, 3.0f);
        mySaturate(&vmcr->torque_set[0], -3.0f, 3.0f);

        mySaturate(&chassis->wheel_motor[0].wheel_T, -2.0f, 2.0f);
    }
}

/* ==================== 辅助函数 ==================== */

/** @brief 将输入值限制在指定上下界内。 */
void mySaturate(float *in, float min, float max)
{
    if (*in < min)
    {
        *in = min;
    }
    else if (*in > max)
    {
        *in = max;
    }
}
