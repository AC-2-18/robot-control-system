/**
 * @file    observe_task.c
 * @brief   机体速度与位置观测
 * 输入：左右轮速、腿部运动及机体加速度。
 * 输出：chassis_move.v_filter/x_filter。
 * 调度/协作：每轮延时3ms；等待INS收敛。人为提起状态暂停观测。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

/* ==================== 依赖头文件 ==================== */

#include "observe_task.h"
#include "kalman_filter.h"
#include "cmsis_os.h"

/* ==================== 文件数据与共享引用（保持原声明顺序） ==================== */
KalmanFilter_t vaEstimateKF; // 卡尔曼滤波器结构体

float vaEstimateKF_F[4] = {1.0f, 0.003f, 0.0f, 1.0f}; // 状态转移矩阵，控制周期为0.001s

float vaEstimateKF_P[4] = {1.0f, 0.0f, 0.0f, 1.0f}; // 后验估计协方差初始值

float vaEstimateKF_Q[4] = {1.0f, 0.0f, 0.0f, 1.0f}; // Q矩阵初始值

float vaEstimateKF_R[4] = {200.0f, 0.0f, 0.0f, 200.0f};

float vaEstimateKF_K[4];

const float vaEstimateKF_H[4] = {1.0f, 0.0f, 0.0f, 1.0f}; // 设置矩阵H为常量

extern INS_t INS;
extern chassis_t chassis_move;

extern vmc_leg_t right;
extern vmc_leg_t left;

float vel_acc[2];
uint32_t OBSERVE_TIME = 3; //任务周期是3ms

/** @brief 融合轮速与加速度，输出速度并积分位置。 */

/* ==================== 任务入口 ==================== */
void Observe_task(void)
{
    while (INS.ins_flag == 0)
    { //等待加速度收敛
        osDelay(1);
    }
    static float wr, wl = 0.0f;
    static float vrb, vlb = 0.0f;
    static float aver_v = 0.0f;

    xvEstimateKF_Init(&vaEstimateKF);

    while (1)
    {
        if (chassis_move.landing_guard.state == LANDING_AIR)
        {
            /* 仅由观测任务清理自己的滤波状态；不用重复分配内存。 */
            memset(vaEstimateKF.xhat_data, 0, 2 * sizeof(float));
            memset(vaEstimateKF.xhatminus_data, 0, 2 * sizeof(float));
            memset(vaEstimateKF.FilteredValue, 0, 2 * sizeof(float));
            memcpy(vaEstimateKF.P_data, vaEstimateKF_P, sizeof(vaEstimateKF_P));
            vel_acc[0] = vel_acc[1] = 0.0f;
            chassis_move.v_filter = 0.0f;
            osDelay(OBSERVE_TIME);
            continue;
        }
        wr = -chassis_move.wheel_motor[0].para.vel - INS.Gyro[1] +
             right.d_alpha; //右边驱动轮转子相对大地角速度，这里定义的是顺时针为正
        vrb = wr * 0.0603f + right.L0 * right.d_theta * arm_cos_f32(right.theta) +
              right.d_L0 * arm_sin_f32(right.theta); //机体b系的速度

        wl = -chassis_move.wheel_motor[1].para.vel + INS.Gyro[1] +
             left.d_alpha; //左边驱动轮转子相对大地角速度，这里定义的是顺时针为正
        vlb = wl * 0.0603f + left.L0 * left.d_theta * arm_cos_f32(left.theta) +
              left.d_L0 * arm_sin_f32(left.theta); //机体b系的速度

        aver_v = (vrb - vlb) / 2.0f; //取平均
        xvEstimateKF_Update(&vaEstimateKF, -INS.MotionAccel_b[0], aver_v);

        //原地自转的过程中v_filter和x_filter应该都是为0
        chassis_move.v_filter = vel_acc[0]; //得到卡尔曼滤波后的速度
        chassis_move.x_filter = chassis_move.x_filter + chassis_move.v_filter * ((float)OBSERVE_TIME / 1000.0f);

        //如果想直接用轮子速度，不做融合的话可以这样
        //	chassis_move.v_filter=(chassis_move.wheel_motor[0].para.vel-chassis_move.wheel_motor[1].para.vel)*(-0.0603f)/2.0f;//0.0603是轮子半径，电机反馈的是角速度，乘半径后得到线速度，数学模型中定义的是轮子顺时针为正，所以要乘个负号
        //	chassis_move.x_filter=chassis_move.x_filter+chassis_move.v_filter*((float)OBSERVE_TIME/1000.0f);

        osDelay(OBSERVE_TIME);
    }
}

/* ==================== 滤波器初始化与更新 ==================== */

/** @brief 分配二维卡尔曼滤波器数据并设置初始矩阵。 */
void xvEstimateKF_Init(KalmanFilter_t *EstimateKF)
{
    Kalman_Filter_Init(EstimateKF, 2, 0, 2); // 状态向量2维 没有控制量 测量向量2维

    memcpy(EstimateKF->F_data, vaEstimateKF_F, sizeof(vaEstimateKF_F));
    memcpy(EstimateKF->P_data, vaEstimateKF_P, sizeof(vaEstimateKF_P));
    memcpy(EstimateKF->Q_data, vaEstimateKF_Q, sizeof(vaEstimateKF_Q));
    memcpy(EstimateKF->R_data, vaEstimateKF_R, sizeof(vaEstimateKF_R));
    memcpy(EstimateKF->H_data, vaEstimateKF_H, sizeof(vaEstimateKF_H));
}

/** @brief 输入速度和加速度观测，更新滤波结果。 */
void xvEstimateKF_Update(KalmanFilter_t *EstimateKF, float acc, float vel)
{
    memcpy(EstimateKF->Q_data, vaEstimateKF_Q, sizeof(vaEstimateKF_Q));
    memcpy(EstimateKF->R_data, vaEstimateKF_R, sizeof(vaEstimateKF_R));

    //卡尔曼滤波器测量值更新
    EstimateKF->MeasuredVector[0] = vel; //测量速度
    EstimateKF->MeasuredVector[1] = acc; //测量加速度

    //卡尔曼滤波器更新函数
    Kalman_Filter_Update(EstimateKF);

    // 提取估计值
    for (uint8_t i = 0; i < 2; i++)
    {
        vel_acc[i] = EstimateKF->FilteredValue[i];
    }
}

/* ==================== 辅助函数 ==================== */

/** @brief 按单次最大变化量向目标值逼近。 */
fp32 RAMP_float(fp32 final, fp32 now, fp32 ramp)
{
    fp32 buffer = 0;

    buffer = final - now;

    if (buffer > 0)
    {
        if (buffer > ramp)
        {
            now += ramp;
        }
        else
        {
            now += buffer;
        }
    }
    else
    {
        if (buffer < -ramp)
        {
            now += -ramp;
        }
        else
        {
            now += buffer;
        }
    }

    return now;
}
