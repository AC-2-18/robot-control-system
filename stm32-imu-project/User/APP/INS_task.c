/**
 * @file    INS_task.c
 * @brief   IMU读取与姿态解算
 * 输入：BMI088加速度及角速度。
 * 输出：INS姿态、累计偏航和去重力运动加速度。
 * 调度/协作：每轮延时1ms；Mahony使用DWT测得的dt。约3000轮后置ins_flag。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

/* ==================== 依赖头文件 ==================== */

#include "ins_task.h"
#include "controller.h"
#include "QuaternionEKF.h"
#include "bsp_PWM.h"
#include "mahony_filter.h"

#ifndef PI
#define PI 3.14159265354f
#endif

/* ==================== 文件数据与共享引用（保持原声明顺序） ==================== */
INS_t INS;

struct MAHONY_FILTER_t mahony;
Axis3f Gyro, Accel;
float gravity[3] = {0, 0, 9.81f};

uint32_t INS_DWT_Count = 0;
float ins_dt = 0.0f;
float ins_time;
int stop_time;

/* ==================== 初始化 ==================== */

/** @brief 设置Mahony参数与运动加速度低通参数。 */
void INS_Init(void)
{
    mahony_init(&mahony, 1.0f, 0.0f, 0.001f); //在turn中出现0.001的零漂，
    INS.AccelLPF = 0.0089f;
}

/** @brief 持续读取IMU并更新姿态、运动加速度和收敛标志。 */

/* ==================== 任务入口 ==================== */
void INS_task(void)
{
    INS_Init();

    while (1)
    {
        ins_dt = DWT_GetDeltaT(&INS_DWT_Count);

        mahony.dt = ins_dt;

        /* ==================== IMU采样与安装方向转换 ==================== */
        BMI088_Read(&BMI088);

        INS.Accel[X] = -BMI088.Accel[X]; //imu180°旋转取负
        INS.Accel[Y] = -BMI088.Accel[Y];
        INS.Accel[Z] = BMI088.Accel[Z];
        Accel.x = -BMI088.Accel[0];
        Accel.y = -BMI088.Accel[1];
        Accel.z = BMI088.Accel[2];
        INS.Gyro[X] = -BMI088.Gyro[X];
        INS.Gyro[Y] = -BMI088.Gyro[Y];
        INS.Gyro[Z] = BMI088.Gyro[Z];
        Gyro.x = -BMI088.Gyro[0];
        Gyro.y = -BMI088.Gyro[1];
        Gyro.z = BMI088.Gyro[2];

        /* ==================== Mahony姿态更新 ==================== */
        mahony_input(&mahony, Gyro, Accel);
        mahony_update(&mahony);
        mahony_output(&mahony);
        RotationMatrix_update(&mahony);

        INS.q[0] = mahony.q0;
        INS.q[1] = mahony.q1;
        INS.q[2] = mahony.q2;
        INS.q[3] = mahony.q3;

        // 将重力从导航坐标系n转换到机体系b,随后根据加速度计数据计算运动加速度

        /* ==================== 去重力与运动加速度滤波 ==================== */
        float gravity_b[3];
        EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
        for (uint8_t i = 0; i < 3; i++) // 同样过一个低通滤波
        {
            INS.MotionAccel_b[i] = (INS.Accel[i] - gravity_b[i]) * ins_dt / (INS.AccelLPF + ins_dt) +
                                   INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + ins_dt);
            //			INS.MotionAccel_b[i] = (INS.Accel[i] ) * dt / (INS.AccelLPF + dt)
            //														+ INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dt);
        }
        BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q); // 转换回导航系n

        //死区处理
        if (fabsf(INS.MotionAccel_n[0]) < 0.02f)
        {
            INS.MotionAccel_n[0] = 0.0f; //x轴
        }
        if (fabsf(INS.MotionAccel_n[1]) < 0.02f)
        {
            INS.MotionAccel_n[1] = 0.0f; //y轴
        }
        if (fabsf(INS.MotionAccel_n[2]) < 0.04f)
        {
            INS.MotionAccel_n[2] = 0.0f; //z轴
            stop_time++;
        }
        //		if(stop_time>10)
        //		{//静止10ms
        //		  stop_time=0;
        //			INS.v_n=0.0f;
        //		}

        /* ==================== 收敛等待、姿态输出与累计偏航 ==================== */
        if (ins_time > 3000.0f)
        {
            INS.v_n = INS.v_n + INS.MotionAccel_n[1] * 0.001f;
            INS.x_n = INS.x_n + INS.v_n * 0.001f;
            INS.ins_flag = 1; //四元数基本收敛，加速度也基本收敛，可以开始底盘任务
            // 获取最终数据
            INS.Roll = mahony.roll;
            INS.Pitch = mahony.pitch;
            INS.Yaw = mahony.yaw;

            //INS.YawTotalAngle=INS.YawTotalAngle+INS.Gyro[2]*0.001f;

            if (INS.Yaw - INS.YawAngleLast > PI)
            {
                INS.YawRoundCount--;
            }
            else if (INS.Yaw - INS.YawAngleLast < -PI)
            {
                INS.YawRoundCount++;
            }
            INS.YawTotalAngle = 2.0f * PI * INS.YawRoundCount + INS.Yaw;
            INS.YawAngleLast = INS.Yaw;
        }
        else
        {
            ins_time++;
        }

        osDelay(1);
    }
}

/**
 * @brief          Transform 3dvector from BodyFrame to EarthFrame
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */

/* ==================== 坐标变换 ==================== */

/** @brief 使用四元数将三维向量从机体系转换到地球系。 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] + (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] + (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to BodyFrame
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */

/** @brief 使用四元数将三维向量从地球系转换到机体系。 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] + (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] + (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}
