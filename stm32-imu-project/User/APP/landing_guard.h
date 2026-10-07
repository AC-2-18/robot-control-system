/**
 * @file    landing_guard.h
 * @brief   人为提起与落地恢复状态机
 * 输入：双腿离地标志、稳定条件及毫秒时间戳。
 * 输出：保护状态与运动控制恢复增益。
 * 调度/协作：仅由右腿控制循环推进；两侧及遥控任务读取共享状态。
 * 阅读约定：区域标题用于定位；参数、代码顺序及历史调试分支保持原样。
 */

#ifndef LANDING_GUARD_H
#define LANDING_GUARD_H

/* ==================== 依赖头文件 ==================== */

#include <stdint.h>

/* 人为提起后的恢复参数；保持俯仰平衡，只延迟运动目标控制。 */

/* ==================== 参数与常量 ==================== */
#define LANDING_WAIT_MS 500U
#define LANDING_RAMP_MS 300U
#define LANDING_MAX_YAW_RATE 0.5f
#define LANDING_MAX_TILT 0.35f

#define LANDING_NORMAL 0U
#define LANDING_AIR 1U
#define LANDING_WAIT 2U
#define LANDING_RAMP 3U

/* ==================== 数据类型（字段布局保持不变） ==================== */
typedef struct
{
    uint8_t state;
    uint32_t since;
    float gain;
} landing_guard_t;

/* 仅右腿任务推进状态；两侧及遥控任务共享结果。计时支持tick回绕。 */

/* ==================== 状态推进接口 ==================== */
/** @brief 按双腿接触估计和稳定条件推进提起、等待及渐进恢复状态。 */
static __inline void LandingGuard_Update(volatile landing_guard_t *guard, uint32_t now, uint8_t enabled,
                                         uint8_t both_air, uint8_t both_ground, uint8_t stable)
{
    if (!enabled)
    {
        guard->gain = 1.0f;
        guard->state = LANDING_NORMAL;
        guard->since = now;
        return;
    }
    if (guard->state == LANDING_NORMAL)
    {
        guard->gain = 1.0f;
        if (!both_air)
            return;
        guard->gain = 0.0f;
        guard->state = LANDING_AIR;
    }
    if (!both_ground)
    {
        guard->gain = 0.0f;
        guard->since = now;
        guard->state = LANDING_AIR;
        return;
    }
    if (!stable)
    {
        /* 已着地仍保持俯仰平衡；姿态未稳定则重新等待，不启用运动目标。 */
        guard->gain = 0.0f;
        guard->since = now;
        guard->state = LANDING_WAIT;
        return;
    }
    if (guard->state == LANDING_AIR)
    {
        guard->since = now;
        guard->state = LANDING_WAIT;
    }
    if (guard->state == LANDING_WAIT)
    {
        guard->gain = 0.0f;
        if ((uint32_t)(now - guard->since) < LANDING_WAIT_MS)
            return;
        guard->since = now;
        guard->state = LANDING_RAMP;
    }
    if (guard->state == LANDING_RAMP)
    {
        uint32_t elapsed = (uint32_t)(now - guard->since);
        if (elapsed >= LANDING_RAMP_MS)
        {
            guard->gain = 1.0f;
            guard->state = LANDING_NORMAL;
        }
        else
            guard->gain = (float)elapsed / (float)LANDING_RAMP_MS;
    }
}

#endif
