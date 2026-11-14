/**
 * @file    power_manager.c
 * @brief   底盘功率模型 + 统一比例限幅 + 舵轮预算拆分
 * @details 算法与实测参数来自 304 战队 PowerManager（MIT），针对半舵底盘做了适配：
 *          - 电机数量运行期化（2 只驱动 3508 + 2 只转向 6020）；
 *          - 限幅用"统一比例"，保证左右轮电流比不变，避免差速打滑；
 *          - 转向功率单独估算并从总预算中扣除。
 */

#include "power_manager.h"

#include <math.h>
#include <stddef.h>

/* ============================== 模型初始化 ============================== */

void PowerMotorModelInit(PowerMotorModel_s *m,
                         float k0, float k1, float k2, float k3, float k4, float k5,
                         float conv)
{
    if (m == NULL)
        return;

    m->k0 = k0;
    m->k1 = k1;
    m->k2 = k2;
    m->k3 = k3;
    m->k4 = k4;
    m->k5 = k5;
    m->current_conversion = (conv > 1e-6f) ? conv : PM_CURRENT_CONVERSION;
}

void PowerMotorModelInitM3508(PowerMotorModel_s *m)
{
    PowerMotorModelInit(m,
                        PM_M3508_K0, PM_M3508_K1, PM_M3508_K2,
                        PM_M3508_K3, PM_M3508_K4, PM_M3508_K5,
                        PM_CURRENT_CONVERSION);
}

void PowerMotorModelInitGm6020(PowerMotorModel_s *m)
{
    PowerMotorModelInit(m,
                        PM_GM6020_K0, PM_GM6020_K1, PM_GM6020_K2,
                        PM_GM6020_K3, PM_GM6020_K4, PM_GM6020_K5,
                        PM_CURRENT_CONVERSION);
}

/* ============================== 功率预测 ============================== */

float PowerMotorPredictPower(const PowerMotorModel_s *m, float current_raw, float speed_rpm)
{
    float i, n, ai, an, p;

    if (m == NULL)
        return 0.0f;

    i = current_raw / m->current_conversion;
    n = speed_rpm;

    ai = fabsf(i);
    an = fabsf(n);

    /* 线性项与平方项取绝对值，机械项 I*N 保留符号：
     * 驱动时为正（耗电），制动时为负（回馈/少耗电）。 */
    p = m->k0 +
        m->k1 * ai +
        m->k2 * an +
        m->k3 * (i * n) +
        m->k4 * i * i +
        m->k5 * n * n;

    return p;
}

/* ============================== 统一比例限幅 ============================== */

float PowerCalcUniformScale(const PowerMotorModel_s *const *models,
                            const float *current_raw,
                            const float *speed_rpm,
                            uint8_t count,
                            float budget_w)
{
    float a = 0.0f; /* Σ k4·I² */
    float b = 0.0f; /* Σ (k1·|I| + k3·I·N) */
    float c = 0.0f; /* Σ (k0 + k2·|N| + k5·N²) */
    uint8_t i;

    if (models == NULL || current_raw == NULL || speed_rpm == NULL || count == 0)
        return 1.0f;

    if (budget_w < 0.0f)
        budget_w = 0.0f;

    for (i = 0; i < count; ++i)
    {
        const PowerMotorModel_s *m = models[i];
        float cur, spd, abs_cur, abs_spd, p;

        if (m == NULL)
            continue;

        cur = current_raw[i] / m->current_conversion;
        spd = speed_rpm[i];
        abs_cur = fabsf(cur);
        abs_spd = fabsf(spd);

        p = m->k0 +
            m->k1 * abs_cur +
            m->k2 * abs_spd +
            m->k3 * (cur * spd) +
            m->k4 * cur * cur +
            m->k5 * spd * spd;

        if (p <= 0.0f)
        {
            /* 制动/回馈工况：不占预算，也不把负功率当成"可以多花"。
             * 因为统一缩放会同时减小制动电流，若在这里给 credit，
             * 实际回馈量会小于记账量，导致总功率略微越界。
             * 保守起见按 0 处理：制动时本来就不需要限幅。 */
            continue;
        }

        a += m->k4 * cur * cur;
        b += m->k1 * abs_cur + m->k3 * (cur * spd);
        c += m->k0 + m->k2 * abs_spd + m->k5 * spd * spd;
    }

    /* 全速运行(r=1)也不超预算：不限幅。
     * 注意必须用 a+b+c（完整预测功率），不能只看常数项 c，
     * 否则高速大电流时会被误判成"没超"，限幅直接失效。 */
    if ((a + b + c) <= budget_w)
        return 1.0f;

    /* 连静态损耗都cover不了：直接降到 0 */
    if (a < 1e-9f)
    {
        if (b < 1e-9f)
            return 0.0f;

        {
            float r = (budget_w - c) / b;
            if (r < 0.0f)
                r = 0.0f;
            if (r > 1.0f)
                r = 1.0f;
            return r;
        }
    }

    {
        float disc = b * b - 4.0f * a * (c - budget_w);
        float r;

        if (disc < 0.0f)
            return 0.0f; /* 无实数解：本周期没有可行的电流比例 */

        r = (-b + sqrtf(disc)) / (2.0f * a);

        if (r < 0.0f)
            r = 0.0f;
        else if (r > 1.0f)
            r = 1.0f;

        return r;
    }
}

/* ============================== 预算拆分 ============================== */

float PowerAllocSteerBudget(float total_limit, float steer_power, float steer_rate)
{
    float charged;

    if (total_limit <= 0.0f)
        return 0.0f;

    if (steer_rate <= 0.0f)
        return total_limit;
    else if (steer_rate > 0.8f)
        steer_rate = 0.8f; /* 无论如何给驱动留 20% */

    if (steer_power < 0.0f)
        steer_power = 0.0f;

    /* 实际估算功耗 + 抖动预留 */
    charged = steer_power + PM_STEER_POWER_RESERVE;

    /* 最多只扣 steer_rate 比例的预算：
     * 记录的是"转向用掉的钱"，超出部分由下一拍的模型自行收敛，
     * 这样既不会让转向尖峰把驱动饿死，也不会长期把额度浪费在预留上。 */
    if (charged > total_limit * steer_rate)
        charged = total_limit * steer_rate;

    if (charged > total_limit)
        charged = total_limit;

    return total_limit - charged;
}

float PowerAllocBufferBonus(float buffer_energy, float reserve, float horizon, float max_bonus)
{
    float bonus;

    if (horizon < 1e-3f || buffer_energy <= reserve)
        return 0.0f;

    bonus = (buffer_energy - reserve) / horizon;

    if (bonus < 0.0f)
        bonus = 0.0f;
    else if (bonus > max_bonus)
        bonus = max_bonus;

    return bonus;
}
