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

static float DriveBusPower(const PowerMotorModel_s *model, const float *current_raw,
                           const float *speed_rpm, uint8_t count, float scale)
{
    float watts = 0.0f;
    for (uint8_t i = 0; i < count; ++i)
    {
        const float current = truncf(current_raw[i] * scale);
        watts += fmaxf(0.0f, PowerMotorPredictPower(model, current, speed_rpm[i]));
    }
    return watts;
}

float PowerCalcDriveScale(const PowerMotorModel_s *model, const float *current_raw,
                          const float *speed_rpm, uint8_t count, float budget_w)
{
    if (budget_w <= 0.0f)
        return 0.0f;
    if (DriveBusPower(model, current_raw, speed_rpm, count, 1.0f) <= budget_w)
        return 1.0f;
    if (DriveBusPower(model, current_raw, speed_rpm, count, 0.0f) > budget_w)
        return 0.0f;

    /* Keep a known feasible lower bound even when braking power changes sign. */
    float low = 0.0f;
    float high = 1.0f;
    for (uint8_t step = 0; step < 14; ++step)
    {
        const float mid = 0.5f * (low + high);
        if (DriveBusPower(model, current_raw, speed_rpm, count, mid) <= budget_w)
            low = mid;
        else
            high = mid;
    }
    return low;
}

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

/* ====================================================================== */
/*        能量环 + 错误状态机（移植自 ENTERPRIZE RM2024-PowerModule）        */
/* ====================================================================== */

/**
 * @brief 能量环单路 PD 初始化
 * @param set_point 能量目标(J)
 */
static void PowerEnergyPDInit(PowerEnergyPD_s *pd, float set_point, float kp, float kd)
{
    if (pd == NULL)
        return;

    pd->set_point = set_point;
    pd->kp = kp;
    pd->kd = kd;
    pd->err = 0.0f;
    pd->last_err = 0.0f;
    pd->output = 0.0f;
}

/**
 * @brief 能量环单路 PD 迭代（√E 域）
 *
 * @details
 *   为什么开根号：能量与功率是积分关系，直接在 E 域做 P 控制时系统是平方型的，
 *   增益随工作点漂移；换到 √E 域后响应近似线性，同一组 Kp/Kd 在全能量区间都稳。
 *
 *   e(t) = √E_set − √E_feedback
 *   out  = Kp·e + Kd·de/dt
 *   输出为正表示"应该削减的功率(W)"，由调用者做 referee_max_power − out。
 */
static float PowerEnergyPDUpdate(PowerEnergyPD_s *pd, float feedback, float dt)
{
    float e, out;

    if (pd == NULL)
        return 0.0f;

    e = sqrtf(fmaxf(pd->set_point, 0.0f)) - sqrtf(fmaxf(feedback, 0.0f));

    out = pd->kp * e;

    if (pd->kd != 0.0f && dt > 1e-6f)
        out += pd->kd * (e - pd->last_err) / dt;

    pd->last_err = e;
    pd->err = e;

    if (out > PM_ENERGY_MAX_OUT)
        out = PM_ENERGY_MAX_OUT;
    else if (out < -PM_ENERGY_MAX_OUT)
        out = -PM_ENERGY_MAX_OUT;

    pd->output = out;
    return out;
}

void PowerManagerStateInit(PowerManagerState_s *pm)
{
    if (pm == NULL)
        return;

    pm->referee_max_power = PM_CHASSIS_POWER_LIMIT_W;
    pm->buffer_energy = 0.0f;
    pm->measured_power = 0.0f;
    /* 0 = 跟随裁判下发值；上层调用 SetPowerLimit() 才会改成固定/爆发模式 */
    pm->user_max_power = 0.0f;

    pm->base_max_power = PM_CHASSIS_POWER_LIMIT_W;
    pm->full_max_power = PM_CHASSIS_POWER_LIMIT_W;
    pm->max_power = PM_CHASSIS_POWER_LIMIT_W;

    pm->referee_online = 0;
    pm->cap_online = 0;
    pm->error = PM_ERR_REFEREE_DISCONNECT | PM_ERR_CAP_DISCONNECT;

    PowerEnergyPDInit(&pm->energy_base, PM_ENERGY_BASE_SET, PM_ENERGY_KP, PM_ENERGY_KD);
    PowerEnergyPDInit(&pm->energy_full, PM_ENERGY_FULL_SET, PM_ENERGY_KP, PM_ENERGY_KD);
}

void PowerManagerStateSetUserLimit(PowerManagerState_s *pm, float power_w)
{
    if (pm == NULL)
        return;

    if (power_w < 0.0f)
        power_w = 0.0f;

    pm->user_max_power = power_w;
}

void PowerManagerStateUpdate(PowerManagerState_s *pm, uint8_t referee_online, float referee_limit,
                             float buffer_j, float measured_w, uint8_t cap_online, float dt)
{
    float min_max, base, full, p;

    if (pm == NULL)
        return;

    pm->referee_online = referee_online ? 1U : 0U;
    pm->cap_online = cap_online ? 1U : 0U;

    /* 裁判上限只在有效时刷新；断连时保留最后一次有效值（比直接用 0 安全） */
    if (pm->referee_online && referee_limit > 1.0f)
        pm->referee_max_power = referee_limit;

    pm->buffer_energy = buffer_j;
    pm->measured_power = measured_w;

    /* ---- 错误标志 ---- */
    pm->error = 0;
    if (!pm->referee_online)
        pm->error |= PM_ERR_REFEREE_DISCONNECT;
    if (!pm->cap_online)
        pm->error |= PM_ERR_CAP_DISCONNECT;

    /* ---- 无任何有效能量反馈：关掉能量环，保守降额 ---- */
    if (!pm->referee_online)
    {
        pm->base_max_power = pm->referee_max_power * PM_REFEREE_BOTH_GG_COE;
        pm->full_max_power = pm->base_max_power;
        pm->max_power = pm->base_max_power;

        /* 清空能量环状态，避免恢复通讯时带着旧误差冲击 */
        pm->energy_base.err = pm->energy_base.last_err = pm->energy_base.output = 0.0f;
        pm->energy_full.err = pm->energy_full.last_err = pm->energy_full.output = 0.0f;

        /* 用户设定的上限也不能突破保守值 */
        if (pm->user_max_power > 0.0f && pm->max_power > pm->user_max_power)
            pm->max_power = pm->user_max_power;

        return;
    }

    /* ---- 能量环：双 PD 生成上限/下限 ---- */
    min_max = pm->referee_max_power * PM_MIN_MAXPOWER_COEF;

    base = pm->referee_max_power - PowerEnergyPDUpdate(&pm->energy_base, buffer_j, dt);
    full = pm->referee_max_power - PowerEnergyPDUpdate(&pm->energy_full, buffer_j, dt);

    if (base < min_max)
        base = min_max;
    if (full < min_max)
        full = min_max;

    /* 理论上 full ≤ base（full 路目标能量更高、更早开始削减）；
     * 参数异常或数值抖动时兜底，避免夹取区间颠倒 */
    if (full > base)
    {
        float t = full;
        full = base;
        base = t;
    }

    pm->base_max_power = base;
    pm->full_max_power = full;

    /* ---- 最终上限 = clamp(user, full, base) ----
     * user = 0 表示"跟随裁判下发值"，这时直接把 user 取成 referee_max_power，
     * 这样裁判升级/降级后底盘会自动跟上，不需要上层每拍改设定。 */
    p = (pm->user_max_power > 0.0f) ? pm->user_max_power : pm->referee_max_power;

    if (p < full)
        p = full;
    if (p > base)
        p = base;

    pm->max_power = p;
}
