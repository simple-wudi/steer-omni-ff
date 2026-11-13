/**
 * @file    steering.c
 * @brief   半舵底盘运动学解算实现(纯 C99, 无 HAL 依赖)
 *
 * 算法总览:
 *   1) 云台系 -> 车体系(可选, 由 use_gimbal_frame 决定);
 *   2) 加速度限幅(斜坡), 防止阶跃把两个轮子推滑;
 *   3) 逐轮求刚体速度场 v_i = V + w x r_i;
 *   4) 速度很小 -> 保持当前舵角、轮速给 0(不做 atan2(0,0) 的傻事);
 *   5) 两个候选解(名义角 / 名义角+180)比大小, 带速度自适应滞回, 决定要不要翻轮;
 *   6) 打舵衰减 |cos(误差)|: 舵没对正之前先压轮速;
 *   7) 换 rpm、限幅。
 */
#include "steering.h"
#include <math.h>

/* ------------------------------------------------------------------ */
/* 内部状态                                                            */
/* ------------------------------------------------------------------ */

static Steering_Config_s s_cfg;
static uint8_t           s_flipped[STEERING_MODULE_CNT]; /* 当前是否走反向解 */
static Steering_Twist_s s_prev;                          /* 上一拍限幅后的指令 */
static uint8_t           s_inited;

/* ------------------------------------------------------------------ */
/* 内部工具                                                            */
/* ------------------------------------------------------------------ */

static float _clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 用本头文件里的宏填一份默认配置 */
static void _load_default(Steering_Config_s *cfg)
{
    cfg->mod[0].x_mm     = SWERVE_MOD0_X_MM;
    cfg->mod[0].y_mm     = SWERVE_MOD0_Y_MM;
    cfg->mod[0].zero_deg = SWERVE_MOD0_ZERO_DEG;
    cfg->mod[0].ang_dir  = SWERVE_MOD0_ANGDIR;
    cfg->mod[0].dir      = SWERVE_MOD0_DIR;

    cfg->mod[1].x_mm     = SWERVE_MOD1_X_MM;
    cfg->mod[1].y_mm     = SWERVE_MOD1_Y_MM;
    cfg->mod[1].zero_deg = SWERVE_MOD1_ZERO_DEG;
    cfg->mod[1].ang_dir  = SWERVE_MOD1_ANGDIR;
    cfg->mod[1].dir      = SWERVE_MOD1_DIR;

    cfg->wheel_r_mm    = SWERVE_WHEEL_R_MM;
    cfg->gear_ratio    = SWERVE_GEAR_RATIO;

    cfg->use_gimbal_frame   = (uint8_t)SWERVE_USE_GIMBAL_FRAME;
    cfg->gimbal_zero_cnt    = SWERVE_GIMBAL_ZERO_CNT;
    cfg->gimbal_deg_per_cnt = SWERVE_GIMBAL_DEG_PER_CNT;

    cfg->a_max_mmps2         = SWERVE_A_MAX_MMPS2;
    cfg->alpha_max_radps2    = SWERVE_ALPHA_MAX_RADPS2;
    cfg->v_eps_mmps          = SWERVE_V_EPS_MMPS;
    cfg->rpm_max             = SWERVE_RPM_MAX;
    cfg->atten_floor         = SWERVE_ATTEN_FLOOR;
    cfg->flip_bias_deg       = SWERVE_FLIP_BIAS_DEG;
    cfg->flip_bias_per_mmps  = SWERVE_FLIP_BIAS_PER_MMPS;
}

/* 指令斜坡: 每拍最多变化 a*dt / alpha*dt
 * 注: vx、vy 是各自限幅, 所以斜着走时合加速度会大 1.41 倍, 临时版够用。 */
static Steering_Twist_s _slew(Steering_Twist_s prev,
                              Steering_Twist_s target,
                              float dt,
                              float a_max,
                              float alpha_max)
{
    Steering_Twist_s out = prev;
    float dv;
    float dw;

    if (dt <= 0.0f) return target;

    dv = a_max * dt;
    dw = alpha_max * dt;

    out.vx = prev.vx + _clampf(target.vx - prev.vx, -dv, dv);
    out.vy = prev.vy + _clampf(target.vy - prev.vy, -dv, dv);
    out.w  = prev.w  + _clampf(target.w  - prev.w,  -dw, dw);
    return out;
}

/* ------------------------------------------------------------------ */
/* 公开接口                                                            */
/* ------------------------------------------------------------------ */

float Steering_Wrap180(float deg)
{
    if (deg >= -180.0f && deg < 180.0f) return deg;

    deg = fmodf(deg + 180.0f, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg - 180.0f;
}

float Steering_RpmPerMmps(const Steering_Config_s *cfg)
{
    float k;

    if (cfg == 0) return 1.0f;
    if (cfg->wheel_r_mm <= 0.0f || cfg->gear_ratio <= 0.0f) return 1.0f;

    /* v[mm/s] / (2*pi*r) -> 轮子转速[rps] ; *60 -> [rpm] ; *减速比 -> 转子 rpm */
    k = (60.0f * cfg->gear_ratio) / (2.0f * 3.14159265358979f * cfg->wheel_r_mm);
    return (k > 0.0f) ? k : 1.0f;
}

void Steering_Init(void)
{
    uint8_t i;

    _load_default(&s_cfg);

    for (i = 0; i < STEERING_MODULE_CNT; i++) s_flipped[i] = 0u;

    s_prev.vx = 0.0f;
    s_prev.vy = 0.0f;
    s_prev.w  = 0.0f;

    s_inited = 1u;
}

Steering_Config_s *Steering_Config(void)
{
    if (!s_inited) Steering_Init();
    return &s_cfg;
}

void Steering_Reset(void)
{
    uint8_t i;

    for (i = 0; i < STEERING_MODULE_CNT; i++) s_flipped[i] = 0u;

    s_prev.vx = 0.0f;
    s_prev.vy = 0.0f;
    s_prev.w  = 0.0f;
}

float Steering_RawToMeas(uint8_t idx, float raw_deg)
{
    if (idx >= STEERING_MODULE_CNT) return 0.0f;
    if (!s_inited) Steering_Init();

    /* meas = ANGDIR * (raw - ZERO), ZERO 就是"轮子朝正前方时读到的 raw" */
    return Steering_Wrap180(s_cfg.mod[idx].ang_dir * (raw_deg - s_cfg.mod[idx].zero_deg));
}

float Steering_CalibZeroFromRaw(float raw_deg)
{
    /* 摆正前方读到的原始角, 直接就是 ZERO(填进 SWERVE_MOD*_ZERO_DEG 即可) */
    return Steering_Wrap180(raw_deg);
}

float Steering_MidAngleDeg(float gimbal_cnt)
{
    if (!s_inited) Steering_Init();

    return Steering_Wrap180((gimbal_cnt - (float)s_cfg.gimbal_zero_cnt) *
                            s_cfg.gimbal_deg_per_cnt);
}

void Steering_MakeSpin(float w_radps, Steering_In_s *in)
{
    if (in == 0) return;

    if (w_radps >  SWERVE_SPIN_W_MAX_RADPS) w_radps =  SWERVE_SPIN_W_MAX_RADPS;
    if (w_radps < -SWERVE_SPIN_W_MAX_RADPS) w_radps = -SWERVE_SPIN_W_MAX_RADPS;

    in->vx         = 0.0f;
    in->vy         = 0.0f;
    in->w          = w_radps;
    in->gimbal_cnt = 0.0f;
}

void Steering_Solve(const Steering_In_s *in,
                    const float raw_ang[STEERING_MODULE_CNT],
                    float dt,
                    Steering_Out_s *out)
{
    uint8_t i;
    float mid;
    float k_rpm;
    Steering_Twist_s body;

    if (in == 0 || raw_ang == 0 || out == 0) return;
    if (!s_inited) Steering_Init();

    k_rpm = Steering_RpmPerMmps(&s_cfg);

    /* ---------- 1) 云台系 -> 车体系 ---------- */
    if (s_cfg.use_gimbal_frame)
    {
        float cs;
        float sn;

        mid = Steering_MidAngleDeg(in->gimbal_cnt);
        cs  = cosf(mid * STEERING_DEG2RAD);
        sn  = sinf(mid * STEERING_DEG2RAD);

        /* v_body = R(-mid) * v_gimbal */
        body.vx =  in->vx * cs + in->vy * sn;
        body.vy = -in->vx * sn + in->vy * cs;
    }
    else
    {
        /* 临时版: 上层已经是车体系, 不需要云台编码器 */
        mid     = 0.0f;
        body.vx = in->vx;
        body.vy = in->vy;
    }
    body.w = in->w;

    /* ---------- 2) 指令限幅 ---------- */
    body   = _slew(s_prev, body, dt, s_cfg.a_max_mmps2, s_cfg.alpha_max_radps2);
    s_prev = body;

    out->mid_angle_deg = mid;
    out->body          = body;

    /* ---------- 3) 逐轮解算 ---------- */
    for (i = 0; i < STEERING_MODULE_CNT; i++)
    {
        const Steering_Module_s *m = &s_cfg.mod[i];

        float vxi;
        float vyi;
        float spd;
        float cur;
        float ang;
        float d_nom;
        float d_rev;
        float bias;
        float target;
        float sign;
        float err;
        float atten;
        float rpm;

        /* 刚体速度场: 该轮转向轴处的速度矢量 */
        vxi = body.vx - body.w * m->y_mm;
        vyi = body.vy + body.w * m->x_mm;
        spd = sqrtf(vxi * vxi + vyi * vyi);

        cur = Steering_RawToMeas(i, raw_ang[i]);

        out->meas_ang[i] = cur;
        out->spd_mmps[i] = spd;

        /* ---------- 3a) 静止: 保持当前舵角, 不出力 ---------- */
        if (spd < s_cfg.v_eps_mmps)
        {
            out->target_ang[i] = cur;
            out->err_deg[i]    = 0.0f;
            out->target_rpm[i] = 0.0f;
            out->flipped[i]    = s_flipped[i];
            continue;
        }

        /* ---------- 3b) 名义舵角 ---------- */
        ang = atan2f(vyi, vxi) * STEERING_RAD2DEG;

        /* ---------- 3c) 两个候选解比大小(带速度自适应滞回) ---------- */
        d_nom = fabsf(Steering_Wrap180(ang - cur));
        d_rev = fabsf(Steering_Wrap180(ang + 180.0f - cur));
        bias  = s_cfg.flip_bias_deg + s_cfg.flip_bias_per_mmps * spd;

        if (s_flipped[i])
        {
            /* 已经在反向解上: 只有"转回名义解"明显更省才切回来 */
            if (d_nom + bias < d_rev) s_flipped[i] = 0u;
        }
        else
        {
            /* 已经在名义解上: 只有"翻过去"明显更省才翻 */
            if (d_rev + bias < d_nom) s_flipped[i] = 1u;
        }

        target = Steering_Wrap180(s_flipped[i] ? (ang + 180.0f) : ang);
        sign   = s_flipped[i] ? -1.0f : 1.0f;

        /* ---------- 3d) 打舵衰减: 舵没对正, 推力方向是偏的 ---------- */
        err   = Steering_Wrap180(target - cur);
        atten = fabsf(cosf(err * STEERING_DEG2RAD));
        atten = _clampf(atten, s_cfg.atten_floor, 1.0f);

        /* ---------- 3e) 换 rpm 并限幅 ---------- */
        rpm = sign * spd * k_rpm * m->dir * atten;
        rpm = _clampf(rpm, -s_cfg.rpm_max, s_cfg.rpm_max);

        out->target_ang[i] = target;
        out->err_deg[i]    = err;
        out->target_rpm[i] = rpm;
        out->flipped[i]    = s_flipped[i];
    }
}
