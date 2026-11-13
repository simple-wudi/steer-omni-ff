/**
 * @file    steering_selftest.c
 * @brief   半舵解算的电脑端自检程序 —— 不接硬件也能验证公式对不对
 *
 * 编译运行(在 chassis/selftest/ 目录下):
 *   gcc -std=c99 -Wall -Wextra -I../application/chassis \
 *       steering_selftest.c ../application/chassis/steering.c -o steering_selftest -lm
 *   ./steering_selftest
 *
 * 全部 PASS 打印 "ALL PASS", 返回码 0; 有失败打印 "FAILED" 并返回失败条数。
 *
 * 设计原则: 凡是和"轮位布局"有关的检查, 都只用几何不变量, 不写死角度。
 * 这样换成前后装 / 左右装 / 另一条对角线, 都不用改测试。
 *   纯自旋的几何事实: 每只轮的指向必须与"该轮到中心的连线"垂直(切向),
 *                     两只轮相差 180 度, 转速符号相反。
 */
#include <stdio.h>
#include <math.h>

#include "steering.h"

static int g_fail = 0;
static int g_case = 0;

/* ------------------------------------------------------------------ */
/* 断言工具                                                            */
/* ------------------------------------------------------------------ */

static void check_near(const char *name, float got, float want, float tol)
{
    g_case++;
    if (fabsf(got - want) <= tol)
    {
        printf("  PASS  %-40s got=%9.3f  want=%9.3f\n", name, got, want);
    }
    else
    {
        g_fail++;
        printf("  FAIL  %-40s got=%9.3f  want=%9.3f  (tol=%g)\n", name, got, want, tol);
    }
}

static void check_int(const char *name, int got, int want)
{
    g_case++;
    if (got == want)
    {
        printf("  PASS  %-40s got=%d  want=%d\n", name, got, want);
    }
    else
    {
        g_fail++;
        printf("  FAIL  %-40s got=%d  want=%d\n", name, got, want);
    }
}

/* ------------------------------------------------------------------ */
/* 测试辅助                                                            */
/* ------------------------------------------------------------------ */

/* 由"想要的零位相对角度"反算 6020 原始角, 方便摆场景。
 * meas = ANGDIR * (raw - ZERO)  =>  raw = ZERO + meas / ANGDIR */
static float raw_for_meas(int i, float meas_deg)
{
    const Steering_Module_s *m = &Steering_Config()->mod[i];

    return Steering_Wrap180(m->zero_deg + meas_deg / m->ang_dir);
}

/* 跑一拍解算: 给定车体指令和两只轮子当前角度 */
static void run_once(Steering_Out_s *out,
                     float vx, float vy, float w,
                     float meas0, float meas1)
{
    Steering_In_s in;
    float raw[STEERING_MODULE_CNT];

    in.vx         = vx;
    in.vy         = vy;
    in.w          = w;
    in.gimbal_cnt = 0.0f;

    raw[0] = raw_for_meas(0, meas0);
    raw[1] = raw_for_meas(1, meas1);

    Steering_Solve(&in, raw, 0.001f, out);
}

/* 纯自旋时, 第 i 只轮转向轴处的速度矢量(刚体速度场) */
static void spin_vector(int i, float w, float *vx, float *vy)
{
    const Steering_Module_s *m = &Steering_Config()->mod[i];

    *vx = -w * m->y_mm;
    *vy =  w * m->x_mm;
}

/* 把舵角变成单位方向向量 */

/* ------------------------------------------------------------------ */
/* 测试项                                                              */
/* ------------------------------------------------------------------ */

static void test_wrap180(void)
{
    printf("\n[1] 角度归一化 wrap180 -> [-180, 180)\n");
    check_near("wrap180(0)",     Steering_Wrap180(0.0f),      0.0f, 1e-4f);
    check_near("wrap180(179.9)", Steering_Wrap180(179.9f),  179.9f, 1e-3f);
    check_near("wrap180(180)",   Steering_Wrap180(180.0f), -180.0f, 1e-4f);
    check_near("wrap180(-180)",  Steering_Wrap180(-180.0f), -180.0f, 1e-4f);
    check_near("wrap180(181)",   Steering_Wrap180(181.0f), -179.0f, 1e-3f);
    check_near("wrap180(359)",   Steering_Wrap180(359.0f),   -1.0f, 1e-3f);
    check_near("wrap180(720)",   Steering_Wrap180(720.0f),    0.0f, 1e-3f);
    check_near("wrap180(-540)",  Steering_Wrap180(-540.0f), -180.0f, 1e-3f);
}

static void test_rpm_coef(void)
{
    float k = Steering_RpmPerMmps(Steering_Config());

    printf("\n[2] 轮速换算系数 rpm per mm/s (常大原代码里是 3.0)\n");
    printf("      轮半径 %.2f mm, 减速比 %.4f\n",
           Steering_Config()->wheel_r_mm, Steering_Config()->gear_ratio);
    check_near("K = 60*gear/(2*pi*r)", k, 3.0f, 0.02f);
}

static void test_slew(void)
{
    Steering_Out_s out;

    printf("\n[3] 指令斜坡: 一拍只允许加 a*dt\n");
    Steering_Init();
    run_once(&out, 2000.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    /* a_max = 2500 mm/s^2, dt = 1ms -> 第一拍只到 2.5 mm/s */
    check_near("第一拍 body.vx", out.body.vx, 2.5f, 0.05f);
}

static void test_spin_aligned(void)
{
    Steering_Out_s out;
    float vx0, vy0, vx1, vy1;
    float ang0_want, ang1_want, spd0_want, spd1_want, k;
    float diff;

    printf("\n[4] 纯自旋(w=+1): 两轮切向、相差 180 度、反向转\n");
    Steering_Init();
    Steering_Config()->a_max_mmps2      = 1.0e6f;   /* 关掉斜坡, 只看解算 */
    Steering_Config()->alpha_max_radps2 = 1.0e6f;

    k = Steering_RpmPerMmps(Steering_Config());

    spin_vector(0, 1.0f, &vx0, &vy0);
    spin_vector(1, 1.0f, &vx1, &vy1);
    spd0_want = sqrtf(vx0 * vx0 + vy0 * vy0);
    spd1_want = sqrtf(vx1 * vx1 + vy1 * vy1);
    ang0_want = atan2f(vy0, vx0) * STEERING_RAD2DEG;
    ang1_want = atan2f(vy1, vx1) * STEERING_RAD2DEG;

    /* 舵角已经到位, 所以没有衰减、也没有翻转 */
    run_once(&out, 0.0f, 0.0f, 1.0f, ang0_want, ang1_want);

    printf("      轮位: mod0=(%.1f,%.1f) mod1=(%.1f,%.1f)\n",
           Steering_Config()->mod[0].x_mm, Steering_Config()->mod[0].y_mm,
           Steering_Config()->mod[1].x_mm, Steering_Config()->mod[1].y_mm);

    /* --- 几何不变量(不依赖布局) --- */
    check_near("轮0 舵角与轮位垂直(点积)", 
               Steering_Config()->mod[0].x_mm * cosf(out.target_ang[0] * STEERING_DEG2RAD) +
               Steering_Config()->mod[0].y_mm * sinf(out.target_ang[0] * STEERING_DEG2RAD),
               0.0f, 1.0f);
    check_near("轮1 舵角与轮位垂直(点积)",
               Steering_Config()->mod[1].x_mm * cosf(out.target_ang[1] * STEERING_DEG2RAD) +
               Steering_Config()->mod[1].y_mm * sinf(out.target_ang[1] * STEERING_DEG2RAD),
               0.0f, 1.0f);

    diff = fabsf(Steering_Wrap180(out.target_ang[0] - out.target_ang[1]));
    check_near("两轮舵角相差 180 度", diff, 180.0f, 0.05f);

    check_near("轮0 期望速度", out.spd_mmps[0], spd0_want, 0.1f);
    check_near("轮1 期望速度", out.spd_mmps[1], spd1_want, 0.1f);

    check_near("轮0 目标转速", out.target_rpm[0],
               spd0_want * k * Steering_Config()->mod[0].dir, 1.0f);
    check_near("轮1 目标转速", out.target_rpm[1],
               spd1_want * k * Steering_Config()->mod[1].dir, 1.0f);

    /* 两只轮必须反向: 转速乘积 < 0 */
    check_int("两轮反向转", (out.target_rpm[0] * out.target_rpm[1] < 0.0f) ? 1 : 0, 1);
    check_int("轮0 未翻轮", (int)out.flipped[0], 0);
    check_int("轮1 未翻轮", (int)out.flipped[1], 0);
}

static void test_spin_reverse(void)
{
    Steering_Out_s out;
    float vx0, vy0, vx1, vy1;
    float ang0_want, ang1_want;

    printf("\n[5] 反向自旋(w=-1): 舵角整体转 180 度, 转速符号不变\n");
    Steering_Reset();

    spin_vector(0, -1.0f, &vx0, &vy0);
    spin_vector(1, -1.0f, &vx1, &vy1);
    ang0_want = atan2f(vy0, vx0) * STEERING_RAD2DEG;
    ang1_want = atan2f(vy1, vx1) * STEERING_RAD2DEG;

    run_once(&out, 0.0f, 0.0f, -1.0f, ang0_want, ang1_want);

    check_near("轮0 舵角", out.target_ang[0], ang0_want, 0.05f);
    check_near("轮1 舵角", out.target_ang[1], ang1_want, 0.05f);
    /* 注意: 转向反过来以后, 轮子在自己的坐标系里仍然是正转,
     * 方向由舵角决定 —— 常大原代码用固定的 +3|v| / -3|v| 也是这个道理。 */
    check_int("两轮仍反向转", (out.target_rpm[0] * out.target_rpm[1] < 0.0f) ? 1 : 0, 1);
    check_near("轮0 舵角误差", out.err_deg[0], 0.0f, 0.05f);
}

static void test_attenuation(void)
{
    Steering_Out_s out;
    float vx0, vy0, vy1, vx1;
    float ang0, ang1, spd0, k;

    printf("\n[6] 打舵衰减: 舵差正好 90 度时, 轮速压到地板值 0.15\n");
    Steering_Reset();

    k = Steering_RpmPerMmps(Steering_Config());
    spin_vector(0, 1.0f, &vx0, &vy0);
    spin_vector(1, 1.0f, &vx1, &vy1);
    ang0 = atan2f(vy0, vx0) * STEERING_RAD2DEG;
    ang1 = atan2f(vy1, vx1) * STEERING_RAD2DEG;
    spd0 = sqrtf(vx0 * vx0 + vy0 * vy0);

    /* 故意让舵角比目标差 90 度 */
    run_once(&out, 0.0f, 0.0f, 1.0f, ang0 - 90.0f, ang1 - 90.0f);

    check_near("轮0 舵向误差", out.err_deg[0], 90.0f, 0.05f);
    check_near("轮0 转速=15%", out.target_rpm[0],
               spd0 * k * Steering_Config()->mod[0].dir * 0.15f, 1.0f);
}

static void test_flip(void)
{
    Steering_Out_s out;
    float k;

    printf("\n[7] 翻轮: 目标差 180 度时, 舵只转小角度、轮子倒转\n");
    Steering_Reset();
    k = Steering_RpmPerMmps(Steering_Config());

    /* 想往前开, 但轮子现在横着(180 度) */
    run_once(&out, 500.0f, 0.0f, 0.0f, 180.0f, 180.0f);

    check_int("轮0 翻转标志", (int)out.flipped[0], 1);
    check_int("轮1 翻转标志", (int)out.flipped[1], 1);
    /* wrap180 把角度归一到 [-180,180), 所以 180 度会输出成 -180 度,
     * 两者是同一个方向, 误差用 wrap180 相减, 不受影响。 */
    check_near("轮0 目标舵角", out.target_ang[0], -180.0f, 0.05f);
    check_near("轮1 目标舵角", out.target_ang[1], -180.0f, 0.05f);
    check_near("轮0 舵向误差(不用转)", out.err_deg[0], 0.0f, 0.05f);
    check_near("轮0 转速(倒转)", out.target_rpm[0],
               -500.0f * k * Steering_Config()->mod[0].dir, 2.0f);
    check_near("轮1 转速(倒转)", out.target_rpm[1],
               -500.0f * k * Steering_Config()->mod[1].dir, 2.0f);
}

static void test_hysteresis(void)
{
    Steering_Out_s out;

    printf("\n[8] 翻转滞回: 车速 500 时阈值约 93 度, 88 不翻、100 翻\n");
    Steering_Reset();
    run_once(&out, 500.0f, 0.0f, 0.0f, 88.0f, 88.0f);
    check_int("88 度不翻", (int)out.flipped[0], 0);

    Steering_Reset();
    run_once(&out, 500.0f, 0.0f, 0.0f, 100.0f, 100.0f);
    check_int("100 度翻", (int)out.flipped[0], 1);

    /* 车速越高, 滞回越大 -> 阈值越高 */
    Steering_Reset();
    run_once(&out, 60.0f, 0.0f, 0.0f, 92.0f, 92.0f);
    check_int("慢速 92 度就翻", (int)out.flipped[0], 1);
}

static void test_static_hold(void)
{
    Steering_Out_s out;

    printf("\n[9] 静止保持: 没速度指令时保持当前舵角、不出力\n");
    Steering_Reset();
    run_once(&out, 0.0f, 0.0f, 0.0f, 37.0f, -128.0f);
    check_near("轮0 目标舵角=当前角", out.target_ang[0], 37.0f, 0.01f);
    check_near("轮1 目标舵角=当前角", out.target_ang[1], -128.0f, 0.01f);
    check_near("轮0 转速归零", out.target_rpm[0], 0.0f, 1e-3f);
    check_near("轮1 转速归零", out.target_rpm[1], 0.0f, 1e-3f);
}

static void test_deadband(void)
{
    Steering_Out_s out;

    printf("\n[10] 速度死区: 自旋 0.01 rad/s 时轮速仍判为静止\n");
    Steering_Reset();
    run_once(&out, 0.0f, 0.0f, 0.01f, 12.0f, 12.0f);
    check_near("轮0 转速归零", out.target_rpm[0], 0.0f, 1e-3f);
    check_near("轮0 目标角=当前", out.target_ang[0], 12.0f, 0.01f);
}

static void test_translate(void)
{
    Steering_Out_s out;
    float k;

    printf("\n[11] 纯前进(舵角已对正): 两轮舵角都是 0, 转速按 dir 分符号\n");
    Steering_Reset();
    k = Steering_RpmPerMmps(Steering_Config());

    run_once(&out, 1000.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    check_near("轮0 目标舵角", out.target_ang[0], 0.0f, 0.01f);
    check_near("轮1 目标舵角", out.target_ang[1], 0.0f, 0.01f);
    check_near("轮0 目标转速", out.target_rpm[0], 1000.0f * k * Steering_Config()->mod[0].dir, 3.0f);
    check_near("轮1 目标转速", out.target_rpm[1], 1000.0f * k * Steering_Config()->mod[1].dir, 3.0f);
    /* 平移时两只轮的舵角必须相同(与轮位无关) */
    check_near("两轮舵角一致", out.target_ang[0] - out.target_ang[1], 0.0f, 0.05f);
}

static void test_diagonal(void)
{
    Steering_Out_s out;

    printf("\n[12] 45 度斜走(舵角已对正): 两只轮都指 45 度\n");
    Steering_Reset();
    run_once(&out, 1000.0f, 1000.0f, 0.0f, 45.0f, 45.0f);
    check_near("轮0 目标舵角", out.target_ang[0], 45.0f, 0.01f);
    check_near("轮1 目标舵角", out.target_ang[1], 45.0f, 0.01f);
    /* 模长 1414.2 mm/s * 3.0013 = 4245 rpm */
    check_near("轮0 期望速度", out.spd_mmps[0], 1414.2f, 0.5f);
}

static void test_makespin(void)
{
    Steering_In_s in;

    printf("\n[13] 便捷函数 MakeSpin: 只给 w, 其余清零, 并限幅\n");
    Steering_MakeSpin(1.5f, &in);
    check_near("vx 清零", in.vx, 0.0f, 1e-6f);
    check_near("vy 清零", in.vy, 0.0f, 1e-6f);
    check_near("w 保留", in.w, 1.5f, 1e-6f);

    Steering_MakeSpin(99.0f, &in);
    check_near("超大 w 被限幅", in.w, (float)SWERVE_SPIN_W_MAX_RADPS, 1e-3f);
}

static void test_calib(void)
{
    Steering_Config_s *c = Steering_Config();
    float raw = 78.2f;
    float zero = Steering_CalibZeroFromRaw(raw);
    float meas;
    float saved;

    printf("\n[14] 零位标定: 摆正前方读到的 raw 直接就是 ZERO\n");
    check_near("CalibZeroFromRaw(78.2)", zero, 78.2f, 1e-3f);

    /* 把零位设成标定值, 再把同一个原始角喂回去, 应该得到 meas = 0 */
    saved = c->mod[0].zero_deg;
    c->mod[0].zero_deg = zero;
    meas = Steering_RawToMeas(0, raw);
    c->mod[0].zero_deg = saved;
    check_near("RawToMeas(零位处)", meas, 0.0f, 1e-3f);

    /* raw 比零位大 30 度时, 因为默认 ANGDIR = -1, 舵角应该是 -30 度 */
    saved = c->mod[0].zero_deg;
    c->mod[0].zero_deg = zero;
    meas = Steering_RawToMeas(0, raw + 30.0f);
    c->mod[0].zero_deg = saved;
    check_near("raw+30 且 ANGDIR=-1", meas, -30.0f, 1e-2f);
}

/* ------------------------------------------------------------------ */
int main(void)
{
    printf("===== 半舵解算自检 =====\n");
    printf("布局: mod0=(%.1f, %.1f)  mod1=(%.1f, %.1f)  (x前正, y左正)\n",
           Steering_Config()->mod[0].x_mm, Steering_Config()->mod[0].y_mm,
           Steering_Config()->mod[1].x_mm, Steering_Config()->mod[1].y_mm);

    test_wrap180();
    test_rpm_coef();
    test_slew();
    test_spin_aligned();
    test_spin_reverse();
    test_attenuation();
    test_flip();
    test_hysteresis();
    test_static_hold();
    test_deadband();
    test_translate();
    test_diagonal();
    test_makespin();
    test_calib();

    printf("\n=========================================\n");
    printf("共 %d 项, 失败 %d 项\n", g_case, g_fail);
    if (g_fail == 0)
    {
        printf("ALL PASS\n");
        return 0;
    }

    printf("FAILED\n");
    return (g_fail > 0) ? g_fail : 1;
}
