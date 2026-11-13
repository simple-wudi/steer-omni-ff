/**
 * @file    steering.h
 * @author  (半舵改造临时版)
 * @brief   半舵底盘(2 舵轮 + 2 全向支撑轮)运动学解算
 *
 * 纯 C99, 只依赖 <stdint.h>/<math.h>, 不含 HAL、不含 RTOS、不碰电机和 CAN。
 * 因此可以拿到电脑上单独编译自检(见 chassis/selftest/steering_selftest.c)。
 *
 * 这一层只干一件事:
 *      输入 "车体想怎么动"(vx, vy, w) + "舵角现在在哪",
 *      输出 "每只舵轮该转到哪个角度" + "驱动轮该转多少 rpm"。
 * 电机怎么闭环、电流怎么发, 由调用者(chassis.c)负责。
 *
 * 单位约定(全模块统一):
 *      长度 mm, 线速度 mm/s, 角速度 rad/s, 角度 deg
 *      车体系: x 向前为正, y 向左为正, w 俯视逆时针为正
 *      舵角:   "零位相对", 0 deg = 轮子指向车体正前方
 *
 * 与常大开源代码的 5 个关键差异:
 *   1) 用完整的刚体速度场 v_i = V + w x r_i, 支持前后/左右/对角任意布局,
 *      不再假设 "自旋只往 y 方向加";
 *   2) 角速度 w 必须是真物理量 rad/s, 不再用无量纲的 PID 输出直接乘力臂;
 *   3) 静止时保持当前舵角, 不做 "停车八字锁死"(那个动作会突然打舵);
 *   4) 翻转判据是 "两个候选解比大小 + 随速度变化的滞回", 不是固定 92 度;
 *   5) 打舵衰减用 |cos(舵角误差)|: 舵没对正之前推力方向是偏的, 先压住轮速。
 */
#ifndef STEERING_H
#define STEERING_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 舵轮数量: 半舵 = 2。改这个数之前先确认 chassis.c 里的分支。 */
#define STEERING_MODULE_CNT 2

/* ====================================================================== */
/*                      1. 机械参数 —— 换车只改这一段                      */
/* ====================================================================== */
/*
 * ★ 上车前必须实测的三件事(顺序别反):
 *   1) 两只舵轮"转向轴"的位置 (x, y): 卷尺从车体几何中心量, 不是轮心;
 *   2) 舵向零位 ZERO: 手动把轮子摆到正前方, 读 6020 的 ang_6020,
 *      用 Steering_CalibZeroFromRaw() 换算成 ZERO;
 *   3) 驱动方向 DIR: 低速给正 vx, 哪个轮子倒着转, 就把它的 DIR 取反。
 *
 * ★ 轮位填错的后果不是 "转歪一点", 而是"一给指令就平移出去撞墙"。
 */

/* 舵轮 0 / 1 的转向轴位置(相对车体几何中心, mm)。x 前正, y 左正。
 *
 * ★★ 本车实测布局: 左前 + 右后 两个舵轮(对角装)。
 *    mod0 = 左前 = (+L, +W) ; mod1 = 右后 = (-L, -W)
 *    ★ 下面 L=175 / W=150 只是按 350x300 的占位值, 必须用卷尺量实际尺寸!
 *      L = 转向轴到"车体横向中面"的前后距离
 *      W = 转向轴到"车体纵向中面"的左右距离
 *
 * 常见布局对照(填错会导致"一给指令就平移出去"):
 *   前后装: mod0=(+D, 0), mod1=(-D, 0)
 *   左右装: mod0=(0, +D), mod1=(0, -D)
 *   对角装(左前+右后): mod0=(+L, +W), mod1=(-L, -W)   <-- 本车
 *   对角装(右前+左后): mod0=(+L, -W), mod1=(-L, +W)
 */
#define SWERVE_MOD0_X_MM            (+175.0f)   /* 左前: 在中心前方 175mm */
#define SWERVE_MOD0_Y_MM            (+150.0f)   /* 左前: 在中心左侧 150mm */
#define SWERVE_MOD1_X_MM            (-175.0f)   /* 右后: 在中心后方 175mm */
#define SWERVE_MOD1_Y_MM            (-150.0f)   /* 右后: 在中心右侧 150mm */

/* 舵向零位与方向:
 *      meas = ANGDIR * (raw - ZERO)
 *   ZERO  = 把轮子摆到"正前方"时读到的 ang_6020 原始角(0~360) —— 直接填读数, 不用取负;
 *   ANGDIR= -1 表示"编码器读数增加"对应"舵角减小"(常大原代码就是 -1)。
 *           标定完如果发现舵角方向反了(让它往左转、它却算成往右), 把 ANGDIR 取反。
 * 下面是从常大代码反推的占位值, 必须重新标定后才可用。 */
#define SWERVE_MOD0_ZERO_DEG        (+78.2f)
#define SWERVE_MOD1_ZERO_DEG        (+285.7f)
#define SWERVE_MOD0_ANGDIR          (-1.0f)
#define SWERVE_MOD1_ANGDIR          (-1.0f)

/* 驱动安装方向: +1 = 电机正转时轮子朝"舵角所指方向"前进, -1 = 相反。
 * 常大原代码里右轮的 Wheelrpm 取了负号, 所以这里 mod1 = -1。 */
#define SWERVE_MOD0_DIR             (+1.0f)
#define SWERVE_MOD1_DIR             (-1.0f)

/* 轮半径与驱动减速比。M3508 标准减速比 = 3591/187 = 19.2032。
 * 常大原代码里的 3.0 系数正是 60*19.2032/(2*pi*61.1) 约等于 3.001, 可互相印证。 */
#define SWERVE_WHEEL_R_MM           (61.1f)
#define SWERVE_GEAR_RATIO           (19.2032f)

/* 上层给的指令是哪个坐标系:
 *   0 = 已经是车体系(临时版小陀螺用这个, 完全不需要云台编码器)
 *   1 = 云台系, 需要用 MG4010 编码器旋转到车体系(等云台/板间通信接好再开)
 */
#define SWERVE_USE_GIMBAL_FRAME     (0)
#define SWERVE_GIMBAL_ZERO_CNT      (9170)              /* 云台正对底盘时的 4010 读数 */
#define SWERVE_GIMBAL_DEG_PER_CNT   (0.0054931640625f)  /* 360/65536 */

/* ---------------------------------------------------------------- */
/*                      2. 限幅与解算参数                            */
/* ---------------------------------------------------------------- */

/* 指令加速度限幅: 半舵只有 2 个轮出力, 阶跃必打滑, 所以给目标加斜坡。
 * 起不来就调大(4000~6000), 打滑就调小(1500)。 */
#define SWERVE_A_MAX_MMPS2          (2500.0f)   /* 平移加速度上限, mm/s^2 */
#define SWERVE_ALPHA_MAX_RADPS2     (6.0f)      /* 自旋角加速度上限, rad/s^2 */

/* 速度死区: 某只轮的目标速度小于它就认为"车不动", 保持当前舵角、轮速给 0 */
#define SWERVE_V_EPS_MMPS           (5.0f)

/* 驱动电机转子转速上限 */
#define SWERVE_RPM_MAX              (9000.0f)

/* 打舵衰减下限: 舵角误差最大时, 轮速最低压到原值的这个比例 */
#define SWERVE_ATTEN_FLOOR          (0.15f)

/* 翻转滞回: 基准 5 deg, 每 1mm/s 再追加 0.003 deg(跑得越快越懒得翻, 防抖) */
#define SWERVE_FLIP_BIAS_DEG        (5.0f)
#define SWERVE_FLIP_BIAS_PER_MMPS   (0.003f)

/* 小陀螺(临时版)默认角速度上限, rad/s。3.0 约等于 172 deg/s, 先保守。 */
#define SWERVE_SPIN_W_MAX_RADPS     (3.0f)

/* 内部换算常数, 刻意不引用 general_def.h 以保持本模块可独立编译 */
#define STEERING_RAD2DEG            (57.295779513f)
#define STEERING_DEG2RAD            (0.01745329252f)

/* ====================================================================== */
/*                          3. 类型定义                                   */
/* ====================================================================== */

/** 单只舵轮模块的机械参数 */
typedef struct
{
    float x_mm;      /**< 转向轴位置 x, mm, 前为正      */
    float y_mm;      /**< 转向轴位置 y, mm, 左为正      */
    float zero_deg;  /**< 正前方时的原始角, deg(填读数) */
    float ang_dir;   /**< 舵角方向 +1 / -1              */
    float dir;       /**< 驱动方向 +1 / -1              */
} Steering_Module_s;

/** 整车配置(全部解算参数集中在这里) */
typedef struct
{
    Steering_Module_s mod[STEERING_MODULE_CNT];

    float wheel_r_mm;          /**< 轮半径 mm                     */
    float gear_ratio;          /**< 驱动减速比(3508 = 19.2032)    */

    uint8_t use_gimbal_frame;  /**< 0=指令已是车体系, 1=云台系    */
    int     gimbal_zero_cnt;   /**< 云台正对底盘时的 4010 读数    */
    float   gimbal_deg_per_cnt;/**< 4010 每个计数对应的角度       */

    float a_max_mmps2;         /**< 平移加速度上限                */
    float alpha_max_radps2;    /**< 自旋角加速度上限              */
    float v_eps_mmps;          /**< 速度死区                      */
    float rpm_max;             /**< 驱动转子转速上限              */
    float atten_floor;         /**< 打舵衰减下限                  */
    float flip_bias_deg;       /**< 翻转滞回基准, deg             */
    float flip_bias_per_mmps;  /**< 每 mm/s 追加的滞回            */
} Steering_Config_s;

/** 车体速度: 逆解输入 */
typedef struct
{
    float vx;   /**< mm/s  */
    float vy;   /**< mm/s  */
    float w;    /**< rad/s */
} Steering_Twist_s;

/** 一步解算的输入 */
typedef struct
{
    float vx;          /**< mm/s, 含义见 use_gimbal_frame */
    float vy;          /**< mm/s                          */
    float w;           /**< rad/s, 俯视逆时针为正         */
    float gimbal_cnt;  /**< MG4010 原始计数(use_gimbal_frame=1 时才用) */
} Steering_In_s;

/** 一步解算的输出 */
typedef struct
{
    float mid_angle_deg;                     /**< 云台-底盘夹角 deg      */
    Steering_Twist_s body;                   /**< 限幅后的车体系指令     */
    float target_ang[STEERING_MODULE_CNT];   /**< 舵向目标绝对角, deg    */
    float meas_ang[STEERING_MODULE_CNT];     /**< 零位相对实测角, deg    */
    float spd_mmps[STEERING_MODULE_CNT];     /**< 该轮期望速度, mm/s     */
    float err_deg[STEERING_MODULE_CNT];      /**< 舵向误差(正负180), deg */
    float target_rpm[STEERING_MODULE_CNT];   /**< 驱动转子目标 rpm       */
    uint8_t flipped[STEERING_MODULE_CNT];    /**< 是否走了 +180 反向解   */
} Steering_Out_s;

/* ====================================================================== */
/*                          4. 对外接口                                   */
/* ====================================================================== */

/** 角度归一化到 [-180, 180) */
float Steering_Wrap180(float deg);

/** rpm = K * v[mm/s], 返回这个系数 K(约 3.0) */
float Steering_RpmPerMmps(const Steering_Config_s *cfg);

/** 原始 6020 角(0~360) -> 零位相对实测角(deg)。meas = ANGDIR*(raw - ZERO) */
float Steering_RawToMeas(uint8_t idx, float raw_deg);

/** 标定辅助: 轮子摆正前方时读到的原始角, 直接就是 ZERO。返回归一化后的 raw */
float Steering_CalibZeroFromRaw(float raw_deg);

/** 云台-底盘夹角(deg), 仅在 use_gimbal_frame = 1 时有意义 */
float Steering_MidAngleDeg(float gimbal_cnt);

/** 初始化(用本头文件里的默认参数), 清翻转/限幅状态。上电调一次。 */
void Steering_Init(void);

/** 取配置指针(只读用途; 标定时可以在这里改 zero/dir) */
Steering_Config_s *Steering_Config(void);

/** 清翻转状态与限幅状态(切模式、重新使能时调用) */
void Steering_Reset(void);

/**
 * @brief 一步解算
 * @param in       上层指令
 * @param raw_ang  两只 6020 的原始角度 ang_6020(0~360), 顺序与 mod[] 一致
 * @param dt       调用周期 s(1kHz 就是 0.001f, 200Hz 就是 0.005f)
 * @param out      输出: 舵角目标/误差、轮速目标
 * @note  out 里的 target_ang 是"绝对角(零位相对)", err_deg 已归一化到正负180,
 *        调用者把 err_deg 当角度环输入即可, 不需要再处理多圈。
 */
void Steering_Solve(const Steering_In_s *in,
                    const float raw_ang[STEERING_MODULE_CNT],
                    float dt,
                    Steering_Out_s *out);

/**
 * @brief 生成一个"纯自旋"指令(便捷函数, 小陀螺用)
 * @param w_radps 目标角速度, rad/s, 内部按 SWERVE_SPIN_W_MAX_RADPS 限幅
 * @note  限幅只限大小, 保留符号(正=逆时针)。
 */
void Steering_MakeSpin(float w_radps, Steering_In_s *in);

#ifdef __cplusplus
}
#endif

#endif /* STEERING_H */
