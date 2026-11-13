/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

#define CHASSIS_USE_N630_VESC 0 //1为底盘用N630
#define CHASSIS_TYPE 2 //0为全向轮底盘，1为麦克纳姆轮底盘，2为半舵底盘(2舵轮+全向支撑轮)

/* ====================== 半舵底盘改造(进行中) ==========================
 * 解算模块已就位: application/chassis/steering.c / steering.h
 *    - 纯 C99, 不 include HAL/RTOS/电机, 可以拿到电脑上单独编译自检;
 *    - 所有机械参数(轮位/零位/驱动方向/轮径/减速比)和限幅参数都在
 *      steering.h 顶部的 SWERVE_* 宏里, 标定方法也写在那里;
 *    - 自检程序: chassis/selftest/steering_selftest.c
 *      在 chassis/selftest 下执行:
 *        gcc -std=c99 -Wall -Wextra -I../application/chassis \
 *            steering_selftest.c ../application/chassis/steering.c -o t -lm && ./t
 *
 * ★ 现在 CHASSIS_TYPE = 2, 底盘走半舵分支:
 *   - 4 轮全向/麦轮的代码原样保留在 chassis.c 的 #else 里, 把 CHASSIS_TYPE 改回 0 就退回全向轮;
 *   - 半舵的电机注册与下发在 chassis_swerve.c;
 *   - 临时版只做"小陀螺", 平移暂时锁 0(等轮位/零位标定完再开)。
 *
 * 电机分配(半舵):
 *   转向 6020 x2: CAN1 id 5/6 -> 发 0x1FE(电流控制), 收 0x209/0x20A (DJIMotorInit)
 *   驱动 3508 x2: CAN1 id 1/2 -> 发 0x200, 收 0x201/0x202 (PowerControlInit)
 *   若 6020 实际是 ID 1/2, 改 chassis_swerve.c 顶部的 SWERVE_STEER_TX_ID0/1:
 *   那时会自动改走 0x1FF(电压控制), 反馈变 0x205/0x206, PID 增益要重调(量纲差约 5 倍)。
 *   ⚠ 转向 6020 千万不要用 PowerControlInit(): 那边内部数组写死 4 个会越界,
 *     而且 GM6020 的 5~8 号分组发的是 0x2FF(错), 应该是 0x1FE。
 *
 * 调参入口:
 *   - 机械参数/限幅: application/chassis/steering.h 顶部的 SWERVE_* 宏
 *   - 自旋角速度  : chassis_swerve.c 里的 volatile 变量 swerve_spin_w_radps (rad/s)
 *   - 现场观测    : swerve_dbg_* 一组 volatile 变量, VarScope 里直接加名字
 * ==================================================================== */

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
// #define ONE_BOARD // 单板控制整车
#define CHASSIS_BOARD //底盘板
// #define GIMBAL_BOARD  //云台板

#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
// #define VISION_USE_UART // 使用串口发送视觉数据

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 6730  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 0 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
/* ===== 拨盘传动链(2026-11-11 实机标定) =====
 *   电机转子 --[19:1 减速箱]--> 电机输出轴 --[2:1 齿轮]--> 拨轮
 *   总传动比 = 19 × 2 = 38
 *
 * 标定方法:连续单发 2 次,拨轮实际转 135° -> 每次 67.5°.
 *   旧代码每次命令 2565 转子度,故真实总比 = 2565 / 67.5 = 38.0.
 *   原先按 57(19×3) 估算,命令值【大了 1.5 倍】:
 *     -> 单发一次实际拨 1.5 个弹位,所以一次会出 2 发(跨过两个弹位对齐点);
 *     -> 连发的实际射频也一直是标称值的 1.5 倍(标称 8 发/秒 实为 12 发/秒).
 * 改成 38 后:单发 = 正好一个弹位(45°拨轮),连发标称射频也恢复准确. */
#define NUM_PER_CIRCLE 8                                    // 拨盘一圈的弹位数(实测 8 个)
#define REDUCTION_RATIO_GEARBOX 19.0f                       // M3508 电机减速箱
#define REDUCTION_RATIO_LOADER_GEAR 2.0f                    // 电机输出轴 -> 拨轮 的齿轮
#define REDUCTION_RATIO_LOADER (REDUCTION_RATIO_GEARBOX * REDUCTION_RATIO_LOADER_GEAR) // = 38

/* ===== 单发位移校准系数(唯一需要现场微调的量) =====
 * 用途:位置环总会把拨盘多推一点点(实测命令 1710 转子度,实际走 1882,多 10%,
 *       来源是"到位后仍有个前冲/球簧轻推、且单向机构拉不回来").用这个系数扣掉.
 * 标定方法(必须做,因为遥测只能测电机转了多少,测不出拨轮绝对角度):
 *   1) 在拨盘和壳体上做对齐标记;
 *   2) 连打 8 发(8 发应该正好转 8 个弹位 = 拨轮 360° = 一整圈);
 *   3) 看标记:
 *        正好回到原位        -> ONE_BULLET_TRIM 保持 1.0(说明每发已是一格,
 *                               此时"偶尔两发"是机械问题,不是参数问题);
 *        多转了 X%(超前)     -> ONE_BULLET_TRIM 改成 (1 - X%);
 *        少转了 X%(滞后)     -> ONE_BULLET_TRIM 改成 (1 + X%).
 *   例:打 8 发后多转了约 10% 的一圈(约36°),就把 1.0 改成 0.90.
 * 注意:这是经验补偿,换弹仓/换弹簧/温度大变化后建议重新标一次. */
#define ONE_BULLET_TRIM 1.0f
#define ONE_BULLET_DEG_OUTPUT (360.0f / NUM_PER_CIRCLE)                                            // 一发 = 45 拨轮度
#define ONE_BULLET_DELTA_ANGLE (ONE_BULLET_DEG_OUTPUT * REDUCTION_RATIO_LOADER * ONE_BULLET_TRIM)   // 默认 = 1710 转子度
// 机器人底盘修改的参数,单位为mm(毫米)
#define WHEEL_BASE 350              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 300             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 60             // 轮子半径
#define REDUCTION_RATIO_WHEEL 14.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换
#define WHEEL_DIST_TO_CENTER  180

#define KEYBOARD_CHASSIS_BASE_SPEED 500.0f
#define KEYBOARD_SHIFT_SPEED_SCALE 1.6f




#define GYRO2GIMBAL_DIR_YAW -1 // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    float vx;           // 前进方向速度
    float vy;           // 横移方向速度
    float wz;           // 旋转速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
    // UI部分
    //  ...

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float chassis_rotate_wz;

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Ctrl_Cmd_s;

typedef struct
{
    float yaw_ref;
    float yaw_angle;
    float yaw_gyro;
    uint8_t enable;
    uint8_t mode;
} Yaw_Ctrl_Cmd_s;



/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    // 后续增加底盘的真实速度
    // float real_vx;
    // float real_vy;
    // float real_wz;

    uint8_t rest_heat;           // 剩余枪口热量
    Bullet_Speed_e bullet_speed; // 弹速限制
    Enemy_Color_e enemy_color;   // 0 for blue, 1 for red

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;

typedef struct
{
    float loader_angle;
    float loader_speed;
    float loader_current;
    
} Shoot_Upload_Data_s;

typedef struct
{
    uint16_t yaw_motor_single_round_angle;
    float yaw_angle;
    float yaw_speed;
    uint8_t online;
} Yaw_Upload_Data_s;


#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H
