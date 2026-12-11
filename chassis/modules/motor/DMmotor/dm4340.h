/**
 * @file    dm4340.h
 * @brief   达妙 DM4340 电机最简驱动(MIT 模式) —— 供打弹拨盘临时测试用
 *
 * 和工程里原有的 dmmotor.c 的区别:
 *   dmmotor.c 是"力控专用"(自己起 osDelay(2) 任务、初始化时会清零点),
 *   这里只做"发一次 MIT 帧", 由调用者在自己的任务里按周期调用,
 *   并且支持用 Kd 做速度控制(上电恒速转就靠它)。
 *
 * MIT 帧格式(8 字节): pos(16bit) | vel(12bit) | Kp(12bit) | Kd(12bit) | tau(12bit)
 *
 * ⚠ 下面三个量程必须与电机内部固件一致, 否则"速度会偏"。
 *   DM4340 官方手册: P_MAX = 12.5 rad, V_MAX = 30 rad/s, T_MAX = 28 N·m
 *   如果你拿不准, 就先用很小的目标速度试, 并目测实际转速。
 */
#ifndef DM4340_H
#define DM4340_H

#include <stdint.h>
#include "bsp_can.h"

/* ---------------- MIT 物理量程 ---------------- */
#define DM4340_P_MIN (-12.5f)
#define DM4340_P_MAX (12.5f)
#define DM4340_V_MIN (-30.0f)
#define DM4340_V_MAX (30.0f)
#define DM4340_T_MIN (-28.0f)
#define DM4340_T_MAX (28.0f)

/* Kp / Kd 的编码量程(达妙规定) */
#define DM4340_KP_MAX (500.0f)
#define DM4340_KD_MAX (5.0f)

/* 使能 / 停止 命令 */
#define DM4340_CMD_ENABLE   (0xFCu)
#define DM4340_CMD_DISABLE  (0xFDu)
#define DM4340_CMD_ZERO_POS (0xFEu)
#define DM4340_CMD_CLEAR_ERR (0xFBu)

typedef struct
{
    CAN_HandleTypeDef *can_handle; /* &hcan1 / &hcan2 */
    uint32_t tx_id;                /* 电机 CAN ID, 例如 0x002 */
    uint32_t rx_id;                /* MASTER ID, 反馈帧, 例如 0x012 */
} DM4340_Init_Config_s;

typedef struct
{
    float position_rad;    /* 输出轴角度(减速箱后), rad */
    float velocity_rad_s;  /* 输出轴角速度, rad/s  */
    float torque_nm;       /* 输出轴力矩, N·m      */
    float t_mos;           /* MOS 温度 °C          */
    float t_rotor;         /* 线圈温度 °C          */
    uint8_t state;         /* 4bit 状态(bit0=使能,bit1=错误...) */
    uint32_t last_rx_ms;
    uint32_t rx_count;
} DM4340_Measure_s;

typedef struct
{
    DM4340_Measure_s measure;
    CANInstance *can;
} DM4340Instance;

/**
 * @brief 注册到 CAN 并发送"使能"命令
 * @return 实例指针, 失败返回 NULL
 */
DM4340Instance *DM4340Init(const DM4340_Init_Config_s *cfg);

/** 使能(0xFC) / 停止(0xFD) / 清错误(0xFB) / 清零点(0xFE, 慎用) */
void DM4340Enable(DM4340Instance *m);
void DM4340Disable(DM4340Instance *m);
void DM4340ClearError(DM4340Instance *m);
void DM4340SetZeroPosition(DM4340Instance *m);

/**
 * @brief 通用 MIT 帧
 * @param pos_rad 目标位置(rad), Kp=0 时无意义
 * @param vel_rad_s 目标速度(rad/s)
 * @param kp 位置刚度 0~500
 * @param kd 速度阻尼 0~5
 * @param tau_nm 前馈力矩(N·m)
 */
void DM4340SetMIT(DM4340Instance *m, float pos_rad, float vel_rad_s,
                  float kp, float kd, float tau_nm);

/**
 * @brief 速度控制(Kp=0, 纯 Kd 阻尼), 上电恒速转用这个
 * @param vel_rad_s 目标速度(输出轴), rad/s
 * @param kd 阻尼增益 0~5, 越大越"抓得住"转速(也越容易发热)
 */
void DM4340SetVelocity(DM4340Instance *m, float vel_rad_s, float kd);

/** 纯力矩(达妙电机要求至少每 10ms 发一帧, 否则会掉使能) */
void DM4340SetTorque(DM4340Instance *m, float tau_nm);

/** 反馈是否新鲜(50ms 内有帧) */
uint8_t DM4340IsOnline(const DM4340Instance *m);

#endif /* DM4340_H */
