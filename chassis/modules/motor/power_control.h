#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"
#include "dji_motor.h"

DJIMotorInstance *PowerControlInit(Motor_Init_Config_s *config);
void PowerControl(void);
void SetPowerLimit(float power_limit);
float GetPowerLimit(void);

/**
 * @brief 上报"不在本模块限幅、但会消耗功率"的电机功耗(半舵的转向 6020)
 * @param power_w 转向电机预测功率(W)，由 chassis_swerve.c 每拍用 GM6020 模型估算
 * @note 这部分功率会从底盘总预算里扣掉；传 0 表示没有转向负载。
 */
void PowerControlSetAuxPower(float power_w);

/** @brief 读取当前记录的转向(辅助)功率(W)，调试用 */
float PowerControlGetAuxPower(void);

/* ---------------- 调试量(供 VarScope / 调试器直接加名字观察) ---------------- */
extern volatile float chassis_power_predict_total; /**< 限幅前预测总功率(W) */
extern volatile float chassis_power_budget;        /**< 本周期驱动轮可用预算(W) */
extern volatile float chassis_power_scale;         /**< 统一缩放系数 0~1 */
extern volatile float chassis_power_aux;           /**< 转向电机占用的功率(W) */
extern volatile float chassis_power_limit_now;     /**< 本周期生效的底盘功率上限(W) */

#endif
