#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "bsp_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"
#include "dji_motor.h"
#include "power_manager.h"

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

/**
 * @brief 每拍喂入裁判/电容反馈，驱动能量环与错误状态机
 *
 * @param referee_online 裁判链路是否在线（用 RefereeIsOnline()）
 * @param referee_limit  裁判下发的底盘功率上限(W)
 * @param buffer_j       缓冲能量(J)
 * @param measured_w     裁判实测底盘功率(W)，仅用于状态观测
 * @param cap_online     超级电容是否在线（本车未装，传 0）
 * @param dt             距上一拍的秒数（ChassisTask 是 200Hz，约 0.005）
 *
 * @note 建议在 100~200Hz 的任务里调用（ChassisTask 即可），不要放进 1kHz 电机环。
 */
void PowerControlSetRefereeFeedback(uint8_t referee_online, float referee_limit, float buffer_j,
                                    float measured_w, uint8_t cap_online, float dt);

/**
 * @brief 注册"用户功率曲线"回调（可选）
 * @param callback 返回期望的底盘功率上限(W)，返回负数表示沿用当前设定
 * @note 用于做省电/爆发两种模式，或按血量/等级自定义功率曲线。
 */
void PowerControlRegisterLimitCallback(float (*callback)(void));

/** @brief 读取功率状态（限幅前功率、有效功率、效率、错误位等） */
const PowerStatus_s *PowerControlGetStatus(void);

/* ---------------- 调试量(供 VarScope / 调试器直接加名字观察) ---------------- */
extern volatile float chassis_power_predict_total; /**< 限幅前预测总功率(W) */
extern volatile float chassis_power_budget;        /**< 本周期驱动轮可用预算(W) */
extern volatile float chassis_power_scale;         /**< 统一缩放系数 0~1 */
extern volatile float chassis_power_aux;           /**< 转向电机占用的功率(W) */
extern volatile float chassis_power_limit_now;     /**< 本周期生效的底盘功率上限(W) */
extern volatile float chassis_power_effective;     /**< 机械输出功率 Σ(K3·I·N) (W) */
extern volatile float chassis_power_estimated;     /**< 按反馈量估算的总功率(W) */
extern volatile float chassis_power_loss;          /**< 实测 − 有效功率 (W) */
extern volatile float chassis_power_efficiency;    /**< 有效/实测，正常 0.6~0.8 */
extern volatile float chassis_power_error_flags;   /**< PM_ERR_* 位组合 */
extern volatile float chassis_power_buffer;        /**< 缓冲能量(J) */
extern volatile float chassis_power_user_limit;    /**< 用户设定上限(W) */

/**
 * @brief 功率限幅直通开关(调试用, 默认 0)
 * @note 置 1 后跳过预算计算与统一限幅, 电流按 PID 期望原样下发;
 *       只在排查机械标定问题时短时打开, 打开期间没有过功率保护。
 */
extern volatile uint8_t power_control_bypass;
extern volatile float chassis_power_bypass;        /**< 1 = 直通中(便于 VarScope 看状态) */

#endif
