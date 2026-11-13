/**
 * @file    chassis_swerve.h
 * @brief   半舵底盘落地层: 把 steering.c 的解算结果变成真实的电机参考值
 *
 * 分工:
 *   steering.c     纯数学, 谁都能调
 *   chassis_swerve.c(本文件)  碰电机: 注册 6020/3508, 读反馈, 设参考值
 *   chassis.c      调度: 收指令 -> 调 ChassisSwerveUpdate()
 *
 * 只在 CHASSIS_TYPE == 2 时被 chassis.c 调用。
 */
#ifndef CHASSIS_SWERVE_H
#define CHASSIS_SWERVE_H

#include "robot_def.h" /* Chassis_Ctrl_Cmd_s */

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 半舵底盘初始化: 注册 2 只转向 6020 + 2 只驱动 3508
 * @note  由 ChassisInit() 调用, 必须在开启调度器之前
 */
void ChassisSwerveInit(void);

/**
 * @brief 半舵底盘每拍控制(建议 200Hz 以上)
 * @param cmd 来自云台板/遥控的底盘指令
 *
 * 内部完成: 取舵角 -> 解算 -> 设 6020 角度环参考(用误差) -> 设 3508 速度环参考
 */
void ChassisSwerveUpdate(const Chassis_Ctrl_Cmd_s *cmd);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_SWERVE_H */
