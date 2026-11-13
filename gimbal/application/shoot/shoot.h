#ifndef SHOOT_H
#define SHOOT_H

/**
 * @brief 发射初始化,会被RobotInit()调用
 * 
 */
void ShootInit();

/**
 * @brief 发射任务
 * 
 */
void ShootTask();

/**
 * @brief [测单发延迟] 单发触发时调用一次,记录起始时刻.
 *        由 robot_cmd.c 在拨轮推过 -500 的上升沿调用(那一刻最接近"人按下"的时刻).
 */
void ShootLatencyKick(void);

/**
 * @brief [测单发延迟] 1kHz 调用,检测弹丸撞过摩擦轮并锁存"指令->过弹"的时间差.
 *        由 robot_task.h 的电机任务循环调用.
 */
void ShootLatencyDetect(void);

#endif // SHOOT_H