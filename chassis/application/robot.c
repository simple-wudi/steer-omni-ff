#include "bsp_init.h"
#include "robot.h"
#include "robot_def.h"
#include "robot_task.h"

// 编译warning,提醒开发者修改机器人参数
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "check if you have configured the parameters in robot_def.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif // !ROBOT_DEF_PARAM_WARNING

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
#include "chassis.h"
#include "gimbal.h"
#include "shoot.h"
#endif

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
#include "shoot.h"
#include "robot_cmd.h"
#endif


void RobotInit()
{  
    // 关闭中断,防止在初始化过程中发生中断
    // 请不要在初始化过程中使用中断和延时函数！
    // 若必须,则只允许使用DWT_Delay()
    __disable_irq();
    
    BSPInit();

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCMDInit();
    // GimbalInit();
    // ShootInit();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    ChassisInit();
#if defined(CHASSIS_BOARD)
    /* 底盘板上的 Yaw（GM6020/CAN2）: 不初始化/不跑任务，0x351 就没有反馈，
     * 云台算出的 offset_angle 永远是 0。 */
    GimbalInit();
#endif

    /* 云台: 只有整车/云台板才有。
     * 底盘板跑 GimbalInit() 会在 CAN2 上注册一堆不存在的云台电机(还会往 CAN 上发帧)。 */
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    GimbalInit();
#endif

    /* 打弹: 拨盘(DM4340)挂在底盘板 CAN2 上。
     * 上电即转，ShootTask 必须每拍发 MIT 帧，否则达妙电机会掉使能。 */
    ShootInit();
#endif

    OSTaskInit(); // 创建基础任务

    // 初始化完成,开启中断
    __enable_irq();
}

void RobotTask()
{
#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    RobotCMDTask();
    // GimbalTask();
    // ShootTask();
#endif

#if defined(ONE_BOARD) || defined(CHASSIS_BOARD)
    ChassisTask();
#if defined(CHASSIS_BOARD)
    GimbalTask();
#endif

    /* 打弹: 要每拍(200Hz)发一次 MIT 帧, 否则达妙电机会掉使能。 */
    ShootTask();

#if defined(ONE_BOARD) || defined(GIMBAL_BOARD)
    GimbalTask();
#endif
#endif

}
