#include "robot.h"
#include "bsp_init.h"
#include "chassis.h"
#include "cmsis_os.h"
#include "daemon.h"
#include "dji_motor.h"
#include "task.h"
#include "shoot.h"
#include "yaw_reference.h"

/* Entry point selected by the half-swerve firmware build. */
static void RunChassis(void const *argument)
{
    (void)argument;
    TickType_t next = xTaskGetTickCount();
    uint32_t tick = 0;

    for (;;)
    {
        if (tick % 10u == 0)
            DaemonTask();
        if (tick % 5u == 0)
        {
            ChassisTask();
            YawReferenceTask();
            ShootTask();   /* DM4340 拨盘: 200Hz 发 MIT 帧 + 回传 0x313 */
        }
        DJIMotorControl();
        tick = (tick + 1u) % 10u;
        vTaskDelayUntil(&next, pdMS_TO_TICKS(1));
    }
}

void RobotInit(void)
{
    __disable_irq();
    BSPInit();
    ChassisInit();
    YawReferenceInit();
    ShootInit();   /* DM4340 拨盘 + 与云台的 0x314/0x313 通信 */

    osThreadDef(chassis, RunChassis, osPriorityNormal, 0, 512);
    osThreadCreate(osThread(chassis), NULL);
    __enable_irq();
}
