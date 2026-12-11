#ifndef DM4310_H
#define DM4310_H

#include "bsp_can.h"

/* MIT 力矩接口，不自动使能、不设置编码器零点、不创建控制任务。 */
typedef struct
{
    CAN_Init_Config_s can_init_config;
    float position_range; // 位置编码正负范围，rad
    float velocity_range; // 速度编码正负范围，rad/s
    float torque_range;   // 力矩编码正负范围，N·m
    float torque_limit;   // 应用允许的输出力矩上限，N·m
} DM4310Motor_Init_Config_s;

typedef struct
{
    float position;      // 电机位置，rad
    float velocity;      // 电机角速度，rad/s
    float torque;        // 驱动器反馈力矩，N·m
    float temperature;   // MOS 与转子温度中的较大值，℃
    float feedback_ms;   // 最近有效反馈时间，ms
    unsigned int state;  // 驱动器状态，1=使能（当前取 D[0]>>4）
    unsigned char raw0;  // 原始 D[0] 字节，用于核对 ERR/ID 在高半字节还是低半字节
    unsigned int count;  // 有效反馈帧计数
    unsigned int online; // 最近 50 ms 内收到有效反馈
} DM4310Motor_Measure_s;

typedef struct
{
    CANInstance *motor_can_instance;
    DM4310Motor_Init_Config_s config;
    volatile DM4310Motor_Measure_s measure;
} DM4310MotorInstance;

DM4310MotorInstance *DM4310MotorInit(const DM4310Motor_Init_Config_s *config);
/* 返回值表示发送入队结果，不代表电机已执行；须检查反馈 state。 */
unsigned int DM4310MotorEnable(DM4310MotorInstance *motor);
unsigned int DM4310MotorStop(DM4310MotorInstance *motor);
/* 清除使能后锁存的故障（过流/过温/通讯丢失等），需再发一次 Enable 才重新使能。 */
unsigned int DM4310MotorClearFault(DM4310MotorInstance *motor);
/* MIT 标准编码：Kp 0..500，Kd 0..5；位置/速度范围来自初始化配置。 */
unsigned int DM4310MotorSetPosition(DM4310MotorInstance *motor, float position, float kp, float kd);
unsigned int DM4310MotorSetTorque(DM4310MotorInstance *motor, float torque);
/* 读取一致的反馈快照；调用方不直接访问中断正在更新的数据。 */
unsigned int DM4310MotorGetFeedback(const DM4310MotorInstance *motor, DM4310Motor_Measure_s *feedback);

#endif // DM4310_H
