#include "dm4310.h"
#include "bsp_dwt.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static float DM4310Decode(unsigned int raw, float range, unsigned int bits)
{
    return (2.0f * raw / ((1u << bits) - 1) - 1) * range;
}

static void DM4310MotorDecode(CANInstance *motor_can)
{
    DM4310MotorInstance *motor = (DM4310MotorInstance *)motor_can->id;
    const unsigned char *data = motor_can->rx_buff;
    /* BSP 按完整反馈 CAN ID 分发；数据首字节低四位不能用来比较完整命令 ID。 */
    if (!motor || motor_can->rx_len != 8 || motor_can->rx_id != motor->config.can_init_config.rx_id)
        return;
    motor->measure.position = DM4310Decode((data[1] << 8) | data[2], motor->config.position_range, 16);
    motor->measure.velocity = DM4310Decode((data[3] << 4) | (data[4] >> 4), motor->config.velocity_range, 12);
    motor->measure.torque = DM4310Decode(((data[4] & 15) << 8) | data[5], motor->config.torque_range, 12);
    motor->measure.temperature = data[6] > data[7] ? data[6] : data[7];
    motor->measure.state = data[0] >> 4;
    motor->measure.raw0 = data[0];
    motor->measure.feedback_ms = DWT_GetTimeline_ms();
    ++motor->measure.count;
}

DM4310MotorInstance *DM4310MotorInit(const DM4310Motor_Init_Config_s *config)
{
    if (!config || !config->can_init_config.can_handle || config->can_init_config.tx_id < 1 ||
        config->can_init_config.tx_id > 0x7ff || config->can_init_config.rx_id > 0x7ff ||
        config->can_init_config.tx_id == config->can_init_config.rx_id ||
        config->can_init_config.id_type != CAN_ID_STD || !isfinite(config->position_range) ||
        config->position_range <= 0 || !isfinite(config->velocity_range) || config->velocity_range <= 0 ||
        !isfinite(config->torque_range) || config->torque_range <= 0 || !isfinite(config->torque_limit) ||
        config->torque_limit <= 0 || config->torque_limit > config->torque_range)
        return NULL;
    DM4310MotorInstance *motor = (DM4310MotorInstance *)malloc(sizeof(DM4310MotorInstance));
    if (!motor)
        return NULL;
    memset(motor, 0, sizeof(*motor));
    motor->config = *config;
    CAN_Init_Config_s can_config = config->can_init_config;
    can_config.can_module_callback = DM4310MotorDecode;
    can_config.id = motor;
    motor->motor_can_instance = CANRegister(&can_config);
    if (!motor->motor_can_instance)
    {
        free(motor);
        return NULL;
    }
    return motor;
}

static unsigned int DM4310MotorSetMode(DM4310MotorInstance *motor, unsigned char command)
{
    if (!motor || !motor->motor_can_instance)
        return 0;
    memset(motor->motor_can_instance->tx_buff, 0xff, 7);
    motor->motor_can_instance->tx_buff[7] = command;
    return CANTransmit(motor->motor_can_instance, 1);
}

unsigned int DM4310MotorEnable(DM4310MotorInstance *motor)
{
    return DM4310MotorSetMode(motor, 0xfc);
}

unsigned int DM4310MotorStop(DM4310MotorInstance *motor)
{
    return DM4310MotorSetMode(motor, 0xfd);
}

unsigned int DM4310MotorClearFault(DM4310MotorInstance *motor)
{
    return DM4310MotorSetMode(motor, 0xfb);
}

unsigned int DM4310MotorSetTorque(DM4310MotorInstance *motor, float torque)
{
    if (!motor || !motor->motor_can_instance || !isfinite(torque))
        return 0;
    float limit = motor->config.torque_limit;
    if (torque > limit)
        torque = limit;
    if (torque < -limit)
        torque = -limit;
    unsigned int raw =
        (unsigned int)((torque + motor->config.torque_range) / (2 * motor->config.torque_range) * 4095);
    unsigned char *data = motor->motor_can_instance->tx_buff;
    /* 保持原 MIT 打包：位置/速度取零附近编码值，Kp=Kd=0，仅使用力矩前馈。 */
    data[0] = 0x7f;
    data[1] = 0xff;
    data[2] = 0x7f;
    data[3] = 0xf0;
    data[4] = 0;
    data[5] = 0;
    data[6] = raw >> 8;
    data[7] = raw;
    return CANTransmit(motor->motor_can_instance, 1);
}

static unsigned int DM4310Encode(float value, float minimum, float maximum, unsigned int bits)
{
    return (unsigned int)((value - minimum) / (maximum - minimum) * ((1u << bits) - 1));
}

unsigned int DM4310MotorSetPosition(DM4310MotorInstance *motor, float position, float kp, float kd)
{
    if (!motor || !motor->motor_can_instance || !isfinite(position) || !isfinite(kp) ||
        !isfinite(kd) || fabsf(position) > motor->config.position_range ||
        kp < 0 || kp > 500 || kd < 0 || kd > 5)
        return 0;
    unsigned int p = DM4310Encode(position, -motor->config.position_range, motor->config.position_range, 16);
    unsigned int v = DM4310Encode(0, -motor->config.velocity_range, motor->config.velocity_range, 12);
    unsigned int k_p = DM4310Encode(kp, 0, 500, 12);
    unsigned int k_d = DM4310Encode(kd, 0, 5, 12);
    unsigned int t = DM4310Encode(0, -motor->config.torque_range, motor->config.torque_range, 12);
    unsigned char *data = motor->motor_can_instance->tx_buff;
    data[0] = p >> 8; data[1] = p;
    data[2] = v >> 4; data[3] = ((v & 15) << 4) | (k_p >> 8);
    data[4] = k_p; data[5] = k_d >> 4;
    data[6] = ((k_d & 15) << 4) | (t >> 8); data[7] = t;
    return CANTransmit(motor->motor_can_instance, 1);
}

unsigned int DM4310MotorGetFeedback(const DM4310MotorInstance *motor, DM4310Motor_Measure_s *feedback)
{
    if (!motor || !feedback)
        return 0;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *feedback = motor->measure;
    __set_PRIMASK(mask);
    float now = DWT_GetTimeline_ms();
    feedback->online = feedback->count && now - feedback->feedback_ms < 50;
    return 1;
}
