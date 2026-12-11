#ifndef FOLDING_H
#define FOLDING_H

/* 折叠请求，由 cmd 的独立消息发送。 */
typedef enum
{
    DUAL_STOP = 0,
    DUAL_DEPLOY = 1,
    DUAL_STOW = 2
} DualPitchRequest;

extern volatile unsigned int dual_pitch_state, dual_pitch_fault;
extern volatile float dual_pitch_position[2], dual_pitch_torque[2];
extern volatile float dual_pitch_raw_position[2];
extern volatile unsigned int dual_pitch_online[2], dual_pitch_motor_state[2];
extern volatile float dual_pitch_manual_target_deg;
extern volatile float dual_pitch_manual_position_ref[2], dual_pitch_manual_angle_error[2];
extern volatile float dual_pitch_manual_speed_ref[2], dual_pitch_manual_velocity[2];

void DualPitchInit(void);
unsigned int DualPitchManualTask(float target, unsigned int enabled, unsigned int request);

#endif
