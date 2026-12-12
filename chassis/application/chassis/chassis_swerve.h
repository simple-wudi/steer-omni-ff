#pragma once

#include "steering.h"
#include <stdint.h>

/* One bit per motor, ordered steer0, steer1, drive0, drive1. */
#define CHASSIS_SWERVE_ALL_MOTORS_ONLINE ((1u << (2u * STEERING_MODULE_CNT)) - 1u)

void ChassisSwerveInit(void);
void ChassisSwerveStop(void);
uint8_t ChassisSwerveMotorOnlineMask(void);
void ChassisSwerveUpdate(const Steering_In_s *command, float dt);
