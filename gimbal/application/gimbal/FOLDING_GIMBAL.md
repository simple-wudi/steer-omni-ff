# 折叠双 Pitch 云台

## 文件与控制路径

- `gimbal.c`：双 DM4310 的展开/收回流程、反馈选择、滑模力矩计算及机构保护，直接由 GimbalInit/GimbalTask 调用。
- `modules/motor/DMmotor/dm4310.c/.h`：电机实例、CAN1 反馈解析、MIT 使能/失能与力矩打包、反馈快照；不自动使能或重设编码器零点，不创建任务。
- `gimbal.h`：展开、收回、停止请求及状态、观测变量。
- `gimbal.c` 内的 `dual_pitch_config`：带中文注释的电机 ID、编码范围、关节限位、动作位置及两轴滑模参数。
- `modules/algorithm/smc.c/.h`：线性/平滑终端滑模，无积分；MIT 内部 Kp、Kd 为零。

未移入单电机测试、串口测试、120 度循环转动程序。未改动 BSP、HAL、CubeMX 和遥控器映射。原 GM6020 Pitch 已由双 DM4310 替换，不保留类型切换分支。Yaw 通信保持原有设计。

## 当前配置

本工程直接使用双 Pitch，结构体中的三个确认字段均为 0，关节位置仍为待标定的 0，因此不会使能双轴。编译通过不代表完成机械调试。

两轴接 CAN1，展开轴配置为 Slave=0x002、Master=0x008（电机端已修改）；小 Pitch Slave=0x012、Master=0x009。这些是配置建议，不会写入电机。位置/速度/力矩编码范围为 ±12.5 rad、±30 rad/s、±10 N·m，须核对两台驱动设置。

## 启用前

1. 实测两轴电机侧 MIN/MAX、展开轴 STOW/DEPLOY、小 Pitch PARK。
2. 标定死点前 APPROACH 和退出死点的 EXIT，均严格处于 STOW 与 DEPLOY 之间。
3. 确认小 Pitch 处于 PARK 时，整个连杆路径无干涉。
4. 核对 IMU 固定在瞄准末端，Pitch 为度、Gyro[0] 为 rad/s，方向由 dual_pitch_config.aim_direction 配置。
5. 核实电机 ID、MIT 模式和编码范围后，再将 dual_pitch_config.hardware_confirmed、park_path_confirmed、motor_confirmed 设为 1。

## 应用层请求

```c
#include "gimbal.h"
DualPitchSetRequest(DUAL_DEPLOY); // 展开
DualPitchSetRequest(DUAL_STOW);   // 收回
DualPitchSetRequest(DUAL_STOP);   // 停止并失能
```

没有自动展开，也没有新增遥控器开关映射。还需原云台处于非零力模式且 IMU 就绪；零力或停止会清除请求，恢复后需重新请求。故障锁存，排故后复位。

展开：小轴避让 → 大轴 APPROACH → 低速进入 DEPLOY → 工作瞄准。
收回：小轴避让 → 在展开位附近时低速 EXIT → STOW → 主动保持。
各过渡点要求两轴到位且低速持续 200 ms。工作时展开轴用电机反馈保持，小 Pitch 用末端 IMU 姿态/角速度闭环；其他阶段两轴用电机反馈。未实现连杆几何映射或重力补偿。

## 观测与故障

数组下标 0=展开轴、1=瞄准轴：dual_pitch_position（rad）、dual_pitch_torque（指令 N·m）、dual_pitch_online。流程变量为 dual_pitch_state、dual_pitch_fault。

状态：0 停止、1 等待使能反馈、2 接近展开位、3 工作瞄准、4 小轴避让、5 折叠、6 收纳保持、7 故障、8 低速进入死点、9 低速退出死点。

故障：1 配置未确认/非法、2 控制周期异常、3 IMU 无效、4 电机离线/未使能、5 电机故障或温度达到 60℃、6 关节越界/反馈无效、7 阶段超时、8 CAN 发送失败、9 工作时展开轴偏离展开位置。

两轴运动力矩默认各限 0.15 N·m，变化率各 0.6 N·m/s；工作时展开轴保持力矩另限 0.05 N·m。参考限速不等于实际速度保护，参数需随实际负载整定。编码器到位不能证明机械自锁，故收纳与展开均不自动断力。

## 分层后的控制路径

GimbalTask → 折叠状态机与滑模计算 → DM4310MotorSetTorque → BSP CAN。CAN 接收 → DM4310MotorDecode → DM4310MotorGetFeedback → 云台控制。

旧 dmmotor.c/.h 保留原样，双 Pitch 使用新的 DM4310Motor 接口，避免旧驱动的自动使能、清零和独立任务影响当前行为。应用层保留限位、温度、超时和停止重试；驱动层负责协议校验、输出限幅与收发。dual_pitch_position 现在在云台周期内从反馈快照更新，最多相差一个云台控制周期。

## 结构体调参入口

配置位于 gimbal.c 的 static const DualPitch_Config_s dual_pitch_config 初始化处，修改后需要重新编译、烧录。

- axis[0]：展开轴；axis[1]：瞄准轴。
- axis[i].tx_id/rx_id：电机命令/反馈 ID。
- axis[i].min_angle/max_angle：电机侧关节限位，rad。
- axis[i].smc：滑模参数，其中 max_torque 同时用于驱动输出限幅。
- axis[i].torque_slew：力矩变化率上限，N·m/s。
- fold_stow/deploy/approach/exit、aim_park：折叠与避让动作位置，rad。
- position_range/velocity_range/torque_range：电机协议编码范围。
- hardware_confirmed/park_path_confirmed/motor_confirmed：原有人工确认锁，值和作用不变，均不是模式选择开关。

折叠云台的 DUAL_* 配置宏已从 robot_def.h 移除；DUAL_STOP/DEPLOY/STOW 是请求枚举，不是配置宏。

小 Pitch 参数更新：按上位机截图配置命令 CAN ID=0x012、反馈 MASTER ID=0x009，MIT 模式、24 V、CAN 1 Mbps。截图中的输出位置 -1.0395 rad 是当时位置，不作为避让位或机械限位；Imax、零偏及电阻电感等保留在电机驱动器内。编码范围仍需另行确认，三个确认字段保持 0。

大 Pitch 参数更新：DM4310、驱动 V4、固件 7020、24 V、CAN 1 Mbps、MIT 模式；截图 CAN ID 为 0x002；MASTER ID 已改为 0x008。代码使用 axis[0].rx_id=0x008；小 Pitch 保持 0x012/0x009。输出位置 -1.4651 rad 不是标定限位，Mechanical Offset=0 也不作为机构零点。
