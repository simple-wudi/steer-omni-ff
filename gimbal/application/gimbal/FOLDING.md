# 三轴折叠云台：CAN1、SBUS、PID 与标定说明

## 1. 本次接线和必须同步修改的电机ID
三个4310均接云台板CAN1，总线波特率1Mbps，仍使用MIT模式。
底盘不再负责Yaw，不再使用原Yaw 0x350/0x351板间报文。
|电机|CAN ID 命令|MASTER ID 反馈|
|---|---|---|
|Yaw|0x001|0x000|
|大Pitch|0x002|0x008|
|小Pitch|0x012|0x009|

重要：大Pitch原MASTER ID=0x001，与Yaw命令0x001冲突。
必须先单独连接大Pitch，在DM上位机把MASTER ID改为0x008，
写入并读回确认，再按驱动器要求重启复读，之后才能接入三轴总线。
仅修改代码不会修改电机内部ID。不能三个电机还用旧ID就直接试转。
Yaw保持用户截图的ID，无需改Yaw ID。三个ID对没有互相重用的命令/反馈ID。
编码范围均为±12.5rad、±30rad/s、±10N·m。
上位机截图KT_OUT曾显示0：本次不写电机寄存器；如无力矩响应，应复读并核实匹配固件的参数，勿猜填力矩常数。

## 2. 文件职责
- folding.c/.h：Pitch电机实例、机械角统一、折叠状态机、同步轨迹、折叠PID和统一Pitch输出/保护。
- yaw_control.c/.h：Yaw电机实例，直接使用本板IMU，工作/归中两套PID，启停和反馈保护。
- gimbal.c/.h：沿用原应用Init/Task入口、IMU和消息收发，工作态小Pitch PID，调度Yaw和折叠模块。
- cmd/robot_cmd.c：SBUS摇杆/开关映射，发布gimbal_cmd和独立fold_cmd消息。
- chassis/application/gimbal/gimbal.c：只保留原任务入口的空实现，不注册电机，不发送旧Yaw命令。
- 两套robot_def.h删除已不使用的Yaw板间消息类型；底盘运动、发射控制的CAN协议未改变。
- 不改BSP/HAL/CubeMX，不打开测试单电机分支，不设置驱动器编码器零点。

## 3. 启用与遥控器映射
两套REMOTE_CONTROL_USE_SBUS均为1；Yaw confirmed=1，两个Pitch原有确认字段保持1。
这表示允许按遥控流程使能，不是上电无条件带力。
|输入|作用|
|---|---|
|CH3/CH4 左摇杆|底盘平移|
|CH1 右摇杆横向|Yaw左右，满杆目标15度/秒|
|CH2 右摇杆纵向|展开就绪后小Pitch抬头/低头，满杆目标10度/秒|
|CH9 / SwC 左侧三段开关下档|同步展开|
|CH9 / SwC 左侧三段开关上档|Yaw先归中，再同步收起|
|CH9 / SwC 左侧三段开关中档|三个电机失能|
|CH8 / SwB 右侧两段开关上档|三个电机失能，拨轮回中后可复位遥控急停锁存|
|CH8 / SwB 右侧两段开关下档|允许控制，沿用原底盘旋转模式|
|CH5 / VrA 旋钮正向>300|急停，优先于CH8复位|
|接收器离线|三个电机停止并失能|

首次测试建议CH8 / SwB下档允许控制；CH9 / SwC中档和CH8 / SwB上档都会失能。
失能不能当成承重机械刹车；机构失能是否下坠必须确认。
CH5 / VrA负向原有摩擦轮/发射用途保留，测试云台时保持旋钮中位。
摇杆有30/660死区，用实际任务dt积分目标，回中保持当前位置目标。
sbus_gimbal_config中yaw_direction/pitch_direction改为-1可反转手感，不改变电机闭环方向。
电机力矩正方向与IMU反馈正方向必须另外核实，不能用摇杆反向掩盖正反馈问题。
非WORKING状态不积累摇杆目标；折叠期间忽略普通Yaw/Pitch摇杆，Yaw归中优先。
当前小Pitch保留编码器反馈，没有恢复此前用户停用的IMU水平跟随。
进入工作态锁存当前位置，随后按俯仰命令增量控制，仍受原命令和编码器范围限制。

启动顺序：
1. 接收器在线，IMU就绪，CH8 / SwB下档、CH9 / SwC下档或上档。
2. 两个Pitch发送使能和零力矩，等待两台state=1的新反馈。
3. 确认大Pitch反馈0x008/小Pitch反馈0x009后，才给Yaw发送使能和零力矩。
4. Yaw反馈0x000在线且state=1后，三轴就绪才开始轨迹。
缺少任何一台反馈，不会越过启动检查。启动上限1秒，运动上限15秒。
故障锁存后当前需复位控制器，不能靠来回拨动CH9清除折叠故障。
只可在机构可控和输入开关安全时复位。

## 4. 独立PID和初始小参数
MIT报文的Kp/Kd始终为0，仅发送STM32算出的力矩。
|用途|位置环Kp/Ki/Kd|速度环Kp/Ki/Kd|速度限幅|力矩限幅|
|---|---|---|---|---|
|大Pitch折叠/保持|3/0/0|0.2/0/0|0.35rad/s|0.2N·m|
|小Pitch折叠/收起保持|3/0/0|0.2/0/0|0.35rad/s|0.2N·m|
|小Pitch工作|3/0/0|0.2/0/0|0.35rad/s|0.2N·m|
|Yaw工作|3/0/0|0.2/0/0|0.35rad/s|0.2N·m|
|Yaw归中/收起保持|3/0/0|0.2/0/0|0.35rad/s|0.2N·m|

位置环rad->rad/s，速度环rad/s->N·m。
参数和历史独立，初值相同；当前Ki/Kd均为0，不用积分和微分。
0.35rad/s约20度/秒；折叠参考joint_speed=0.30rad/s约17度/秒。
这是按用户要求降低的初值，不保证能克服真实负载或精确保持；动作超时不能简单删除保护。
调参位置：
- folding.c: fold_controller_config[0/1]
- gimbal.c: pitch_angle_config / pitch_speed_config
- yaw_control.c: yaw_angle_config / yaw_speed_config
- yaw_control.c: yaw_home_angle_config / yaw_home_speed_config
驱动torque_limit是另一道硬限幅，升高PID MaxOut时需同时检查该限幅，不能只改PID。
目前所有新STM32闭环都未经过实物完整整定。

## 5. 独立折叠状态机
0 OFF：三轴请求失能。
1 STARTING：等待三轴新的使能反馈，不运行折叠轨迹。
2 DEPLOYING：两个Pitch共用进度同步展开。
3 WORKING：大Pitch保持展开位置，小Pitch接受摇杆，Yaw接受摇杆。
4 YAW_RETURN：先保持两个Pitch当前角度，强制Yaw回相对底盘的原位。
5 FOLDING：Yaw归中稳定后，两个Pitch同步收起。
6 STOWED：保持收起位置，Yaw持续归中。
7 FAULT：停止两台Pitch，并撤销Yaw使能。
展开到位要求轨迹走完、两轴位置到窗内、两轴速度小于0.05rad/s连续200ms。
Yaw回位要求误差不超过2度、角速度小于0.05rad/s连续200ms。
收起/收起保持期间Yaw偏离超过5度或失联则停止。
Yaw原位暂取上电后首次有效电机反馈，需在可安全折叠的朝向上电；
该方案不能代替正式机械安全零位标定。最近一圈归中不保证线束路径安全。

## 6. 保留的机械标定
|项目|rad|
|---|---|
|大Pitch收起/展开|-3.90 / -1.37|
|大Pitch软件范围|-4.00 .. -1.21|
|大Pitch展开到位窗口|-1.45 .. -1.36|
|小Pitch收起/展开|1.044 / 2.14|
|小Pitch全行程范围|0.83 .. 2.91|
|小Pitch展开到位窗口|2.10 .. 2.16|
收起位置窗口为各目标±0.01rad，低速持续200ms。
大Pitch工作偏离展开位置超过0.10rad停止。
完全收起重启后大Pitch原始角可能约+2.38rad：
FoldingMapPosition加减整数个2pi映射到已标定范围，得到约-3.903rad。
PID、轨迹和保护统一使用机械角。小Pitch合法角不变。
找不到唯一范围内等效角仍报fault6，不扩大限位、不强制夹角度，不写电机零点。
calibration_mode=1显示原始角；正常运行显示机械角，原始值另保留。
若机构多圈传动中同一单圈角对应不同机械姿态，此算法不替代原点传感器。

## 7. 仍需机械实测
- Yaw正式安全原位、扭矩/IMU反馈方向、左右限位和线束允许角度，必要时重新标定底盘跟随对正值。
- 大Pitch MASTER ID实际改为0x008并读回，不只是改源码。
- 两个Pitch整段同步展开/反向收起轨迹的避碰与死点脱离路径。
- 小Pitch展开后的独立工作安全范围；0.83..2.91是全行程保护，不等于已验证的工作范围。
- 带载速度、所需力矩、温升、失能下坠与断电行为。
- 到位窗口、低速阈值、200ms保持和超时的实际合理性。
- 若后续做IMU水平稳定/重力补偿，再标定IMU轴向、水平零位、连杆角度关系、质量质心等。
现有机械端点已经填入，不应因大Pitch跨圈问题重复重设电机零点。

## 8. VarScope与验证
使用云台新ELF监视，不再在底盘ELF找Yaw变量：
- yaw_debug_online / yaw_debug_state / yaw_debug_enable / yaw_debug_fault / yaw_debug_torque
- yaw_debug_angle_pid_* / yaw_debug_speed_pid_*
- dual_pitch_online[0/1] / dual_pitch_motor_state[0/1]：1表示驱动使能状态
- dual_pitch_raw_position[0/1] / dual_pitch_position[0/1] / dual_pitch_torque[0/1]
- dual_pitch_state / dual_pitch_fault / sync_progress / arrival_hold_ms
- fold_yaw_home / fold_yaw_error / fold_yaw_home_valid
- rc_online / rc_left_x / rc_left_y / rc_switch_left / rc_switch_right

折叠故障：1配置、2周期、3数值、4Pitch使能/反馈、5驱动/过温、
6机械角范围、7动作超时、8CAN发送、9大Pitch展开保持偏差、10Yaw就绪/反馈/归中异常。
Yaw故障：1输入数值、2使能超时、3发送/计算、4运行反馈/温度、5初始化。

当前只编译与源码/符号检查，未烧录、未验证真实转向、负载、避碰或发射功能。
如底盘仍运行旧的Yaw固件，应同时更新到底盘新固件以移除旧控制路径。
