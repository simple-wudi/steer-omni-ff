# 遥控器协议切换: DJI DBUS / SBUS / FlySky i-BUS

来源：HHU-FutureFlow/FF-s-Framework PR #5（提交 `3c73a30`）与 eager6630/steer-omni-ff
提交 `4ca198e`（"功能: 为底盘和云台加入DBUS与SBUS协议切换"）的移植版本。
保留了本仓库原有的 DBUS 鼠标 X 方向，没有迁入该提交里额外的方向反转。

## 开关位置

两个工程各有一份，改的是"实际接遥控器的板"那一份：

| 工程 | 文件 | 宏 |
| --- | --- | --- |
| 底盘 | `chassis/application/robot_def.h` | `REMOTE_CONTROL_PROTOCOL` |
| 云台 | `gimbal/application/robot_def.h` | `REMOTE_CONTROL_USE_SBUS` |

```c
// 底盘: 三选一
#define REMOTE_CONTROL_PROTOCOL 2   // 0=DJI DBUS, 1=SBUS, 2=FlySky i-BUS

// 云台: 上游兼容开关(0=DBUS, 1=SBUS)
#define REMOTE_CONTROL_USE_SBUS 0
```

`REMOTE_CONTROL_USE_SBUS=1` 在底盘里等价于 `REMOTE_CONTROL_PROTOCOL=1`（`remote_control.c`
里会强制把协议改写成 SBUS），置 0 时以 `REMOTE_CONTROL_PROTOCOL` 为准。
每次切换后必须重新编译并烧录对应工程。

## 线路格式（由 `RemoteControlInit()` 在注册 DMA 前设置）

| 协议 | 波特率 | 数据位 | 校验 | 停止位 | 帧长 | 电平极性 |
| --- | --- | --- | --- | --- | --- | --- |
| DJI DBUS | 100000 | 8 | even | 1 | 18 B | 反相（空闲低） |
| SBUS | 100000 | 8 | even | 2 | 25 B | 反相（空闲低） |
| FlySky i-BUS | 115200 | 8 | none | 1 | 32 B | 正相（空闲高） |

STM32 HAL 用 `UART_WORDLENGTH_9B` + `UART_PARITY_EVEN` 表达"8 个有效数据位 + 偶校验"。
`USARTConfigure()` 只改波特率/字长/校验/停止位，不动引脚、时钟、中断和 DMA 路由，
并拒绝修改已经注册过的串口（重复注册会 `while(1)` 报错）。

## 接收与监视

- 只接受完整帧；DBUS 靠 18 字节长度，SBUS 额外校验帧头 `0x0f` / 帧尾 `0x00`，
  i-BUS 校验帧头 `0x20 0x40` 与和校验。
- SBUS 的丢帧/失控标志（`b[23] & 0x0c`）会使数据清零并判离线。
- 摇杆统一映射到 `RC_ctrl_t`，范围 −660..660；SBUS/i-BUS 没有 DJI 的鼠标和键盘数据。
- VarScope 手动添加：`rc_online`、`rc_right_x`、`rc_right_y`、`rc_left_x`、
  `rc_left_y`、`rc_dial`、`rc_switch_left`、`rc_switch_right`。
- 底盘诊断用（排查"收不到"）：`rc_uart_events`、`rc_last_recv_size`、`rc_last_bytes`、
  `rc_ibus_valid_frames`、`rc_ibus_bad_frames`、`rc_diag_heartbeat`、`rc_pin_samples`、
  `rc_pin_pb7_high`、`rc_pin_pc11_high`、`rc_probe3_active`、`bsp_usart_error_count`。

## 通道映射

DBUS：CH0→右摇杆横向、CH1→右摇杆纵向、CH2→左摇杆横向、CH3→左摇杆纵向、
CH4/CH5→左右开关、CH6→拨轮。

SBUS / i-BUS：CH1→右摇杆横向、CH2→右摇杆纵向、CH3→左摇杆横向、CH4→左摇杆纵向、
CH5→左开关、CH6→右开关、CH7→拨轮（遥控器默认 AETR 时 CH2/CH3 与 DJI 习惯相反，
需要按实际遥控器核对方向和通道分配）。

## 接线要点（RoboMaster 开发板 C 型）

- DBUS 口 = `USART3` / `PC11`，板内**反相**，只吃 DBUS / SBUS 这类反相电平。
- i-BUS 是正相电平，必须接正相串口：`USART1` 的 `PB7`（当前底盘工程用这个），
  或 `UART2` 的 `PA3`。
- 只改代码不改接线，或只改接线不改代码，都会 `rc_online = 0`。

## 验证

- 底盘：无诊断计数时 DBUS / SBUS / i-BUS 三种配置均编译通过；
  以 `rc_uart_events` / `rc_last_bytes` 判断"线上有没有数据"，以帧计数判断协议是否选对。
- 云台：DBUS / SBUS 两种配置编译通过。
- 实物遥控测试：切换后未做完整上车验证，接上电机前先看 VarScope 的 `rc_online` 和摇杆值。

## 拨杆语义（CHASSIS_BOARD 直控, 见 chassis/application/chassis/chassis.c 的 ChassisRemoteSet()）

| 拨杆 | 通道 | 作用 |
|---|---|---|
| 右摇杆 水平 | CH1 | x 前进/后退, 满杆 ±3000 mm/s, 死区 ±40 |
| 右摇杆 竖直 | CH2 | y 左右横移 |
| 左摇杆 水平/竖直 | CH3 / CH4 | 不参与（
c_left_x/y 只作监视） |
| SWA | CH5 | 不参与（
c_switch_left 只作监视） |
| SWB | CH6 | 不参与（
c_switch_right 只作监视） |
| **SWC（三档）** | **CH7** | **模式选择：上=0 零力 / 中=1 小陀螺 / 下=2 纯平移** |

模式值是 chassis_mode_e 的原值，直接看 chassis_debug_mode 即可（0/1/2）。
SWC 不在 CH7 时，改 chassis.c 里的 REMOTE_MODE_SWITCH_CH（5/6/7）。
原来的 dial>300 急停锁存 已删除：档位 0 本身就是零力，两级急停会互相打架。
