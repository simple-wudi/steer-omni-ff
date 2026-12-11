#include "remote_control.h"
#include "robot_def.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#if RC_PROBE_USART3
#include "usart.h" // huart3: C 板 DBUS 口(PC11), 仅用于端口探测
#endif

#if REMOTE_CONTROL_USE_SBUS
/* 兼容上游的 DBUS/SBUS 开关: REMOTE_CONTROL_USE_SBUS=1 时强制按 SBUS 解析,
 * 与 REMOTE_CONTROL_PROTOCOL=1 等价(说明见仓库根目录 REMOTE_CONTROL_SWITCH.md)。 */
#undef REMOTE_CONTROL_PROTOCOL
#define REMOTE_CONTROL_PROTOCOL 1
#endif

#if REMOTE_CONTROL_PROTOCOL == 1
#define REMOTE_CONTROL_FRAME_SIZE 25u
#elif REMOTE_CONTROL_PROTOCOL == 2
#define REMOTE_CONTROL_FRAME_SIZE 32u
#else
#define REMOTE_CONTROL_FRAME_SIZE 18u
#endif

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
// Global scalar telemetry, independent of chassis test modes.
volatile int16_t rc_right_x, rc_right_y, rc_left_x, rc_left_y, rc_dial;
volatile unsigned int rc_switch_left, rc_switch_right, rc_online;
/* rc_online 的两个判据拆开: 1=收到过合法帧, 2=daemon 没超时(100ms) */
volatile unsigned int rc_dbg_received, rc_dbg_daemon;

/* ---------------- 接收链路诊断计数器 (VarScope 里直接看) -------------------
 * rc_uart_events    : 遥控器串口每产生一次 DMA/IDLE 事件 +1 (半帧、错帧也计)
 * rc_last_recv_size : 最近一次事件的字节数
 * rc_last_bytes     : 最近一次事件的前 4 字节 (b0<<24|b1<<16|b2<<8|b3)
 * rc_ibus_valid_frames / rc_ibus_bad_frames : 流式解析里校验通过/失败的 32 字节帧
 *
 * 判读:
 *   rc_uart_events 不涨            -> 线上根本没有电平跳变: 端口/引脚/供电/接收机没输出
 *   events 涨但 rc_last_bytes 恒为 0 或全 0xFF/0xFE -> 极性或波特率不对(反相线/接错脚)
 *   events 涨, size=32, bad_frames 涨 -> 帧头/校验不匹配: 线上不是 i-BUS
 *   valid_frames 涨而 rc_online=0   -> 去看 daemon (10 * 10ms = 100ms 超时)
 * ------------------------------------------------------------------------ */
volatile uint32_t rc_uart_events, rc_last_recv_size, rc_last_bytes;
volatile uint32_t rc_ibus_valid_frames, rc_ibus_bad_frames;

/* 引脚电平采样: 串口一个字节都收不到时, 用它判断"线上到底有没有电平/跳变" */
volatile uint32_t rc_diag_heartbeat, rc_pin_samples, rc_pin_pb7_high, rc_pin_pc11_high;

void RemoteControlPinProbe(void)
{
    ++rc_diag_heartbeat;
    ++rc_pin_samples;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) != GPIO_PIN_RESET)
        ++rc_pin_pb7_high;   // PB7  = USART1_RX
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11) != GPIO_PIN_RESET)
        ++rc_pin_pc11_high;  // PC11 = USART3_RX (C 板 DBUS 口)
}

#if RC_PROBE_USART3
/* 端口探测: 固件同时在 USART3(C 板 DBUS 口, PC11) 上抓包, 用来判断接收机到底插在哪个口。
 * 只做计数, 不解析, 不影响遥控器本身的接收。 */
volatile uint32_t rc_probe3_events, rc_probe3_last_size, rc_probe3_last_bytes;
volatile uint32_t rc_probe3_active, rc_probe3_cfg_rc;
static USARTInstance *rc_probe3_instance;

static void RcProbe3Callback(void)
{
    if (rc_probe3_instance == NULL) return; // DMA 可能在 USARTRegister 返回前就收到第一个字节
    const uint8_t *b = rc_probe3_instance->recv_buff;
    const uint16_t size = rc_probe3_instance->recv_size;
    ++rc_probe3_events;
    rc_probe3_last_size = size;
    rc_probe3_last_bytes = size > 3 ? ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                                          ((uint32_t)b[2] << 8) | (uint32_t)b[3]
                                    : 0;
}
#endif

static void RemoteControlUpdateMonitor(uint8_t online)
{
    rc_online = online;
    rc_right_x = online ? rc_ctrl[TEMP].rc.rocker_r_ : 0;
    rc_right_y = online ? rc_ctrl[TEMP].rc.rocker_r1 : 0;
    rc_left_x = online ? rc_ctrl[TEMP].rc.rocker_l_ : 0;
    rc_left_y = online ? rc_ctrl[TEMP].rc.rocker_l1 : 0;
    rc_dial = online ? rc_ctrl[TEMP].rc.dial : 0;
    rc_switch_left = online ? rc_ctrl[TEMP].rc.switch_left : 0;
    rc_switch_right = online ? rc_ctrl[TEMP].rc.switch_right : 0;
}

static uint8_t rc_received = 0;
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
#if REMOTE_CONTROL_PROTOCOL == 0
static void RectifyRCjoystick()
{
    for (uint8_t i = 0; i < 5; ++i)
        if (abs(*(&rc_ctrl[TEMP].rc.rocker_l_ + i)) > 660)
            *(&rc_ctrl[TEMP].rc.rocker_l_ + i) = 0;
}

#endif

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
#if REMOTE_CONTROL_PROTOCOL == 1
// SBUS decoder: raw channels are packed as 11-bit values.
static int16_t SbusAxis(const uint8_t *b, unsigned channel)
{
    unsigned bit = channel * 11, byte = 1 + bit / 8, shift = bit % 8;
    unsigned packed = b[byte] | ((unsigned)b[byte + 1] << 8);
    if (shift > 5) packed |= (unsigned)b[byte + 2] << 16;
    int raw = (int)((packed >> shift) & 0x7ff) - 1024;
    int value = raw * 660 / (raw < 0 ? 784 : 783);
    return value > 660 ? 660 : value < -660 ? -660 : value;
}

static uint8_t SbusSwitch(int16_t value)
{
    return value < -220 ? RC_SW_UP : value > 220 ? RC_SW_DOWN : RC_SW_MID;
}

static void sbus_to_rc(const uint8_t *b)
{
    memset(&rc_ctrl[TEMP], 0, sizeof(RC_ctrl_t));
    rc_ctrl[TEMP].rc.rocker_r_ = SbusAxis(b, 0);
    rc_ctrl[TEMP].rc.rocker_r1 = SbusAxis(b, 1);
    rc_ctrl[TEMP].rc.rocker_l_ = SbusAxis(b, 2);
    rc_ctrl[TEMP].rc.rocker_l1 = SbusAxis(b, 3);
    rc_ctrl[TEMP].rc.switch_left = SbusSwitch(SbusAxis(b, 4));
    rc_ctrl[TEMP].rc.switch_right = SbusSwitch(SbusAxis(b, 5));
    rc_ctrl[TEMP].rc.dial = SbusAxis(b, 6);
    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t));
}
#elif REMOTE_CONTROL_PROTOCOL == 2
#define IBUS_FRAME_SIZE 32u
#define IBUS_CHANNEL_COUNT 14u
#define IBUS_MIN_US 1000u
#define IBUS_MAX_US 2000u
#define IBUS_CENTER_US 1500u

static uint16_t IbusChecksum(const uint8_t *frame)
{
    uint16_t checksum = 0xFFFFu;
    for (uint8_t i = 0; i < 30u; ++i)
        checksum = (uint16_t)(checksum - frame[i]);
    return checksum;
}

static uint8_t IbusFrameValid(const uint8_t *frame)
{
    uint16_t received = (uint16_t)frame[30] | ((uint16_t)frame[31] << 8);
    return frame[0] == 0x20u && frame[1] == 0x40u &&
           received == IbusChecksum(frame);
}

static int16_t IbusAxis(const uint8_t *frame, uint8_t channel)
{
    uint16_t raw = (uint16_t)frame[2u + channel * 2u] |
                   ((uint16_t)frame[3u + channel * 2u] << 8);
    int32_t centered = (int32_t)raw - (int32_t)IBUS_CENTER_US;
    if (centered > (int32_t)(IBUS_MAX_US - IBUS_CENTER_US))
        centered = (int32_t)(IBUS_MAX_US - IBUS_CENTER_US);
    if (centered < -(int32_t)(IBUS_CENTER_US - IBUS_MIN_US))
        centered = -(int32_t)(IBUS_CENTER_US - IBUS_MIN_US);
    return (int16_t)(centered * 660 / 500);
}

static uint8_t IbusSwitch(uint16_t raw)
{
    if (raw < 1250u) return RC_SW_UP;
    if (raw > 1750u) return RC_SW_DOWN;
    return RC_SW_MID;
}

static void ibus_to_rc(const uint8_t *frame)
{
    memset(&rc_ctrl[TEMP], 0, sizeof(RC_ctrl_t));
    rc_ctrl[TEMP].rc.rocker_r_ = IbusAxis(frame, 0);
    rc_ctrl[TEMP].rc.rocker_r1 = IbusAxis(frame, 1);
    rc_ctrl[TEMP].rc.rocker_l_ = IbusAxis(frame, 2);
    rc_ctrl[TEMP].rc.rocker_l1 = IbusAxis(frame, 3);
    rc_ctrl[TEMP].rc.switch_left = IbusSwitch((uint16_t)frame[10] | ((uint16_t)frame[11] << 8));
    rc_ctrl[TEMP].rc.switch_right = IbusSwitch((uint16_t)frame[12] | ((uint16_t)frame[13] << 8));
    rc_ctrl[TEMP].rc.dial = IbusAxis(frame, 6);
    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t));
}

static uint8_t ibus_stream_frame[IBUS_FRAME_SIZE];
static uint8_t ibus_stream_length;

static uint8_t IbusConsume(const uint8_t *data, uint16_t size)
{
    uint8_t got_frame = 0;
    for (uint16_t i = 0; i < size; ++i) {
        if (ibus_stream_length < IBUS_FRAME_SIZE)
            ibus_stream_frame[ibus_stream_length++] = data[i];
        if (ibus_stream_length == IBUS_FRAME_SIZE) {
            if (IbusFrameValid(ibus_stream_frame)) {
                ibus_to_rc(ibus_stream_frame);
                ++rc_ibus_valid_frames;
                got_frame = 1;
                ibus_stream_length = 0;
            } else {
                ++rc_ibus_bad_frames;
                memmove(ibus_stream_frame, ibus_stream_frame + 1, IBUS_FRAME_SIZE - 1);
                --ibus_stream_length;
            }
        }
    }
    return got_frame;
}
#else
static void dbus_to_rc(const uint8_t *sbus_buf)
{
    // 摇杆,直接解算时减去偏置
    rc_ctrl[TEMP].rc.rocker_r_ = ((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET;                              //!< Channel 0
    rc_ctrl[TEMP].rc.rocker_r1 = (((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 1
    rc_ctrl[TEMP].rc.rocker_l_ = (((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET; //!< Channel 2
    rc_ctrl[TEMP].rc.rocker_l1 = (((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET;                       //!< Channel 3
    rc_ctrl[TEMP].rc.dial = ((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07FF) - RC_CH_VALUE_OFFSET;                                 // 左侧拨轮
    RectifyRCjoystick();
    // 开关,0左1右
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< Switch right
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< Switch left

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    *(uint16_t *)&rc_ctrl[TEMP].key[KEY_PRESS] = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
}

#endif

static void RemoteControlRxCallback(void)
{
    if (rc_usart_instance == NULL) return; // DMA 可能在 USARTRegister 返回前就收到第一个字节
    const uint8_t *b = rc_usart_instance->recv_buff;
    const uint16_t size = rc_usart_instance->recv_size;

    // 先记录"线上到底有没有数据",再谈解析,否则解析失败时什么都看不到
    ++rc_uart_events;
    rc_last_recv_size = size;
    rc_last_bytes = size > 3 ? ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                                   ((uint32_t)b[2] << 8) | (uint32_t)b[3]
                             : 0;

#if REMOTE_CONTROL_PROTOCOL == 1
    if (size != REMOTE_CONTROL_FRAME_SIZE) return;
    if (b[0] != 0x0f || b[24] != 0x00) return;
    if (b[23] & 0x0c) {
        RemoteControlUpdateMonitor(0);
        rc_received = 0;
        memset(rc_ctrl, 0, sizeof(rc_ctrl));
        return;
    }
    sbus_to_rc(b);
#elif REMOTE_CONTROL_PROTOCOL == 2
    // i-BUS 一帧固定 32 字节,但 DMA/IDLE 可能把它切成几段,交给流式解析器拼帧
    if (IbusConsume(b, size) == 0) return;
#else
    if (size != REMOTE_CONTROL_FRAME_SIZE) return;
    dbus_to_rc(b);
#endif
    RemoteControlUpdateMonitor(1);
    rc_received = 1;
    DaemonReload(rc_daemon_instance);
}

static void RCLostCallback(void *id)
{
    RemoteControlUpdateMonitor(0);
    rc_received = 0;
    memset(rc_ctrl, 0, sizeof(rc_ctrl)); // 清空遥控器数据
    USARTServiceInit(rc_usart_instance); // 尝试重新启动接收
    LOGWARNING("[rc] remote control lost");
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    // Protocol owns line format; CubeMX owns pins, clock, IRQ and RX DMA.
#if REMOTE_CONTROL_PROTOCOL == 1
    const uint32_t baud_rate = 100000u;
    const uint32_t word_length = UART_WORDLENGTH_9B;
    const uint32_t parity = UART_PARITY_EVEN;
    const uint32_t stop_bits = UART_STOPBITS_2;
#elif REMOTE_CONTROL_PROTOCOL == 2
    const uint32_t baud_rate = 115200u;
    const uint32_t word_length = UART_WORDLENGTH_8B;
    const uint32_t parity = UART_PARITY_NONE;
    const uint32_t stop_bits = UART_STOPBITS_1;
#else
    const uint32_t baud_rate = 100000u;
    const uint32_t word_length = UART_WORDLENGTH_9B;
    const uint32_t parity = UART_PARITY_EVEN;
    const uint32_t stop_bits = UART_STOPBITS_1;
#endif
    if (USARTConfigure(rc_usart_handle, baud_rate, word_length,
                       parity, stop_bits) != HAL_OK) {
        Error_Handler();
        return NULL;
    }
    USART_Init_Config_s conf = {0};
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE;

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线,遥控器的接收频率实际上是1000/14Hz(大约70Hz)
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);
    // Register last: DMA callbacks now have a valid daemon instance.
    rc_usart_instance = USARTRegister(&conf);

#if RC_PROBE_USART3
    // 只做诊断: 在 DBUS 口(USART3/PC11)上额外挂一个监听实例, 用 rc_probe3_* 观察
    if (rc_usart_handle == &huart3) {
        rc_probe3_active = 2u; // 主串口本身就是 huart3, 不需要额外探针
    } else {
        rc_probe3_cfg_rc = (uint32_t)USARTConfigure(&huart3, 115200u, UART_WORDLENGTH_8B,
                                                    UART_PARITY_NONE, UART_STOPBITS_1);
        if (rc_probe3_cfg_rc == (uint32_t)HAL_OK) {
            USART_Init_Config_s probe_conf = {0};
            probe_conf.module_callback = RcProbe3Callback;
            probe_conf.usart_handle = &huart3;
            probe_conf.recv_buff_size = 64u;
            rc_probe3_instance = USARTRegister(&probe_conf);
            rc_probe3_active = (rc_probe3_instance != NULL) ? 1u : 0u;
        }
    }
#endif

    rc_init_flag = 1;
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    /* 把两个判据拆开暴露出来: 只看 rc_online 分不清是"没收到帧"还是"daemon 超时" */
    rc_dbg_received = rc_received ? 1u : 0u;
    if (!rc_init_flag || rc_daemon_instance == NULL)
    {
        rc_dbg_daemon = 0u;
        return 0;
    }
    rc_dbg_daemon = DaemonIsOnline(rc_daemon_instance) ? 1u : 0u;
    return rc_received && (uint8_t)rc_dbg_daemon;
}