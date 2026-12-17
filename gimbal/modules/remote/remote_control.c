#include "remote_control.h"
#include "robot_def.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#if REMOTE_CONTROL_USE_SBUS
#define REMOTE_CONTROL_FRAME_SIZE 25u
#define SBUS_SPIN_CHANNEL_INDEX 9u // CH10, assigned to SwD on the transmitter
#else
#define REMOTE_CONTROL_FRAME_SIZE 18u
#endif

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
// Global scalar telemetry, independent of chassis test modes.
volatile int16_t rc_right_x, rc_right_y, rc_left_x, rc_left_y, rc_dial;
volatile unsigned int rc_switch_left, rc_switch_right, rc_switch_spin, rc_online;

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
    rc_switch_spin = online ? rc_ctrl[TEMP].rc.switch_spin : 0;
}

static uint8_t rc_received = 0;
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

/* 图传链路(VT13/VT03)数据帧实例, 独立于 SBUS, 单例 */
static USARTInstance *remote_data_usart_instance;
static DaemonInstance *remote_data_daemon_instance;
static uint8_t remote_data_init_flag = 0;
static uint8_t remote_data_last_fn_1 = 0;
static uint8_t remote_data_last_fn_2 = 0;
static uint8_t remote_data_last_trigger = 0;
static uint8_t remote_data_right_switch = RC_SW_MID;

/**
 * @brief 矫正遥控器摇杆的值,超过660或者小于-660的值都认为是无效值,置0
 *
 */
#if !REMOTE_CONTROL_USE_SBUS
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
#if REMOTE_CONTROL_USE_SBUS
// FS-i6x/iA6B: nominal raw range 240..1807, centre 1024.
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
    rc_ctrl[TEMP].rc.rocker_r_ = SbusAxis(b, 0);  // CH1: 右摇杆横向
    rc_ctrl[TEMP].rc.rocker_r1 = SbusAxis(b, 1);  // CH2: 右摇杆纵向
    rc_ctrl[TEMP].rc.rocker_l_ = SbusAxis(b, 3);  // CH4: 左摇杆横向
    rc_ctrl[TEMP].rc.rocker_l1 = SbusAxis(b, 2);  // CH3: 左摇杆纵向
    rc_ctrl[TEMP].rc.switch_left = SbusSwitch(SbusAxis(b, 8)); // CH9 / SwC，三段左开关
    rc_ctrl[TEMP].rc.switch_right = SbusSwitch(SbusAxis(b, 7)); // CH8 / SwB
    rc_ctrl[TEMP].rc.switch_spin = SbusSwitch(SbusAxis(b, SBUS_SPIN_CHANNEL_INDEX));
    rc_ctrl[TEMP].rc.dial = SbusAxis(b, 4); // CH5 / VrA
    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t));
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
    rc_ctrl[TEMP].rc.switch_right = ((sbus_buf[5] >> 4) & 0x0003);     //!< CH8 / SwB
    rc_ctrl[TEMP].rc.switch_left = ((sbus_buf[5] >> 4) & 0x000C) >> 2; //!< DBUS左开关

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = -(sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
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
    const uint8_t *b = rc_usart_instance->recv_buff;
    if (rc_usart_instance->recv_size != REMOTE_CONTROL_FRAME_SIZE) return;
#if REMOTE_CONTROL_USE_SBUS
    if (b[0] != 0x0f || b[24] != 0x00) return;
    if (b[23] & 0x0c) {
        RemoteControlUpdateMonitor(0);
        rc_received = 0;
        memset(rc_ctrl, 0, sizeof(rc_ctrl));
        return;
    }
    sbus_to_rc(b);
#else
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
#if REMOTE_CONTROL_USE_SBUS
    const uint32_t stop_bits = UART_STOPBITS_2;
#else
    const uint32_t stop_bits = UART_STOPBITS_1;
#endif
    if (USARTConfigure(rc_usart_handle, 100000, UART_WORDLENGTH_9B,
                       UART_PARITY_EVEN, stop_bits) != HAL_OK) {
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

    rc_init_flag = 1;
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    if (rc_init_flag)
        return rc_received && DaemonIsOnline(rc_daemon_instance);
    if (remote_data_init_flag)
        return DaemonIsOnline(remote_data_daemon_instance);
    return 0;
}

/* ================== 图传链路(VT13/VT03)数据帧解析 ==================
 * 21 字节帧: 帧头 0xA9 0x53 + 位域 + CRC16-CCITT (poly 0x1021, LSB-first 0x8408, init 0xFFFF)。
 * 与 SBUS 是两套独立协议, 解析结果复用 RC_ctrl_t。
 */
static uint8_t remote_data_crc_tab_init = 0;
static uint16_t remote_data_crc_tab[256];

static void RemoteDataInitCRCTab(void)
{
    uint16_t i, j, crc;
    for (i = 0; i < 256; ++i)
    {
        crc = i;
        for (j = 0; j < 8; ++j)
        {
            if (crc & 0x0001)
                crc = (crc >> 1) ^ 0x8408;
            else
                crc >>= 1;
        }
        remote_data_crc_tab[i] = crc;
    }
    remote_data_crc_tab_init = 1;
}

uint16_t RemoteDataCRC16(const uint8_t *p_msg, uint16_t len, uint16_t init)
{
    uint16_t crc = init;
    if (!remote_data_crc_tab_init)
        RemoteDataInitCRCTab();
    if (p_msg == NULL)
        return 0xFFFF;
    while (len--)
        crc = (uint16_t)(crc >> 8) ^ remote_data_crc_tab[(crc ^ (uint16_t)*p_msg++) & 0x00FF];
    return crc;
}

uint8_t RemoteDataVerifyCRC16(const uint8_t *p_msg, uint16_t len)
{
    uint16_t expected;
    if (p_msg == NULL || len <= 2)
        return 0;
    expected = RemoteDataCRC16(p_msg, len - 2, 0xFFFF);
    return (uint8_t)(expected & 0xFF) == p_msg[len - 2] &&
           (uint8_t)((expected >> 8) & 0xFF) == p_msg[len - 1];
}

/* 按键上升沿计数 + 保存上一次数据(图传帧用) */
static void RemoteKeyProcess(void)
{
    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys;

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t));
}

uint8_t RemoteDataParse(const uint8_t *frame, RC_ctrl_t *out)
{
    RemoteDataFrame_t f;
    int32_t val;

    if (frame == NULL || out == NULL)
        return 0;

    memcpy(&f, frame, sizeof(f));

    if (f.sof_1 != REMOTE_DATA_SOF_1 || f.sof_2 != REMOTE_DATA_SOF_2)
        return 0;

    if (!RemoteDataVerifyCRC16(frame, REMOTE_DATA_FRAME_SIZE))
        return 0;

    /* 摇杆/拨轮: 11bit, 减偏移 1024, 超 ±660 置 0 */
    val = (int32_t)f.ch_0 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_r_ = (abs(val) > 660) ? 0 : (int16_t)val;
    val = (int32_t)f.ch_1 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_r1 = (abs(val) > 660) ? 0 : (int16_t)val;
    val = (int32_t)f.ch_2 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_l1 = (abs(val) > 660) ? 0 : (int16_t)val;
    val = (int32_t)f.ch_3 - RC_CH_VALUE_OFFSET;
    out->rc.rocker_l_ = (abs(val) > 660) ? 0 : (int16_t)val;
    out->rc.dial = (int16_t)((int32_t)f.wheel - RC_CH_VALUE_OFFSET);

    switch (f.mode_sw)
    {
    case 0:
        out->rc.switch_left = RC_SW_UP;
        break;
    case 1:
        out->rc.switch_left = RC_SW_MID;
        break;
    case 2:
        out->rc.switch_left = RC_SW_DOWN;
        break;
    default:
        out->rc.switch_left = RC_SW_UP; // 异常档位, 回退键鼠
        break;
    }

    if (f.fn_1 && !remote_data_last_fn_1)
        remote_data_right_switch = RC_SW_UP;
    else if (f.fn_2 && !remote_data_last_fn_2)
        remote_data_right_switch = RC_SW_MID;
    else if (f.trigger && !remote_data_last_trigger)
        remote_data_right_switch = RC_SW_DOWN;
    remote_data_last_fn_1 = f.fn_1;
    remote_data_last_fn_2 = f.fn_2;
    remote_data_last_trigger = f.trigger;
    out->rc.switch_right = remote_data_right_switch;

    out->rc.pause = (uint8_t)f.pause;

    out->mouse.x = f.mouse_x;
    out->mouse.y = f.mouse_y;
    out->mouse.press_l = (uint8_t)f.mouse_left;
    out->mouse.press_r = (uint8_t)f.mouse_right;

    out->key[KEY_PRESS].keys = f.key;
    if (out->key[KEY_PRESS].ctrl)
        out->key[KEY_PRESS_WITH_CTRL] = out->key[KEY_PRESS];
    else
        memset(&out->key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (out->key[KEY_PRESS].shift)
        out->key[KEY_PRESS_WITH_SHIFT] = out->key[KEY_PRESS];
    else
        memset(&out->key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    /* SBUS 分支用小陀螺判断 switch_spin, VT 帧没有该位, 用右开关下档(trigger)映射 */
    out->rc.switch_spin = out->rc.switch_right;

    return 1;
}

static void RemoteDataRxCallback(void)
{
    if (RemoteDataParse(remote_data_usart_instance->recv_buff, &rc_ctrl[TEMP]))
    {
        RemoteKeyProcess();
        RemoteControlUpdateMonitor(1);
        DaemonReload(remote_data_daemon_instance);
    }
}

static void RemoteDataLostCallback(void *id)
{
    RemoteControlUpdateMonitor(0);
    memset(rc_ctrl, 0, sizeof(rc_ctrl));
    remote_data_last_fn_1 = 0;
    remote_data_last_fn_2 = 0;
    remote_data_last_trigger = 0;
    remote_data_right_switch = RC_SW_MID;
    USARTServiceInit(remote_data_usart_instance);
    LOGWARNING("[rc] remote data(video link) lost");
}

RC_ctrl_t *RemoteDataInit(UART_HandleTypeDef *remote_data_usart_handle)
{
    USART_Init_Config_s conf = {0};
    conf.module_callback = RemoteDataRxCallback;
    conf.usart_handle = remote_data_usart_handle;
    conf.recv_buff_size = REMOTE_DATA_FRAME_SIZE;
    remote_data_usart_instance = USARTRegister(&conf);

    Daemon_Init_Config_s daemon_conf = {
        .reload_count = 10, // 100ms未收到数据视为离线
        .callback = RemoteDataLostCallback,
        .owner_id = NULL,
    };
    remote_data_daemon_instance = DaemonRegister(&daemon_conf);

    remote_data_init_flag = 1;
    return rc_ctrl;
}
