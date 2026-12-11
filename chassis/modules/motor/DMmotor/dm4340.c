/**
 * @file    dm4340.c
 * @brief   达妙 DM4340 MIT 模式最简驱动
 */
#include "dm4340.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

#include <string.h>
#include <stdlib.h>

/* ------------------------------------------------------------------ */
/* 编解码                                                             */
/* ------------------------------------------------------------------ */
static uint16_t f2u(float x, float lo, float hi, uint8_t bits)
{
    uint32_t max = (1u << bits) - 1u;

    /* 夹紧: 同时挡住 NaN(x > lo 为假)和超量程, 否则会回绕成反方向 */
    if (!(x > lo)) x = lo;
    if (x > hi)    x = hi;

    return (uint16_t)((x - lo) * (float)max / (hi - lo));
}

static float u2f(uint16_t u, float lo, float hi, uint8_t bits)
{
    uint32_t max = (1u << bits) - 1u;

    return (float)u * (hi - lo) / (float)max + lo;
}

/* ------------------------------------------------------------------ */
/* 接收                                                               */
/* ------------------------------------------------------------------ */
static void DM4340Decode(CANInstance *can)
{
    DM4340Instance *m = (DM4340Instance *)can->id;
    const uint8_t *d = can->rx_buff;

    if (m == NULL || can->rx_len != 8) return;

    m->measure.state            = (uint8_t)(d[0] >> 4);
    m->measure.position_rad     = u2f((uint16_t)((d[1] << 8) | d[2]),
                                      DM4340_P_MIN, DM4340_P_MAX, 16);
    m->measure.velocity_rad_s   = u2f((uint16_t)((d[3] << 4) | (d[4] >> 4)),
                                      DM4340_V_MIN, DM4340_V_MAX, 12);
    m->measure.torque_nm        = u2f((uint16_t)(((d[4] & 0x0Fu) << 8) | d[5]),
                                      DM4340_T_MIN, DM4340_T_MAX, 12);
    m->measure.t_mos            = (float)d[6];
    m->measure.t_rotor          = (float)d[7];
    m->measure.last_rx_ms       = DWT_GetTimeline_ms();
    m->measure.rx_count++;
}

/* ------------------------------------------------------------------ */
/* 初始化                                                             */
/* ------------------------------------------------------------------ */
DM4340Instance *DM4340Init(const DM4340_Init_Config_s *cfg)
{
    CAN_Init_Config_s can_cfg;
    DM4340Instance *m;

    if (cfg == NULL || cfg->can_handle == NULL ||
        cfg->tx_id == 0u || cfg->tx_id > 0x7FFu ||
        cfg->rx_id > 0x7FFu || cfg->tx_id == cfg->rx_id)
    {
        LOGERROR("[dm4340] bad init config");
        return NULL;
    }

    m = (DM4340Instance *)malloc(sizeof(DM4340Instance));
    if (m == NULL) return NULL;
    memset(m, 0, sizeof(*m));

    can_cfg.can_handle         = cfg->can_handle;
    can_cfg.tx_id              = cfg->tx_id;
    can_cfg.rx_id              = cfg->rx_id;
    can_cfg.can_module_callback = DM4340Decode;
    can_cfg.id                 = m;
    can_cfg.id_type            = CAN_ID_STD;

    m->can = CANRegister(&can_cfg);
    if (m->can == NULL)
    {
        free(m);
        return NULL;
    }

    DM4340Enable(m);
    LOGINFO("[dm4340] init done");
    return m;
}

/* ------------------------------------------------------------------ */
/* 命令                                                               */
/* ------------------------------------------------------------------ */
static void DM4340ModeCmd(DM4340Instance *m, uint8_t cmd)
{
    if (m == NULL || m->can == NULL) return;

    memset(m->can->tx_buff, 0xFF, 7);
    m->can->tx_buff[7] = cmd;
    (void)CANTransmit(m->can, 1);
}

void DM4340Enable(DM4340Instance *m)       { DM4340ModeCmd(m, DM4340_CMD_ENABLE); }
void DM4340Disable(DM4340Instance *m)      { DM4340ModeCmd(m, DM4340_CMD_DISABLE); }
void DM4340ClearError(DM4340Instance *m)   { DM4340ModeCmd(m, DM4340_CMD_CLEAR_ERR); }
void DM4340SetZeroPosition(DM4340Instance *m) { DM4340ModeCmd(m, DM4340_CMD_ZERO_POS); }

void DM4340SetMIT(DM4340Instance *m, float pos_rad, float vel_rad_s,
                  float kp, float kd, float tau_nm)
{
    uint8_t *d;
    uint16_t p, v, kp_i, kd_i, t;

    if (m == NULL || m->can == NULL) return;

    p    = f2u(pos_rad,   DM4340_P_MIN, DM4340_P_MAX, 16);
    v    = f2u(vel_rad_s, DM4340_V_MIN, DM4340_V_MAX, 12);
    kp_i = f2u(kp,        0.0f, DM4340_KP_MAX, 12);
    kd_i = f2u(kd,        0.0f, DM4340_KD_MAX, 12);
    t    = f2u(tau_nm,    DM4340_T_MIN, DM4340_T_MAX, 12);

    d = m->can->tx_buff;
    d[0] = (uint8_t)(p >> 8);
    d[1] = (uint8_t)(p & 0xFFu);
    d[2] = (uint8_t)(v >> 4);
    d[3] = (uint8_t)(((v & 0x0Fu) << 4) | (kp_i >> 8));
    d[4] = (uint8_t)(kp_i & 0xFFu);
    d[5] = (uint8_t)(kd_i >> 4);
    d[6] = (uint8_t)(((kd_i & 0x0Fu) << 4) | (t >> 8));
    d[7] = (uint8_t)(t & 0xFFu);

    (void)CANTransmit(m->can, 1);
}

void DM4340SetVelocity(DM4340Instance *m, float vel_rad_s, float kd)
{
    /* Kp = 0: 不锁位置, 只按速度做阻尼 -> 电机就"追"着这个转速转 */
    DM4340SetMIT(m, 0.0f, vel_rad_s, 0.0f, kd, 0.0f);
}

void DM4340SetTorque(DM4340Instance *m, float tau_nm)
{
    DM4340SetMIT(m, 0.0f, 0.0f, 0.0f, 0.0f, tau_nm);
}

uint8_t DM4340IsOnline(const DM4340Instance *m)
{
    if (m == NULL || m->measure.rx_count == 0u) return 0u;

    return ((DWT_GetTimeline_ms() - m->measure.last_rx_ms) < 50.0f) ? 1u : 0u;
}
