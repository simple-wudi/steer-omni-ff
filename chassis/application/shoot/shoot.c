#include "shoot.h"
#include "motor_def.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "can_comm.h"

/* ======================================================================
 * 打弹用哪套电机:
 *   1 = DM4340(达妙, MIT 模式) —— 上电低速恒转, 用于临时验证
 *   0 = 原来的 M3508 拨盘(走 CANComm 0x314, 需要云台板转发指令)
 * ====================================================================== */
#define SHOOT_USE_DM4340    1

#if SHOOT_USE_DM4340

#include "dm4340.h"
#include "bsp_log.h"

#include <string.h> /* memset / memcpy */

/* ---- 拨盘参数: 改这里 ---- */
#define DM_LOADER_SLOTS      (NUM_PER_CIRCLE)   /* 弹槽数(robot_def.h 里 = 10) */

#define DM_LOADER_CAN        hcan2      /* 挂在底盘 CAN2 */
#define DM_LOADER_TX_ID      (0x002u)   /* 电机 CAN ID            */
#define DM_LOADER_RX_ID      (0x012u)   /* MASTER ID(反馈帧)      */

/* 云台板 <-> 底盘板 打弹指令: 云台 CAN1 发 0x314, 底盘 CAN1 回 0x313。 */
#define DM_LOADER_CMD_RX_ID  (0x314u)
#define DM_LOADER_FB_TX_ID   (0x313u)

/* 方向: 正速度应当"把弹拨出去"。实车反了就改成 -1.0f。 */
#define DM_LOADER_DIR        (+1.0f)
/* 目标转速上限(输出轴 rad/s): 20 rad/s 约等于 31 发/秒 @10 槽。 */
#define DM_LOADER_MAX_RAD_S  (20.0f)
/* 加减速斜坡 rad/s^2: 40 时约 0.5s 从 0 加到 20 rad/s。 */
#define DM_LOADER_ACCEL      (40.0f)

#define DM_LOADER_TEST_KD    (4.5f)     /* 内置速度阻尼(相当于 P), 上限 5 —— 调高更"咬得住"转速 */
#define DM_LOADER_TEST_KI    (2.0f)     /* 软件积分(消掉稳态掉速), 0 = 关掉 */
#define DM_LOADER_TAU_FF_MAX (3.0f)     /* 积分前馈力矩上限 N·m, 卡弹时最多顶这么大 */

static DM4340Instance *loader_dm;
static CANCommInstance *shoot_can_comm;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;         /* 云台下发的发射指令 */
static Shoot_Upload_Data_s shoot_feedback_send; /* 回传: 拨盘角度/转速/力矩 */
static uint32_t loader_last_enable_ms;
static uint8_t  loader_enabled;      /* 1 = 当前已发过使能 */
static float    loader_vel_cmd;      /* 斜坡后的目标转速 rad/s(输出轴) */
static float    loader_vel_integ;    /* 速度环积分项(输出为前馈力矩 N·m) */

/* VarScope / 调试器里直接加名字就能看 */
volatile float    dm_dbg_vel_cmd;    /* 目标转速 rad/s      */
volatile float    dm_dbg_vel_now;    /* 实际转速 rad/s      */
volatile float    dm_dbg_rate_cmd;   /* 目标转速 换算成 发/秒 */
volatile float    dm_dbg_rate_now;   /* 实际转速 换算成 发/秒 */
volatile float    dm_dbg_vel_err;    /* 速度误差 rad/s */
volatile float    dm_dbg_tau_ff;     /* 积分给出的前馈力矩 N·m */
volatile float    dm_dbg_vel_now;    /* 电机回传的实际转速 rad/s */
volatile float    dm_dbg_pos_rad;    /* 输出轴角度 rad */
volatile float    dm_dbg_tau_nm;     /* 输出轴力矩 N·m */
volatile float    dm_dbg_temp_mos;   /* MOS 温度 */
volatile float    dm_dbg_online;     /* 1 = 反馈新鲜 */
volatile float    dm_dbg_state;      /* 电机状态位: bit0=使能, bit1=错误(看它判断有没有使能) */
volatile uint32_t dm_dbg_rx_cnt;     /* 收到的反馈帧数, 应持续增长 */

void ShootInit(void)
{
    DM4340_Init_Config_s cfg = {
        .can_handle = &DM_LOADER_CAN,
        .tx_id      = DM_LOADER_TX_ID,
        .rx_id      = DM_LOADER_RX_ID,
    };

    loader_dm = DM4340Init(&cfg);
    loader_last_enable_ms = (uint32_t)DWT_GetTimeline_ms();
    loader_enabled        = 0u;
    loader_vel_cmd        = 0.0f;
    loader_vel_integ      = 0.0f;

    /* 打弹指令/反馈: 云台每 5ms 发一帧 0x314, 底盘每 5ms 回一帧 0x313。
     * daemon 10 拍 x 10ms = 100ms 收不到指令就判离线, 拨盘立即停。 */
    CANComm_Init_Config_s comm = {
        .can_config = {.can_handle = &hcan1,
                       .tx_id = DM_LOADER_FB_TX_ID,
                       .rx_id = DM_LOADER_CMD_RX_ID},
        .recv_data_len = sizeof(Shoot_Ctrl_Cmd_s),
        .send_data_len = sizeof(Shoot_Upload_Data_s),
        .daemon_count  = 10,
    };
    shoot_can_comm = CANCommInit(&comm);

    if (loader_dm == NULL)
        LOGERROR("[shoot] DM4340 init FAILED");
    else if (shoot_can_comm == NULL)
        LOGERROR("[shoot] loader CANComm init FAILED");
    else
        LOGINFO("[shoot] DM4340 loader ready (burst from gimbal 0x314)");
}

void ShootTask(void)
{
    float dt;
    float target = 0.0f;
    unsigned int want;

    if (loader_dm == NULL || shoot_can_comm == NULL)
        return;

    /* ---------- 1. 取云台下发的打弹指令 ---------- */
    memset(&shoot_cmd_recv, 0, sizeof(shoot_cmd_recv));
    if (CANCommIsOnline(shoot_can_comm))
        memcpy(&shoot_cmd_recv, CANCommGet(shoot_can_comm), sizeof(shoot_cmd_recv));

    /* 只有"遥控在线 + 云台没有急停"才允许拨盘动。 */
    want = CANCommIsOnline(shoot_can_comm) &&
           shoot_cmd_recv.shoot_mode != SHOOT_OFF;

    /* ---------- 2. 使能 / 失能 ---------- */
    if (want)
    {
        /* 使能是一次性命令: 上电顺序不对会丢, 收到第一帧反馈前每 200ms 补发。 */
        if (!loader_enabled ||
            (loader_dm->measure.rx_count == 0u &&
             DWT_GetTimeline_ms() - (float)loader_last_enable_ms > 200.0f))
        {
            DM4340Enable(loader_dm);
            loader_last_enable_ms = (uint32_t)DWT_GetTimeline_ms();
        }
        loader_enabled = 1u;
    }
    else if (loader_enabled)
    {
        DM4340Disable(loader_dm);
        loader_enabled   = 0u;
        loader_vel_cmd   = 0.0f;
        loader_vel_integ = 0.0f;
    }

    /* ---------- 3. 目标转速: 连发 -> 按射频换算; 其它 -> 0 ---------- */
    if (want && shoot_cmd_recv.load_mode == LOAD_BURSTFIRE &&
        shoot_cmd_recv.shoot_rate > 0.0f)
    {
        /* 发/秒 -> 输出轴 rad/s: 每打一发拨盘转 2π/槽数 */
        target = DM_LOADER_DIR * shoot_cmd_recv.shoot_rate *
                 6.2831853f / (float)DM_LOADER_SLOTS;

        if (target >  DM_LOADER_MAX_RAD_S) target =  DM_LOADER_MAX_RAD_S;
        if (target < -DM_LOADER_MAX_RAD_S) target = -DM_LOADER_MAX_RAD_S;
    }

    /* ---------- 4. 斜坡(dt 由 DWT 计算, 与调用频率无关) ---------- */
    {
        static uint32_t dt_cnt;
        float step;

        dt = DWT_GetDeltaT(&dt_cnt);
        if (dt <= 0.0f || dt > 0.05f) dt = 0.005f;

        step = DM_LOADER_ACCEL * dt;
        if (target > loader_vel_cmd + step)
            loader_vel_cmd += step;
        else if (target < loader_vel_cmd - step)
            loader_vel_cmd -= step;
        else
            loader_vel_cmd = target;
    }

    /* ---------- 5. 输出: MIT 速度 + 积分前馈 ----------
     * P: 用达妙 MIT 自带的 Kd(跑在电机内部, 频率远高于这里的 200Hz)
     * I: 这里算, 输出当前馈力矩 —— 消掉负载(弹仓弹簧)造成的稳态掉速 */
    if (loader_enabled)
    {
        float err = loader_vel_cmd - loader_dm->measure.velocity_rad_s;
        float tau_ff;

        if (loader_vel_cmd == 0.0f)
        {
            loader_vel_integ = 0.0f;   /* 不转就不积, 免得一启动就冲出去 */
        }
        else
        {
            loader_vel_integ += DM_LOADER_TEST_KI * err * dt;
            if (loader_vel_integ >  DM_LOADER_TAU_FF_MAX) loader_vel_integ =  DM_LOADER_TAU_FF_MAX;
            if (loader_vel_integ < -DM_LOADER_TAU_FF_MAX) loader_vel_integ = -DM_LOADER_TAU_FF_MAX;
        }
        tau_ff = loader_vel_integ;

        /* 每拍都必须发 MIT 帧, 达妙电机超过 ~10ms 收不到帧会掉使能。 */
        DM4340SetMIT(loader_dm, 0.0f, loader_vel_cmd, 0.0f, DM_LOADER_TEST_KD, tau_ff);

        dm_dbg_vel_err = err;
        dm_dbg_tau_ff  = tau_ff;
    }

    /* ---------- 6. 反馈给云台(0x313): 角度/转速/力矩 ---------- */
    shoot_feedback_send.loader_angle   = loader_dm->measure.position_rad * RAD_2_DEGREE;
    shoot_feedback_send.loader_speed   = loader_dm->measure.velocity_rad_s * RAD_2_DEGREE;
    shoot_feedback_send.loader_current = loader_dm->measure.torque_nm;
    CANCommSend(shoot_can_comm, (uint8_t *)&shoot_feedback_send);

    /* ---------- 7. 调试变量(VarScope 直接加名字) ---------- */
    dm_dbg_vel_cmd  = loader_vel_cmd;
    dm_dbg_vel_now  = loader_dm->measure.velocity_rad_s;
    dm_dbg_rate_cmd = loader_vel_cmd * (float)DM_LOADER_SLOTS / 6.2831853f;
    dm_dbg_rate_now = loader_dm->measure.velocity_rad_s * (float)DM_LOADER_SLOTS / 6.2831853f;
    dm_dbg_pos_rad  = loader_dm->measure.position_rad;
    dm_dbg_tau_nm   = loader_dm->measure.torque_nm;
    dm_dbg_temp_mos = loader_dm->measure.t_mos;
    dm_dbg_state    = (float)loader_dm->measure.state;
    dm_dbg_online   = (float)DM4340IsOnline(loader_dm);
    dm_dbg_rx_cnt   = loader_dm->measure.rx_count;
}

#else /* ================= 下面是原来的 M3508 拨盘实现, 未改动 ================= */

/* 对于双发射机构的机器人,将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *loader; // 拨盘电机
// static servo_instance *lid; 需要增加弹舱盖
static CANCommInstance *shoot_can_comm;
static Shoot_Ctrl_Cmd_s last_shoot_cmd;
static uint8_t shoot_cmd_inited = 0;
static float   loader_target    = 0.0f;
static uint8_t loader_last_mode = 0xFF;


//static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自cmd的发射控制信息

// dwt定时,计算冷却用
static float hibernate_time = 0, dead_time = 0;

void ShootInit()
{
    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                /* [改] Ki:1.5 -> 0. 原因(实测 t5.csv):
                 *   每发实际走 1864 度,比一格(1710)多 154 度,而且这 154 度几乎都是
                 *   "到位后不返回、继续往前停"造成的 —— 这是【积分饱和】的典型特征:
                 *   行进中误差恒为正,积分一路累加(Iout>0);到目标时 P 项归零,
                 *   但 Iout 还在,于是继续往前顶,最终停在 Err = -Iout/Kp 的位置.
                 *   又因为 Iout 每发都不清零,偏差会逐发ratchet(前15发已从1851漂到1877).
                 * 位置环只用 P+D 就够了(P 负责逼近, D 负责阻尼),
                 * 去掉积分后:到位即停、不积累、每发重复性最好.
                 * 若去掉后发现因静摩擦停不到位(实测偏差 >100 度),再给一个很小的
                 * Ki(0.2~0.3) 并把 IntegralLimit 设小(如 300). */
                .Kp = 5, // 10
                .Ki = 0,
                .Kd = 0.15,
                .Improve = PID_Integral_Limit,     
                .IntegralLimit = 3000,             
                /* [改] 8000 -> 4000:实测单发会过冲约 51 转子度(占一格的 3%),
                 * 主要来自到位时的动能. 把角度环的速度参考上限降到 4000 后,
                 * 一格 1710 度约需 430ms + 加减速,仍能在 700ms 窗口内走完,
                 * 但到位更柔和、过冲更小. 若发现走不完再把 dead_time 加到 800. */
                .MaxOut = 4000,
            },
            .speed_PID = {
                .Kp = 6, // 10
                .Ki = 1.5, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 6000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 1.2, // 0.7
                .Ki = 0.3, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 5000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = CURRENT_LOOP | SPEED_LOOP | ANGLE_LOOP, // 允许所有环路,后续根据模式切换
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M3508 // 英雄使用m3508
    };
    loader = DJIMotorInit(&loader_config);
    CANComm_Init_Config_s shoot_comm_conf = 
    {

        .can_config = 
        {
            .can_handle = &hcan1,
            .tx_id = 0x313,
            .rx_id = 0x314,
        },
        .recv_data_len = sizeof(Shoot_Ctrl_Cmd_s),
        .send_data_len = sizeof(Shoot_Upload_Data_s),
        .daemon_count = 10,
    };
    shoot_can_comm = CANCommInit(&shoot_comm_conf);


}

/* 机器人发射机构控制核心任务 */
void ShootTask()
{
    if (CANCommIsOnline(shoot_can_comm))
    {
        shoot_cmd_recv = *(Shoot_Ctrl_Cmd_s *)CANCommGet(shoot_can_comm);
    }
    else
    {
        shoot_cmd_recv.shoot_mode = SHOOT_OFF;
        shoot_cmd_recv.load_mode = LOAD_STOP;
    }


    // 对shoot mode等于SHOOT_STOP的情况特殊处理,直接停止所有电机(紧急停止)
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(loader);
    }
    else // 恢复运行
    {
        DJIMotorEnable(loader);
    }

    /* [修复] 反馈数据必须在休眠判断【之前】刷新.
     * 原来这三行在函数末尾,而休眠期会提前 return,导致单发后 dead_time(650ms) 内
     * 发给云台的 loader_angle/speed/current 全是上一拍的【旧值】——
     * 遥测会显示"拨盘不动但电流有值",排查时极易被误导(实测已踩过这个坑). */
    shoot_feedback_data.loader_angle   = loader->measure.total_angle;
    shoot_feedback_data.loader_speed   = loader->measure.speed_aps;
    shoot_feedback_data.loader_current = loader->measure.real_current;

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时间(尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使用(以及英雄的射击大部分处于单发)
        if (hibernate_time + dead_time > DWT_GetTimeline_ms())
    {
        CANCommSend(shoot_can_comm, (uint8_t *)&shoot_feedback_data);
        return;
    }

    // 若不在休眠状态,根据robotCMD传来的控制模式进行拨盘电机参考值设定和模式切换
    switch (shoot_cmd_recv.load_mode)
    {
    // 停止拨盘
    case LOAD_STOP:
        /* [改] 停止档 = 角度环抱死一个【固定】目标,而不是速度环 ref=0.
         * 为什么:速度环只能把"速度"稳到0,抵抗不住持续的力矩(球仓弹簧一直在推拨盘),
         *         所以松手后拨盘会被推着慢慢爬(老版本每发多走 700~800 转子度),
         *         累计约 1.2 个弹位 -> 跨过下一个弹位对齐点 -> 出两发.
         *
         * ⚠️ 目标只能在【刚进入停止档那一次】决定,之后绝不能改!
         *    反例(上一版踩的坑): 写成"只要上一个模式不是单发就重锁",
         *    那么进入停止档的第 2 拍就会把目标改成当前角度,之后每拍都跟着当前值走
         *    -> 误差恒为 0 -> 角度环不出力 -> 拨盘照样被球仓弹簧推着爬
         *    (实测 300~500 转子度/秒, 每发仍多走 350~650 度, 反而更差).
         *
         * 锁存策略(只在进入时判断一次):
         *   · 从单发/三发过来 -> 继续用它的 loader_target, 把这一发走完并停在该弹位;
         *   · 其它情况(刚上电/连发结束/反转) -> 锁存当前角度原地抱住. */
        if (loader_last_mode != LOAD_STOP)
        {
            if (loader_last_mode != LOAD_1_BULLET && loader_last_mode != LOAD_3_BULLET)
                loader_target = loader->measure.total_angle;
        }
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        DJIMotorSetRef(loader, loader_target);
        break;
        // DJIMotorOuterLoop(loader, SPEED_LOOP); // 切换到速度环
        // DJIMotorSetRef(loader, 0);             // 同时设定参考值为0,这样停止的速度最快
        // break;
    // 单发模式,根据鼠标按下的时间,触发一次之后需要进入不响应输入的状态(否则按下的时间内可能多次进入,导致多次发射)
    case LOAD_1_BULLET:                                                                     // 激活能量机关/干扰对方用,英雄用.
        if (loader_last_mode != LOAD_1_BULLET)          /* 只在刚进入时确定目标 */
        {
            /* [改] 目标在【上一个目标】上累加,而不是在【当前测量位置】上累加.
             * 实测(2026-11-11 t4.csv):每次单发实际走 1821 度,比一格(1710)多 111 度(6.5%),
             *   来源 = 角度环过冲约 51 度 + 到位后抱住前的残余爬行约 60 度.
             * 若用 "当前位置 + 1710" 算目标,这 111 度【一发一发累积】,
             *   平均 15 发就会多拨出一整格 -> 偶尔出现一次打两发(完全对上现场现象).
             * 改成在上一个目标上累加后:目标序列严格等距(每格 1710),
             *   位置误差不再累积,只表现为固定的小偏差(靠降 MaxOut 减小,见 angle_PID)。 */
            if (loader_last_mode == LOAD_STOP)
                loader_target += ONE_BULLET_DELTA_ANGLE;    /* 正常:上一目标 + 一格 */
            else
                loader_target = loader->measure.total_angle + ONE_BULLET_DELTA_ANGLE; /* 首发/异常:以当前位置为基准 */
        }
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        DJIMotorSetRef(loader, loader_target);          /* [改] 用锁存值,不要重算 */
        hibernate_time = DWT_GetTimeline_ms();
        dead_time = 650;
        break;
    // 三连发,如果不需要后续可能删除
    case LOAD_3_BULLET:
        if (loader_last_mode != LOAD_3_BULLET)
            loader_target = loader->measure.total_angle + 3.0f * ONE_BULLET_DELTA_ANGLE;
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        DJIMotorSetRef(loader, loader_target);
        hibernate_time = DWT_GetTimeline_ms();
        dead_time = 1200;
        break;
    // 连发模式,对速度闭环,射频后续修改为可变,目前固定为1Hz
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, shoot_cmd_recv.shoot_rate * 360 * REDUCTION_RATIO_LOADER / NUM_PER_CIRCLE);
        // x颗/秒换算成速度: 已知一圈的载弹量,由此计算出1s需要转的角度,注意换算角速度(DJIMotor的速度单位是angle per second)
        break;
    // 拨盘反转,对速度闭环,后续增加卡弹检测(通过裁判系统剩余热量反馈和电机电流)
    // 也有可能需要从switch-case中独立出来
    case LOAD_REVERSE:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        // ...
        break;
    default:
        while (1)
            ; // 未知模式,停止运行,检查指针越界,内存溢出等问题
    }
    loader_last_mode = shoot_cmd_recv.load_mode;

   
    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }
    // (反馈数据已在函数开头、休眠判断之前刷新过了,这里不再重复赋值)
    CANCommSend(shoot_can_comm, (uint8_t *)&shoot_feedback_data);



    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    //PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}

#endif /* SHOOT_USE_DM4340 */