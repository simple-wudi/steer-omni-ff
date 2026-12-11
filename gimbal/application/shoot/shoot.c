#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "bsp_dwt.h"
#include "general_def.h"
#include "can_comm.h"
#include "SEGGER_RTT.h" // [新增] SEGGER RTT:把数据经 SWD 输出?VOFA+ (工程里已编译?
#include "ins_task.h"   // [新增] INS_GetAttitudePtr():读云?Pitch,测打弹后仰幅?
#include <math.h> // [移植] fabsf(),供摩擦轮转速取绝对值使?
/* 对于双发射机构的机器?将下面的数据封装成结构体即可,生成两份shoot应用实例 */
static DJIMotorInstance *friction_l, *friction_r; // 摩擦轮电?// static servo_instance *lid; 需要增加弹舱盖
static CANCommInstance *shoot_can_comm;

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv; // 来自cmd的发射控制信息
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data; // 来自底盘的回传(拨盘角度/转速/电流)
float friction_l_speed;

/* ==================== [移植] 摩擦轮监测变??varscope 观察) ==================== */
/* 来源:旧框?basic_framework-master/application/shoot/shoot.c,适配到本项目(can_comm + M3508双摩擦轮).
 * 必须 volatile + 文件级作用域,否则 -flto 优化?varscope 搜索不到.
 * 采样?= ShootTask 频率,单位均为 ??aps). */
volatile float friction_l_speed_abs = 0.0f;      // 左摩擦轮转?绝对?
volatile float friction_r_speed_abs = 0.0f;      // 右摩擦轮转?绝对?
volatile float friction_speed_diff = 0.0f;       // 转速差 = ?- ?(正?左轮更快)
volatile float friction_l_speed_raw = 0.0f;      // 左摩擦轮带符号转?判断实际转向)
volatile float friction_r_speed_raw = 0.0f;      // 右摩擦轮带符号转速
volatile float friction_l_current = 0.0f;        // 左摩擦轮实际电流(诊断反馈链)
volatile float friction_r_current = 0.0f;        // 右摩擦轮实际电流
volatile float friction_l_temp = 0.0f;           // 左摩擦轮温度(判断是否堵转发热)
volatile float friction_r_temp = 0.0f;           // 右摩擦轮温度
volatile float friction_target_speed_abs = 0.0f; // 当前目标转速参?
/* 摩擦轮低速测试：1=用 friction_test_speed_abs 覆盖弹速档位；0=正常弹速 */
volatile uint8_t friction_test_enable = 0;  /* 0 = real speed, 1 = slow test */
volatile float friction_test_speed_abs = 3000.0f;
/* ---- [新增] 单发延迟测量结果(?1kHz ?ShootLatencyDetect 更新,见文件末? ---- */
volatile float   dbg_lat_ms   = -1.0f;           // 指令 -> 过弹 延迟(ms)
volatile float   dbg_lat_drop = 0.0f;            // 该次撞击的掉速幅?转子??
volatile uint8_t dbg_lat_n    = 0;               // 本次单发检测到几次过弹

/* ---- [新增] 打弹时云台后仰幅度测?同样?1kHz 里采,?ShootLatencyDetect) ---- */
/* 打弹瞬间弹丸反作用力会把枪口往上顶,云台 IMU ?Pitch 会出现一个快速偏?
 * ?1kHz 记录"偏离触发时刻的最大?,就是后仰幅度(单发后坐的直观指?.
 * 判读:幅度越大 = 后坐越强/枪口上跳越明?峰值时刻能告诉你上跳有多快. */
volatile float dbg_pitch_now   = 0.0f;           // 当前 Pitch(?连续?可直接看波形)
volatile float dbg_pitch_delta = 0.0f;           // 本次单发的后仰幅??偏离初值的最大?
volatile float dbg_pitch_peak_ms = -1.0f;        // 从单发指令到后仰峰值的时间(ms)

/* ---- [诊断] 标量监测变量 ---- */
/* 用?想确?摩擦轮实际转多快"?不必用数?环形缓冲,
 *       直接?varscope 里按名字添加这几个【标量】即?
 *   - dbg_l_max / dbg_r_max : 运行期内两轮转速最大?判断是否真的到过 40000)
 *   - dbg_diff_max          : 运行期内 |转速差| 最大?判断过弹冲击有多?
 *   - dbg_fb_l_max / _r_max : 直接从【电机反馈结构体】取的最原始?交叉验证
 *                             中间变量 friction_l_speed_abs 是否正确
 *   - dbg_calls             : ShootTask 调用次数,应持续增?确认任务在跑)
 *   - dbg_l_last / dbg_t_last : 最近一次的瞬时转?/ 时间? * 全部不涉及数组与 dump 偏移,varscope 直接读即? */
volatile float dbg_l_max     = 0.0f; // friction_l_speed_abs 最大值
volatile float dbg_r_max     = 0.0f; // friction_r_speed_abs 最大值
volatile float dbg_diff_max  = 0.0f; // |friction_speed_diff| 最大值
volatile float dbg_fb_l_max  = 0.0f; // 直接从电机反馈取左轮绝对值最大值
volatile float dbg_fb_r_max  = 0.0f; // 同上, 右轮
volatile uint32_t dbg_calls  = 0;    // ShootTask 被调用的次数(应持续增?
volatile float dbg_l_last    = 0.0f; // 最近一?friction_l_speed_abs(单步快照)
volatile float dbg_t_last    = 0.0f; // 最近一?DWT_GetTimeline_ms()

/* ==================== [新增] SEGGER RTT -> VOFA+ 数据输出 ==================== */
/* 用??SWD(不用额外引脚、不?USB-TTL)把摩擦轮的运行数据送到 VOFA+.
 * 链路:固件 SEGGER_RTT_Write() -> 目标 RAM 环形缓冲(_SEGGER_RTT,1KB)
 *       -> OpenOCD 通过 SWD 读取 -> rtt server 转成 TCP -> VOFA+ ?TCP 客户端接?
 *
 * 数据格式:VOFA+ 的【JustFloat】—?N 个小?float + 4 字节帧尾 0x00 0x00 0x80 0x7F
 *          (该帧尾解释成 float ?0x7F800000 = +Inf,VOFA+ 用它切帧).
 *
 * 通道定义(顺序必须?VOFA+ 里的通道顺序一?:
 *   ch0 = friction_target_speed_abs  目标转???,正常?40000 ?0
 *   ch1 = friction_speed_diff         两轮转速差 = ?- ???
 *   ch2 = friction_l_speed_abs        左轮实际转???绝对?
 *   ch3 = friction_r_speed_abs        右轮实际转???绝对?
 *   ch4 = loader_speed                拨盘转?转子?? —?卡弹判据
 *   ch5 = loader_current              拨盘电流        —?卡弹判据(硬限幅是 5000)
 *   ch6 = shoot_rate                  当前射频档位(?? —?换算目标: shoot_rate*855
 *   ch7 = loader_angle                拨盘累计角度(转子? —?卡弹最直接判据
 *                                     【精确发数? Δ(ch7) / 855  (45输出度?9减速比)
 *   ch8 = loader_target_speed         拨盘【目标】转?转子?? —??ch4 对比即知
 *                                     拨盘速度环跟不跟得上(缺了这个就只能心?
 *   ch9  = load_mode                  连发指令 0=STOP 4=BURSTFIRE  <- 诊断"拨轮不转"
 *   ch10 = shoot_mode                 发射总开?0=OFF 1=ON        <- 诊断"拨轮不转"
 */
/* ==================== RTT 通道模式开?唯一需要改的地? ====================
 * 0 = 精简?11 通道(当前):?单发延迟 + 云台后仰",带宽 9.4kB/s,丢帧?
 * 1 = 完整?17 通道(备用):额外?摩擦轮目?两轮?拨盘转?拨盘电流/射频档位/
 *                            拨盘目标转?—?以后?最高弹频、卡?时用,带宽 14.1kB/s.
 *
 * 【怎么切换】只改下面这一个数?然后重新编译烧录即可.
 * 【重要保证】ch0~ch10 在两种模式下含义【完全一致?完整版只是把多出来的 6 ? *             接在 ch11~ch16 后面. 所以切换时 VOFA+ 里原来的 11 条曲线不用动,
 *             只需把通道数改?17 并补 6 条新曲线. */
#define RTT_FULL_CHANNELS 0

#if RTT_FULL_CHANNELS
#define RTT_NUM_CH 17   /* 17 通道 = 72 字节/? 200Hz ?14.1kB/s, 缓冲 14 ?70ms) */
#else
#define RTT_NUM_CH 11   /* 11 通道 = 48 字节/? 200Hz ?9.4kB/s,  缓冲 21 ?105ms) */
#endif
static float rtt_frame[RTT_NUM_CH + 1]; // 最?1 ?float 位置放帧?
/* [新增] 拨盘目标转速的换算常数.
 * 底盘 shoot.c 里的算法?
 *     ref(转子?? = shoot_rate * 360 * REDUCTION_RATIO_LOADER / 8
 * 这里为了?目标?也画?VOFA+, 必须在云台侧复现同一个算?
 * 【坑】云台板 robot_def.h 里的 REDUCTION_RATIO_LOADER ?36.0f(2006 拨盘的配?,
 *       而底盘实际用的是 3508 拨盘?19.0f, 两者不一? 所以这里【必须硬编码 19.0f?
 *       不能直接?REDUCTION_RATIO_LOADER, 否则目标值会虚高 1.89 ?
 *       若以后底盘改了减速比或每圈弹位数, 这两个常数必须同步修? */
#define LOADER_ROTOR_RATIO      38.0f  // 底盘拨盘实际总减速比(19:1 减速箱 × 2:1 齿轮,实机标定,须与底盘一?
#define LOADER_SLOTS_PER_ROUND   8.0f  // 拨盘每圈弹位?实测 8 ?

void RttSend(void)
{
    /* ==================== 精简?11 通道 ====================
     * ?17 通道精简而来,目的是把带宽?14.1kB/s 降到 9.4kB/s
     * (SWD 实测?18kB/s,RTT 缓冲只有 1024 字节 -> 通道越多丢帧越狠).
     * 去掉的都?本阶段用不上"?
     *   - ?ch0 摩擦轮目标转?  : 单发测试时恒?40000,?ch9/ch10 即可判断有没有开
     *   - ?ch1 两轮转速差       : 只在测同步性时?     *   - ?ch4 拨盘转?        : ?ch2(累计角度)做差分即可替?     *   - ?ch5 拨盘电流         : 判卡弹用,本阶段不需?     *   - ?ch6 射频档位         : 单发模式无关(恒为默认?
     *   - ?ch8 拨盘目标转?    : 只对连发有意?     * 以后要测"弹频/卡弹"?把上面几个补回去再把 RTT_NUM_CH 加上即可.
     *
     * 新通道定义:
     *   ch0  load_mode     : 0=?1=反转 2=单发 3=三发 4=连发  —?判断单发指令有没有发出去
     *   ch1  shoot_mode    : 0=急停 1=正常                        —?0 的时候拨盘一定不?     *   ch2  loader_angle  : 拨盘累计角度(转子?                —?一发应?~1710,不涨=卡住
     *   ch3  pitch_now     : 云台当前 Pitch(?                  —?连续?看后仰波?     *   ch4  pitch_delta   : 本次单发的后仰幅??              —?核心:单发后坐上跳多少
     *   ch5  pitch_peak_ms : 指令->后仰峰值的时间(ms)            —?上跳来得多快
     *   ch6  lat_ms        : 指令->出弹的延?ms,-1=本发没测?  —?核心:单发延迟
     *   ch7  lat_drop      : 过弹造成的掉速幅?                 —?>1000 才可?     *   ch8  lat_n         : 本次单发检测到几次过弹              —?1=正常 2=确实出了两发
     *   ch9  friction_l    : 左摩擦轮实际转?                   —?验证 ch7 的掉速是真的
     *   ch10 friction_r    : 右摩擦轮实际转?                   —?两轮同时掉才是真?     * ======================================================== */
    rtt_frame[0]  = (float)shoot_cmd_recv.load_mode;                        // ch0
    rtt_frame[1]  = (float)shoot_cmd_recv.shoot_mode;                       // ch1
    rtt_frame[2]  = shoot_feedback_data.loader_angle;                       // ch2
    rtt_frame[3]  = dbg_pitch_now;                                          // ch3
    rtt_frame[4]  = dbg_pitch_delta;                                        // ch4
    rtt_frame[5]  = dbg_pitch_peak_ms;                                      // ch5
    rtt_frame[6]  = dbg_lat_ms;                                             // ch6
    rtt_frame[7]  = dbg_lat_drop;                                           // ch7
    rtt_frame[8]  = (float)dbg_lat_n;                                       // ch8
    rtt_frame[9]  = friction_l_speed_abs;                                   // ch9
    rtt_frame[10] = friction_r_speed_abs;                                   // ch10

#if RTT_FULL_CHANNELS
    /* ---- 完整版额?6 个通道(ch11~ch16),?最高弹?卡弹"时用 ----
     * ?RTT_FULL_CHANNELS 改成 1 就会自动加上,并按 17 通道发帧. */
    rtt_frame[11] = friction_target_speed_abs;                              // ch11 摩擦轮目标转?正常 40000)
    rtt_frame[12] = friction_speed_diff;                                    // ch12 两轮转速差(??
    rtt_frame[13] = shoot_feedback_data.loader_speed;                       // ch13 拨盘转?转子??
    rtt_frame[14] = shoot_feedback_data.loader_current;                     // ch14 拨盘电流(判卡?硬限?5000)
    rtt_frame[15] = shoot_cmd_recv.shoot_rate;                              // ch15 当前射频档位(??
    rtt_frame[16] = shoot_cmd_recv.shoot_rate * 360.0f * LOADER_ROTOR_RATIO / LOADER_SLOTS_PER_ROUND;
                                                                            // ch16 loader target speed (compare with ch13)
#endif

    /* 帧尾:写入 0x7F800000(+Inf),内存里就?00 00 80 7F */
    ((uint32_t *)rtt_frame)[RTT_NUM_CH] = 0x7F800000u;

    /* 通道0;写不下就丢帧,不阻?*/
    (void)SEGGER_RTT_Write(0, rtt_frame, sizeof(rtt_frame));
}

/* ==================== [新增] 单发延迟测量(1kHz) ==================== */
/* 背景:弹丸撞过摩擦轮时,轮速只?1~3ms 内骤? VOFA+ ?RTT 流只有约 105fps
 *       (每帧 9.5ms),CSV 里几乎抓不到 -> 无法从离线数据算延迟.
 * 做法:把检测放?1kHz ?MotorControlTask ?robot_task.h 调用),?3ms 的历史窗? *       做比?两轮【同时】骤?>1000 转子??且转速还?30000 以上,判定为一次过?
 *       锁存"从单发指令到过弹"的时间差,再作?RTT 通道(ch11~ch13)发出?
 * 判读:
 *   ch11 = 延迟(ms).  预期 300~700ms(拨盘行程 250~400ms + 球从拨盘飞到摩擦?30~150ms)
 *   ch12 = 掉速幅?  >1000 才可?若只有几?说明是摩擦轮降速滑行导致的误触? *   ch13 = 过弹次数.  1=正常;2=这一发确实出了两?可以直接用来统计"偶尔两发"的概?) */
static uint8_t lat_armed     = 0;       // 1=正在观察
static float   lat_t0        = 0.0f;    // 指令时刻
static float   lat_hist_l[4] = {0.0f};  // 左轮最近 4 个 1ms 采样的绝对值
static float   lat_hist_r[4] = {0.0f};  // 右轮同上
static uint8_t lat_hist_i    = 0;

/* 打弹后仰幅度测量(1kHz,与延迟测量共用同一个观察窗口和 lat_t0) */
static float   pitch_p0      = 0.0f;    // 触发时刻?Pitch(基准)
static attitude_t *imu_att   = 0;       // IMU 姿态指?INS_GetAttitudePtr)

#define LAT_LOOKBACK   3            /* 回溯 3 ?1ms 采样(=3ms 窗口) */
#define LAT_DROP_TH    1000.0f      /* 两轮同时?>1000 转子??才算过弹(滑行只有几十) */
#define LAT_MIN_SPEED  30000.0f     /* 只有摩擦轮在 30000 以上才检?避免停机时误?*/
#define LAT_WINDOW_MS  1500.0f      /* 指令后只观察 1.5s */

/* 单发触发时调用一?robot_cmd.c 的拨轮上升沿) */
void ShootLatencyKick(void)
{
    int i;
    lat_t0       = DWT_GetTimeline_ms();
    dbg_lat_ms   = -1.0f;
    dbg_lat_drop = 0.0f;
    dbg_lat_n    = 0;
    lat_armed    = 1;

    /* 后仰幅度:以触发瞬间的 Pitch 为基?*/
    if (imu_att == 0)
        imu_att = INS_GetAttitudePtr();  /* INS_Init 之后一定有?*/
    if (imu_att)
        pitch_p0 = imu_att->Pitch;
    dbg_pitch_delta   = 0.0f;
    dbg_pitch_peak_ms = -1.0f;

    /* 用当前值填满历?避免第一次比较时出现假的大落?*/
    for (i = 0; i < 4; i++)
    {
        lat_hist_l[i] = fabsf(friction_l->measure.speed_aps);
        lat_hist_r[i] = fabsf(friction_r->measure.speed_aps);
    }
    lat_hist_i = 0;
}

/* 1kHz 调用(robot_task.h 的电机任务循? */
void ShootLatencyDetect(void)
{
    float sl = fabsf(friction_l->measure.speed_aps);
    float sr = fabsf(friction_r->measure.speed_aps);
    uint8_t old_i;
    float dl, dr;

    /* --- 后仰幅度:Pitch 是连续量,不管有没有在观察都刷?方便直接看波?--- */
    if (imu_att)
    {
        dbg_pitch_now = imu_att->Pitch;
        if (lat_armed)
        {
            /* 取偏离基准的最大绝对?后仰/前倾都?看幅? */
            float d = fabsf(imu_att->Pitch - pitch_p0);
            if (d > dbg_pitch_delta)
            {
                dbg_pitch_delta   = d;
                dbg_pitch_peak_ms = DWT_GetTimeline_ms() - lat_t0;
            }
        }
    }

    if (!lat_armed)
    {
        lat_hist_l[lat_hist_i] = sl;
        lat_hist_r[lat_hist_i] = sr;
        lat_hist_i = (uint8_t)((lat_hist_i + 1) & 0x03);
        return;
    }

    old_i = (uint8_t)((lat_hist_i + 4 - LAT_LOOKBACK) & 0x03);
    dl = lat_hist_l[old_i] - sl;
    dr = lat_hist_r[old_i] - sr;

    if (sl > LAT_MIN_SPEED && sr > LAT_MIN_SPEED && dl > LAT_DROP_TH && dr > LAT_DROP_TH)
    {
        if (dbg_lat_n == 0) /* 只记第一发的时刻 */
        {
            dbg_lat_ms   = DWT_GetTimeline_ms() - lat_t0;
            dbg_lat_drop = dl;
        }
        dbg_lat_n++;
    }

    lat_hist_l[lat_hist_i] = sl;
    lat_hist_r[lat_hist_i] = sr;
    lat_hist_i = (uint8_t)((lat_hist_i + 1) & 0x03);

    if (DWT_GetTimeline_ms() - lat_t0 > LAT_WINDOW_MS)
        lat_armed = 0;
}

/* ==================== [修复] 停止后残留积分导致松手反向加?==================== */
/* 现象:打完弹松开拨轮(拨轮?)?摩擦轮会【反向加速】再慢慢停下.
 * 根因:dji_motor.c ?DJIMotorStop() 只置 stop_flag、【不?PID 状态?
 *          void DJIMotorStop(DJIMotor *motor) { motor->stop_flag = MOTOR_STOP; }
 *       ?DJIMotorControl() 在停止期间【仍然照常算 PID?只在最后把发送报文清?.
 *       于是 FRICTION_OFF 期间速度环误差恒?(0 - 40000) = -40000,
 *       积分项一路累积到 -IntegralLimit(-10000) 并锁在那?
 *       等电机被【重新使能】时,那个 -10000 立刻变成大电流指?-> 反向加?
 *       轮子倒转后误差反向、积分项慢慢泄放 -> 反向转速逐渐减小 -> "慢慢停下".
 * 修法:记录"上一次是停止状?,在【重新使能的那一拍】先把两?PID 的状态清?
 *       再放开电机.这样重新使能时是干净?PID,不会有残留冲?
 * 注意:这里只清 PID,不改任何 PID 参数,也不改电机模? */
static uint8_t friction_was_stopped = 0; // 1=上一拍处于停止状?
void ShootInit()
{
    /* [新增] 取一?IMU 姿态指??1kHz 的后仰幅度测量使?
     * 必须在这里取(INS_Init 已在 GimbalInit 里调用过),否则第一个单发之?     * ch14 ?Pitch 会一直是 0. */
    imu_att = INS_GetAttitudePtr();

    // 左摩擦轮
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 8, // 20
                .Ki = 0.5, // 1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE,
        },
        .motor_type = M3508};
    friction_config.can_init_config.tx_id = 2;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 1;  // 右摩擦轮,改txid和方向    
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

        CANComm_Init_Config_s shoot_comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x314,
            .rx_id = 0x313,
        },
        .recv_data_len = sizeof(Shoot_Upload_Data_s),
        .send_data_len = sizeof(Shoot_Ctrl_Cmd_s),
        .daemon_count = 10,
    };
    shoot_can_comm = CANCommInit(&shoot_comm_conf);


    

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

/* 机器人发射机构控制核心任?*/
void ShootTask()
{
    // 从cmd获取控制数据
    SubGetMessage(shoot_sub, &shoot_cmd_recv);

    /* [连发延迟] 拨盘开转(load_mode 变 BURSTFIRE)的上升沿 → 记录 T0，
     * 之后由 1kHz 的 ShootLatencyDetect 测"第一发摩擦轮掉速"的延迟, 结果写入 dbg_lat_ms。 */
    static uint8_t last_load_mode = 0xFF;
    if (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE && last_load_mode != LOAD_BURSTFIRE)
        ShootLatencyKick();
    last_load_mode = shoot_cmd_recv.load_mode;

    /* ---------- [移植] 刷新监测变量(放在模式分派之前,任何模式下都更新) ---------- */
    friction_l_speed_abs = fabsf(friction_l->measure.speed_aps); // 左轮取绝对?    
    friction_r_speed_abs = fabsf(friction_r->measure.speed_aps); // 右轮取绝对?    friction_speed_diff = friction_l_speed_abs - friction_r_speed_abs; // 左减?    friction_l_speed_raw = friction_l->measure.speed_aps;       // 带符?判断转向
    friction_r_speed_raw = friction_r->measure.speed_aps;
    friction_l_current = (float)friction_l->measure.real_current; // 诊断反馈?恒为0说明反馈丢了
    friction_r_current = (float)friction_r->measure.real_current;
    friction_l_temp = (float)friction_l->measure.temperature;   // 判断是否堵转发热
    friction_r_temp = (float)friction_r->measure.temperature;

    /* ---------- [诊断] 标量自证:不经过任何数?直接累加/取极?---------- */
    dbg_calls++;
    dbg_l_last = friction_l_speed_abs;
    dbg_t_last = DWT_GetTimeline_ms();
    if (friction_l_speed_abs > dbg_l_max) dbg_l_max = friction_l_speed_abs;
    if (friction_r_speed_abs > dbg_r_max) dbg_r_max = friction_r_speed_abs;
    if (fabsf(friction_speed_diff) > dbg_diff_max) dbg_diff_max = fabsf(friction_speed_diff);
    {
        float fl = fabsf(friction_l->measure.speed_aps); // 直接从电机反馈结构体?绕过中间变量
        float fr = fabsf(friction_r->measure.speed_aps);
        if (fl > dbg_fb_l_max) dbg_fb_l_max = fl;
        if (fr > dbg_fb_r_max) dbg_fb_r_max = fr;
    }

    //对shoot mode等于SHOOT_STOP的情况特殊处?直接停止所有电?紧急停?
    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);

        friction_was_stopped = 1; // [修复] 记住"已经停过"

        /* [修复] 停止期间【每一拍都?PID 状态?让积分项永远没机会累?
         * 原因:DJIMotorStop() 只置标志、不?PID,?DJIMotorControl() 在停止时
         * 仍照常算 PID. 于是误差恒为 (0-40000) 会让积分项一路上冲到 -10000 并锁?
         * 一旦重新使?那个 -10000 立刻变成大电流指?-> 摩擦轮【反向加速?
         * 之后再靠误差反向慢慢泄放 -> 表现?反向加速后慢慢停下".
         * 每拍清零?停止期间 PID 输出始终干净,重新使能时不会带残留冲击. */
        friction_l->motor_controller.speed_PID.ITerm = 0;
        friction_l->motor_controller.speed_PID.Last_ITerm = 0;
        friction_l->motor_controller.speed_PID.Iout = 0;
        friction_l->motor_controller.speed_PID.Output = 0;
        friction_l->motor_controller.speed_PID.Last_Output = 0;
        friction_l->motor_controller.current_PID.ITerm = 0;
        friction_l->motor_controller.current_PID.Last_ITerm = 0;
        friction_l->motor_controller.current_PID.Iout = 0;
        friction_l->motor_controller.current_PID.Output = 0;
        friction_l->motor_controller.current_PID.Last_Output = 0;

        friction_r->motor_controller.speed_PID.ITerm = 0;
        friction_r->motor_controller.speed_PID.Last_ITerm = 0;
        friction_r->motor_controller.speed_PID.Iout = 0;
        friction_r->motor_controller.speed_PID.Output = 0;
        friction_r->motor_controller.speed_PID.Last_Output = 0;
        friction_r->motor_controller.current_PID.ITerm = 0;
        friction_r->motor_controller.current_PID.Last_ITerm = 0;
        friction_r->motor_controller.current_PID.Iout = 0;
        friction_r->motor_controller.current_PID.Output = 0;
        friction_r->motor_controller.current_PID.Last_Output = 0;
    }
    else // 恢复运行
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        friction_was_stopped = 0;
    }

    // 如果上一次触发单发或3发指令的时间加上不应期仍然大于当前时?尚未休眠完毕),直接返回即可
    // 单发模式主要提供给能量机关激活使?以及英雄的射击大部分处于单发)
   


    CANCommSend(shoot_can_comm, (uint8_t *)&shoot_cmd_recv);

   


    // // 确定是否开启摩擦轮,后续可能修改为键鼠模式下始终开启摩擦轮(上场时建议一直开?
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        // ---- ?先确定目标转?----
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            friction_target_speed_abs = FRICTION_SPEED_REF_15;
            break;
        case SMALL_AMU_18:
            friction_target_speed_abs = FRICTION_SPEED_REF_18;
            break;
        case SMALL_AMU_30:
            friction_target_speed_abs = FRICTION_SPEED_REF_30;
            break;
        default: // 遥控器模式下 bullet_speed 恒为初?0,会落到这?跟随 30 ?日常射弹速度)
            friction_target_speed_abs = FRICTION_SPEED_REF_30;
            break;
        }

        // ---- ?直接下发目标转?前馈已移?速度环为?PI) ----
        if (friction_test_enable)
            friction_target_speed_abs = friction_test_speed_abs;

        DJIMotorSetRef(friction_l, friction_target_speed_abs);
        DJIMotorSetRef(friction_r, friction_target_speed_abs);
    }
    else // 关闭摩擦轮
    {
        /* [修复] 缓停:不用速度环急刹,改为停用电机输出,让轮子纯机械惰行.
         *
         * 原做?DJIMotorSetRef(...,0) 让速度环主动把 40000 刹到 0,停得很快.
         * 现改?DJIMotorStop(): dji_motor.c 里有
         *     if (motor->stop_flag == MOTOR_STOP)
         *         memset(sender_assignment[group].tx_buff + 2*num, 0, sizeof(uint16_t));
         * 会把该电机的 CAN 电流指令置零 -> 三相桥高?-> 不驱动也不制?
         * 轮子只靠减速箱/轴承摩擦和风阻减?表现为约 0.5~1s 的指数衰减缓?
         *
         * 必须同时?PID 状?否则重新使能时积分残留会造成冲击(反向加?. */
        friction_target_speed_abs = 0;
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);

        // ---- 左轮 PID 状态清?----
        friction_l->motor_controller.speed_PID.ITerm         = 0;
        friction_l->motor_controller.speed_PID.Last_ITerm    = 0;
        friction_l->motor_controller.speed_PID.Iout          = 0;
        friction_l->motor_controller.speed_PID.Output        = 0;
        friction_l->motor_controller.speed_PID.Last_Output   = 0;
        friction_l->motor_controller.current_PID.ITerm       = 0;
        friction_l->motor_controller.current_PID.Last_ITerm  = 0;
        friction_l->motor_controller.current_PID.Iout        = 0;
        friction_l->motor_controller.current_PID.Output      = 0;
        friction_l->motor_controller.current_PID.Last_Output = 0;

        // ---- 右轮 PID 状态清?----
        friction_r->motor_controller.speed_PID.ITerm         = 0;
        friction_r->motor_controller.speed_PID.Last_ITerm    = 0;
        friction_r->motor_controller.speed_PID.Iout          = 0;
        friction_r->motor_controller.speed_PID.Output        = 0;
        friction_r->motor_controller.speed_PID.Last_Output   = 0;
        friction_r->motor_controller.current_PID.ITerm       = 0;
        friction_r->motor_controller.current_PID.Last_ITerm  = 0;
        friction_r->motor_controller.current_PID.Iout        = 0;
        friction_r->motor_controller.current_PID.Output      = 0;
        friction_r->motor_controller.current_PID.Last_Output = 0;
    }

    // 开关弹舱盖
    if (shoot_cmd_recv.lid_mode == LID_CLOSE)
    {
        //...
    }
    else if (shoot_cmd_recv.lid_mode == LID_OPEN)
    {
        //...
    }

    if (CANCommIsOnline(shoot_can_comm))
   {
    shoot_feedback_data = *(Shoot_Upload_Data_s *)CANCommGet(shoot_can_comm);
   }

    // 反馈数据,目前暂时没有要设定的反馈数据,后续可能增加应用离线监测以及卡弹反馈
    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
    friction_l_speed = friction_l->measure.speed_aps;

    /* [新增] ?RTT 发给 VOFA+ (200Hz):摩擦轮目?转速差/左右实际,
     * 以及拨盘的转?电流/当前射频档位,?7 通道.
     * 注意:friction_* 这些变量在本任务前面已经刷新?这里是最新? */
    RttSend();

}
