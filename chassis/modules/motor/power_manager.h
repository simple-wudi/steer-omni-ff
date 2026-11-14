/**
 * @file    power_manager.h
 * @brief   底盘功率模型 + 功率限幅 + 功率分配（移植自 304 战队 PowerManager，MIT）
 *
 * @details
 *   原工程：https://github.com/.../PowerManager（天津工业大学 304 战队 付晟君）
 *   模型形式（K0~K5 由作者用功率计实测拟合，论文级的"查表式"经验模型）：
 *
 *       W = K0
 *         + K1 * I
 *         + K2 * N
 *         + K3 * I * N
 *         + K4 * I * I
 *         + K5 * N * N
 *
 *   其中：
 *     I = 电机反馈电流原始值 / real_current_conversion（本工程统一取 1000）
 *     N = 电机**转子**转速，单位 rpm（本工程 = speed_aps / 6）
 *
 *   ⚠️ 不用减速比！模型拟合的就是"电调输入功率 ↔ 转子电流 / 转子转速"，
 *      换减速箱不影响这个关系。这一点比 RM2024 三参数模型安全：
 *      那边要用 REDUCTION_RATIO_WHEEL，而本仓库 robot_def.h 里是 14.0，
 *      steering.h 里半舵实际是 19.2032，一旦用错功率会虚高 37%。
 *
 *   与 304 原版的差异（为了半舵底盘）：
 *     1) 原版固定 4 电机，这里改成运行期 motor_cnt（半舵 = 2 只驱动 3508）；
 *     2) 原版按 error 分配，左右轮功率会不等 → 半舵会画龙/打滑；
 *        这里默认用 **统一比例缩放**（uniform），两只轮子乘同一个系数，
 *        轮速比完全不变，从根上避免差速引起的打滑；
 *     3) 新增转向电机功率预留：半舵的 2 只 6020 不在本模块限幅，
 *        但它们的功耗要从总预算里扣掉（否则小陀螺时实际总功率会超）。
 */

#ifndef POWER_MANAGER_H
#define POWER_MANAGER_H

#include <stdint.h>

/* ============================== 可调参数 ============================== */

/**
 * @brief 底盘功率上限(W)
 * @note  裁判系统在线时会用 GameRobotState.chassis_power_limit 覆盖本值；
 *        本值只作为断连/台架时的兜底。
 *        哨兵规则（2026 赛季 3.1.3）：底盘功率上限 100W。
 */
#define PM_CHASSIS_POWER_LIMIT_W     100.0f

/** 安全裕度：实际可用功率 = 上限 × (1 - α)，留 2% 给模型误差 */
#define PM_POWER_COMPENSATION_ALPHA  0.02f

/** 本模块支持的最大电机数（数组上限，运行期用 motor_cnt） */
#define PM_MAX_MOTORS                4

/**
 * @brief 转向功率最多占用的预算比例(0~1)
 * @note  304 战队哨兵(4 舵 + 4 轮)用的是 50%。本车只有 2 只 6020，
 *        但转向瞬时电流会顶得很高（急打舵/小陀螺反向），因此仍取 0.5：
 *        正常巡航时转向只吃几瓦，驱动仍能拿到 90W+；
 *        只有转向真的爆发时才把驱动最低压到 ~50W，保证不超总功率。
 */
#define PM_STEER_BUDGET_RATE         0.50f

/** 转向功率抖动预留(W)：转向电流采样有延迟，多留一点防止瞬时超调 */
#define PM_STEER_POWER_RESERVE       5.0f

/** 转向功率保守系数：估算值放大一点，宁可少给驱动也不超总功率 */
#define PM_STEER_POWER_SCALE         1.15f

/**
 * @brief 缓冲能量"额度"模式开关
 * @note  1 = 裁判缓冲能量高于 reserve 时，允许底盘主动超功率消耗额度(加速爆发)；
 *        0 = 只用裁判下发的硬上限（默认，先求稳）。
 *        调车稳定后再考虑打开，见 PowerAllocBufferBonus()。
 */
#define PM_BUFFER_BONUS_ENABLE       0

/* ===================== 304 战队实测参数（M3508 / GM6020） =====================
 * 来源：PowerManager/README.md "自测参数" 一节，作者用功率计实测拟合。
 * 注意：这些是"快速跑通 + 初步可用"的参数，不同电机/电调/供电结构会有差异，
 *       正式比赛前建议按 README 的 Fitting.py 重新采样拟合。
 * 电流尺度：反馈电流原始值 / 1000。
 */
#define PM_M3508_K0                 0.65213f
#define PM_M3508_K1                (-0.15659f)
#define PM_M3508_K2                 0.00041660f
#define PM_M3508_K3                 0.00235415f
#define PM_M3508_K4                 0.20022f
#define PM_M3508_K5                 1.08e-7f

#define PM_GM6020_K0                0.7507578f
#define PM_GM6020_K1               (-0.0759636f)
#define PM_GM6020_K2               (-0.00153397f)
#define PM_GM6020_K3                0.01225624f
#define PM_GM6020_K4                0.19101805f
#define PM_GM6020_K5                0.0000066450f

/** 反馈原始电流 → 模型输入电流 的换算系数（与原版 real_current_conversion 一致） */
#define PM_CURRENT_CONVERSION       1000.0f

/* ============================== 数据结构 ============================== */

/** 单电机功率模型参数 */
typedef struct
{
    float k0, k1, k2, k3, k4, k5; /**< 拟合系数，见文件头公式 */
    float current_conversion;     /**< 反馈原始电流 → 模型输入（用 PM_CURRENT_CONVERSION） */
} PowerMotorModel_s;

/* ================================ 接口 ================================ */

/**
 * @brief 通用初始化
 * @param conv 反馈电流换算系数，填 PM_CURRENT_CONVERSION 即可
 */
void PowerMotorModelInit(PowerMotorModel_s *m,
                         float k0, float k1, float k2, float k3, float k4, float k5,
                         float conv);

/** @brief 用 304 实测的 M3508 参数初始化（驱动轮 3508 用这个） */
void PowerMotorModelInitM3508(PowerMotorModel_s *m);

/** @brief 用 304 实测的 GM6020 参数初始化（转向 6020 用这个，只做功率估算） */
void PowerMotorModelInitGm6020(PowerMotorModel_s *m);

/**
 * @brief 预测单个电机在该电流/转速下的输入功率(W)
 *
 * @param current_raw 电流原始值（PID 即将下发的值，或反馈值），±16384 量纲
 * @param speed_rpm   **转子**转速，单位 rpm，带符号
 * @return 预测功率(W)；制动工况(I 与 N 反号)时机械项为负，可能返回负值
 *
 * @note 线性项、平方项都用绝对值（与拟合时一致），只有 I*N 保留符号，
 *       这样"刹车/发电"时不会被误算成耗电。
 */
float PowerMotorPredictPower(const PowerMotorModel_s *m, float current_raw, float speed_rpm);

/**
 * @brief 计算"统一比例缩放系数"：让所有电机按同一个比例降流，从而不改变轮速比
 *
 * @param models     电机模型指针数组
 * @param current_raw 各电机 PID 期望电流（原始值）
 * @param speed_rpm   各电机转子转速（rpm）
 * @param count       电机数量（半舵 = 2）
 * @param budget_w    可用于这些电机的功率预算(W)
 * @return 缩放系数 r ∈ [0, 1]，1 表示不用限幅
 *
 * @details
 *   把每个电机的模型对 r 展开：
 *       P_i(r) = k4·(I_i·r)² + (k1·|I_i| + k3·I_i·N_i)·r + (k0 + k2·|N_i| + k5·N_i²)
 *   求和后仍是一元二次方程 A·r² + B·r + C = budget，直接解析求根，
 *   比二分法快且没有迭代收敛问题。
 *
 *   为什么用"统一比例"而不是按 error 分配：
 *     半舵是两轮差速结构，左右电流不等会直接产生横摆力矩 → 车画龙、轮子打滑。
 *     乘同一个比例可以保证"左轮电流 : 右轮电流"始终等于 PID 期望的比值，
 *     航向完全不受功率限幅影响。
 */
float PowerCalcUniformScale(const PowerMotorModel_s *const *models,
                            const float *current_raw,
                            const float *speed_rpm,
                            uint8_t count,
                            float budget_w);

/**
 * @brief 舵轮/半舵的预算拆分：转向先记账，剩下的给驱动
 *
 * @param total_limit  本周期总功率预算(W)
 * @param steer_power  转向电机预测功率(W)，由上层用 GM6020 模型估算后传入
 * @param steer_rate   转向最多可扣减的比例(0~1)，传 PM_STEER_BUDGET_RATE
 * @return 驱动电机可用的功率预算(W)
 *
 * @details
 *   扣减额 = min(转向预测功率 + PM_STEER_POWER_RESERVE, total_limit × steer_rate)。
 *   这样正常巡航时转向只占几瓦，驱动能拿到几乎全部预算；只有转向真的爆发时，
 *   驱动才会被压到 (1-steer_rate) 的保底值，避免总功率越界。
 */
float PowerAllocSteerBudget(float total_limit, float steer_power, float steer_rate);

/**
 * @brief 缓冲能量额度（可选，PM_BUFFER_BONUS_ENABLE=1 时生效）
 * @param buffer_energy 裁判系统缓冲能量(J)
 * @param reserve       保留不用的额度(J)
 * @param horizon       额度分摊时长(s)
 * @param max_bonus     最大超额(W)
 * @return 可以额外增加的功率(W)
 */
float PowerAllocBufferBonus(float buffer_energy, float reserve, float horizon, float max_bonus);

#endif /* POWER_MANAGER_H */
