/**
 * @file    et_types.h
 * @brief   电子舌正弦拟合算法 —— 公共数据类型、结构体与错误码
 *
 * 单位约定：频率 Hz，时间 s，相位 度，幅值/直流/残差为信号原始单位（无量纲或 V，
 * 由采集前端决定），残差占峰峰比 res_pp 为无量纲比值。
 */

#ifndef ET_TYPES_H
#define ET_TYPES_H

#include <stdint.h>

#include "et_config.h"

/* ------------------------------ 错误码 ------------------------------ */

#define ET_OK           0u  /**< 成功 */
#define ET_ERR_N        1u  /**< 点数/参数非法：n 为 0 或超过 ET_MAX_N、n 不足以确定 p 个参数、
                                 fs/f0 非法、最高阶谐波超过奈奎斯特频率、
                                 f0=0（自动估频）但 n 不是 2 的幂、指针为空等 */
#define ET_ERR_M        2u  /**< 谐波阶数非法：m_in 或 m_out 不在 1..ET_MAX_M 范围内 */
#define ET_ERR_SINGULAR 3u  /**< 法方程矩阵奇异：Cholesky 分解时对角元 <= 0 */
#define ET_ERR_AMP0     4u  /**< 输入信号基波幅值为 0，无法计算增益与相位差 */
#define ET_ERR_BUF      5u  /**< 缓冲区不足：et_pack_frame 的 buf 为空或 buf_size < ET_FRAME_LEN */

/* ------------------------------ 处理配置 ------------------------------ */

/**
 * @brief 一次处理的输入配置（由调用者填写，算法只读）
 */
typedef struct {
    float    fs;       /**< 采样率，Hz，必须 > 0 */
    float    f0;       /**< 激励基频，Hz。> 0：固定使用该值；== 0：由输入信号自动估计 */
    uint8_t  m_in;     /**< 输入信号谐波阶数，1..ET_MAX_M（不含直流） */
    uint8_t  m_out;    /**< 输出信号谐波阶数，1..ET_MAX_M（不含直流） */
    uint8_t  use_dc;   /**< 1：模型含直流项 A0；0：不含 */
    uint32_t n;        /**< 采样点数，1..ET_MAX_N */
} et_config_t;

/* ------------------------------ 拟合结果 ------------------------------ */

/**
 * @brief 单通道（输入或输出）的拟合结果
 */
typedef struct {
    float a0;        /**< 直流分量 A0；use_dc=0 时置 0，信号单位 */
    float amp;       /**< 基波（k=1）幅值 A1，信号单位 */
    float freq;      /**< 基波频率，Hz */
    float phase_deg; /**< 基波相位 phi1 = atan2(b1,a1)，度，范围 (-180, 180] */
    float thd;       /**< 总谐波失真（幅值比）：sqrt(sum_{k>=2} A_k^2) / A1，A1=0 时置 0 */
    float res_pp;    /**< 残差指标：max|r| / (max(y)-min(y))，无量纲；峰峰值为 0 时置 0 */
    float res_rms;   /**< 残差均方根 sqrt(mean(r^2))，信号单位 */
} et_sig_t;

/* ------------------------------ 对比结果 ------------------------------ */

/**
 * @brief 输入/输出双通道拟合与对比结果（et_process 的输出）
 */
typedef struct {
    et_sig_t in;             /**< 输入信号拟合结果 */
    et_sig_t out;            /**< 输出信号拟合结果 */
    float    gain;           /**< 增益 = A1_out / A1_in，无量纲 */
    float    phase_diff_deg; /**< 相位差 = phi1_out - phi1_in，度，折到 (-180, 180] */
    float    freq_diff_hz;   /**< 频率差 = f_out - f_in，Hz（ET_REFINE_FREQ_DIFF=1 时输出频率独立
                                  细化，才有物理意义；=0 时输出沿用 f_in，恒为 0） */
    uint8_t  status;         /**< 处理状态码：0 成功，其余为 ET_ERR_* */
} et_result_t;

#endif /* ET_TYPES_H */
