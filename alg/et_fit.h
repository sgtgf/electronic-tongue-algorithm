/**
 * @file    et_fit.h
 * @brief   电子舌正弦拟合核心接口（单通道拟合 + 自动估频）
 *
 * 本头文件属于算法层公共接口：单通道拟合、FFT 粗估频、最小二乘细化都在这里
 * 单独暴露；双通道拟合并对比的聚合入口见 et_api.h，固件主流程也可以绕开
 * et_process 直接调用这三个函数（app/app_fw_main.c 的粗估/细化段就是这样）。
 */

#ifndef ET_FIT_H
#define ET_FIT_H

#include "et_types.h"

/**
 * @brief  对单通道信号做最小二乘正弦拟合（含直流与各阶谐波）
 *
 * 模型：y(t) = A0 + sum_{k=1..m}[ a_k*sin(2*pi*k*f*t) + b_k*cos(2*pi*k*f*t) ]，
 * 拟合得到 a_k、b_k 后合成 A_k = sqrt(a_k^2+b_k^2)、phi_k = atan2(b_k,a_k)。
 *
 * @param  y       [in]  采样序列，长度 n，信号单位
 * @param  n       [in]  采样点数，1..ET_MAX_N，且必须 >= p+1
 * @param  fs      [in]  采样率，Hz，> 0
 * @param  f       [in]  基波频率，Hz，> 0，且 m*f < fs/2
 * @param  m       [in]  谐波阶数，1..ET_MAX_M
 * @param  use_dc  [in]  1：模型含直流项；0：不含
 * @param  sig     [out] 拟合结果（a0/amp/freq/phase_deg/thd/res_pp/res_rms）
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_N(1) 指针为空 / n 非法 / n 不足以确定参数 / fs、f 非法 / 最高阶超奈奎斯特；
 *         ET_ERR_M(2) 阶数非法；
 *         ET_ERR_SINGULAR(3) 法方程奇异（对角元 <= 0）。
 */
uint8_t et_fit_signal(const float *y, uint32_t n, float fs, float f,
                      uint8_t m, uint8_t use_dc, et_sig_t *sig);

/**
 * @brief  用 radix-2 FFT + 三点抛物线插值自动估计单通道信号基频
 *
 * 步骤：
 *   1) 先减去原 n 点均值（不去均值时直流泄漏会把谱峰锁到 bin 1）；
 *   2) 把序列补零到 nfft = ET_FFT_PAD*n（仍是 2 的幂）后做 radix-2 FFT；
 *   3) 在 1..nfft/2-1 号 bin 中找幅度最大 bin（跳过直流和奈奎斯特 bin）；
 *   4) 在峰值 bin 及左右各 1 个 bin 上对"对数功率"做三点抛物线插值，得到亚 bin 频率。
 *
 * @param  x      [in]  采样序列，长度 n
 * @param  n      [in]  采样点数，必须是 2 的幂，8..ET_MAX_N
 * @param  fs     [in]  采样率，Hz，> 0
 * @param  f_out  [out] 估计出的基波频率，Hz
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_N(1) 指针为空 / n 不是 2 的幂 / n 越界 / fs 非法 / 信号无能量。
 */
uint8_t et_estimate_freq(const float *x, uint32_t n, float fs, float *f_out);

/**
 * @brief  以 f_coarse 为初值做局部最小二乘细化，把频率估到 1e-6 相对精度
 *
 * 为什么需要它：et_estimate_freq 的三点抛物线插值是在 FFT 谱峰上插值，
 * 谱峰位置受矩形窗旁瓣（尤其是负频率镜像的泄漏）影响，存在系统性偏差。
 * 实测 fs=64000、n=4096、f=1000、1% 噪声时相对误差 3.5e-5 ~ 4.1e-5（无噪声时
 * 也有 3.7e-5），达不到固件要求的 1e-5。本函数改用"残差最小"判据，在
 * f_coarse ± 1 个原始 FFT bin（bin = fs/n）内搜索最小二乘残差最小的频率。
 *
 * 判据：对去均值后的信号做单频 2 参数最小二乘（模型 a*sin(w*i)+b*cos(w*i)），
 *       代价函数为残差平方和 RSS(f)；对纯正弦而言 RSS(f_true)=0，故最小值
 *       理论上正好落在真实频率上，不存在谱峰插值那种系统偏差。
 *
 * 实现：
 *   1) 在 f_coarse ± 1 个 bin 内等间隔取 5 点算 RSS，选出最小的一段；
 *   2) 在以最优点为中心的 1/2 区间（约 1 个 bin 宽）上做黄金分割迭代
 *      ET_REFINE_ITERS 次，区间每次乘 0.618；
 *   3) 返回最终区间中点。
 *   每次 RSS 求值需要两遍扫描（第一遍解 2x2 法方程，第二遍直接累加残差平方），
 *   共约 25 次求值；纯 float、全静态、无动态分配。
 *
 * @param  x        [in]  采样序列，长度 n（一般就是粗采数据）
 * @param  n        [in]  采样点数，8..ET_MAX_N，不要求是 2 的幂
 * @param  fs       [in]  采样率，Hz，> 0（必须用平台回填的"实际"采样率）
 * @param  f_coarse [in]  粗估频率，Hz，必须 > 0 且 < fs/2；偏差应在 0.5 个 bin 内
 * @param  f_out    [out] 细化后的频率，Hz
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_N(1) 指针为空 / n 越界 / fs、f_coarse 非法 / 搜索区间退化。
 *
 * 注意：et_process 在 cfg.f0 == 0 时先调 et_estimate_freq 粗估，再自动调用本函数
 *       在 ±1 个原始 bin 内细化。cfg.f0 > 0 时"输入频率固定"——不用本函数估
 *       输入频率，输入直接用 cfg.f0 拟合；但输出通道仍会以 f_in 为初值做一次
 *       ±1 bin 细化（ET_REFINE_FREQ_DIFF=1 时），得到独立的 f_out。所以 f0 > 0
 *       说的是"输入不估频"，不是"整个流程不细化"。需要自己控制估频流程时，
 *       也可按"粗估 -> 细化 -> 填 cfg.f0"的顺序直接调用。
 */
uint8_t et_refine_freq(const float *x, uint32_t n, float fs, float f_coarse, float *f_out);

#endif /* ET_FIT_H */
