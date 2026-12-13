/**
 * @file    et_api.h
 * @brief   电子舌正弦拟合算法对外聚合入口
 *
 * 典型调用顺序（PC 端见 app/app_main.c）：
 *   1) 采集/读入输入、输出两路等长同步采样序列；
 *   2) 填 et_config_t（fs、f0、m_in、m_out、use_dc、n）；
 *   3) 调用 et_process()，得到 et_result_t；
 *   4) 需要上传/落盘时调用 et_pack_frame() 打包。
 *
 * 注意：本头文件是双通道拟合的聚合入口，不是唯一入口——单通道拟合
 *       et_fit_signal、FFT 粗估频 et_estimate_freq、最小二乘细化 et_refine_freq
 *       都在 et_fit.h 中单独暴露，固件主流程可以按需直接调用（app/app_fw_main.c
 *       的"粗估 -> 细化 -> 精采"就是这种用法）。
 *
 * 约束：算法层只依赖 stdint.h / math.h / string.h 与 alg/ 内部头文件，
 *       不包含任何 stdio.h、厂商头文件；全部单精度 float；全静态分配；
 *       静态工作区意味着本模块不可重入（不可多线程同时调用）。
 */

#ifndef ET_API_H
#define ET_API_H

#include "et_types.h"
#include "et_fit.h"
#include "et_compare.h"
#include "et_frame.h"

/**
 * @brief  电子舌正弦拟合主入口：输入、输出双通道拟合并对比
 *
 * 流程：
 *   1) 校验配置；cfg.f0 > 0 时固定使用该频率；cfg.f0 == 0 时先由输入信号做
 *      FFT 粗估频，再自动做 ±1 个原始 bin 的最小二乘细化；
 *   2) ET_REFINE_FREQ_DIFF=1（默认）时，以 f_in 为初值对输出再细化出 f_out，
 *      输出通道用 f_out 拟合，freq_diff_hz = f_out - f_in 才有物理意义；
 *      置 0 时输出沿用 f_in，频率差恒为 0（旧行为）；
 *   3) 分别对 in、out 做最小二乘正弦拟合（含直流可选、m 阶谐波）；
 *   4) 计算增益 gain、相位差 phase_diff_deg、频率差 freq_diff_hz。
 *
 * @param  in   [in]  输入信号采样序列，长度 cfg->n，信号单位
 * @param  out  [in]  输出信号采样序列，长度 cfg->n，信号单位（须与 in 同步等长）
 * @param  cfg  [in]  处理配置（n/fs/f0/m_in/m_out/use_dc）
 * @param  res  [out] 处理结果；失败时内部清零，status 置为错误码
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_N(1) 参数/点数非法；
 *         ET_ERR_M(2) 谐波阶数非法；
 *         ET_ERR_SINGULAR(3) 法方程奇异（对角元 <= 0）；
 *         ET_ERR_AMP0(4) 输入基波幅值为 0。
 */
uint8_t et_process(const float *in, const float *out,
                   const et_config_t *cfg, et_result_t *res);

#endif /* ET_API_H */
