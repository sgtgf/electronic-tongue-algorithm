/**
 * @file    et_compare.h
 * @brief   输入/输出两组拟合参数的对比（增益、相位差、频率差）
 */

#ifndef ET_COMPARE_H
#define ET_COMPARE_H

#include "et_types.h"

/**
 * @brief  由输入、输出单通道拟合结果计算对比参数，并写入 res 的公共字段
 *
 * gain           = A1_out / A1_in
 * phase_diff_deg = phi1_out - phi1_in，折到 (-180, 180]
 * freq_diff_hz   = f_out - f_in
 *
 * @param  sig_in  [in]  输入信号拟合结果
 * @param  sig_out [in]  输出信号拟合结果
 * @param  res     [in,out] 对比结果结构体（in/out 字段应已填好，本函数写 gain 等字段）
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_N(1) 指针为空；
 *         ET_ERR_AMP0(4) 输入基波幅值为 0，无法计算增益/相位差。
 */
uint8_t et_compare(const et_sig_t *sig_in, const et_sig_t *sig_out, et_result_t *res);

#endif /* ET_COMPARE_H */
