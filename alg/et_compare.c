/**
 * @file    et_compare.c
 * @brief   输入/输出两组拟合参数的对比实现
 */

#include "et_compare.h"

/**
 * @brief  由输入、输出单通道拟合结果计算增益、相位差、频率差
 *
 * @param  sig_in  [in]     输入信号拟合结果（amp 必须 > 0）
 * @param  sig_out [in]     输出信号拟合结果
 * @param  res     [in,out] 结果结构体（in/out 已填好，本函数写三个差值字段）
 *
 * 计算式：
 *   gain           = amp_out / amp_in
 *   phase_diff_deg = phase_out - phase_in，逐次加减 360 度折到 (-180, 180]
 *   freq_diff_hz   = freq_out - freq_in
 *
 * @return ET_OK(0) 成功；ET_ERR_N(1) 指针为空；ET_ERR_AMP0(4) 输入幅值为 0。
 */
uint8_t et_compare(const et_sig_t *sig_in, const et_sig_t *sig_out, et_result_t *res)
{
    float d;

    if ((sig_in == NULL) || (sig_out == NULL) || (res == NULL)) {
        return ET_ERR_N;
    }
    if (!(sig_in->amp > 0.0f)) {
        return ET_ERR_AMP0; /* 输入基波幅值为 0，增益/相位差无意义 */
    }

    res->gain = sig_out->amp / sig_in->amp;

    d = sig_out->phase_deg - sig_in->phase_deg;
    while (d > 180.0f) {
        d -= 360.0f;
    }
    while (d <= -180.0f) {
        d += 360.0f;
    }
    res->phase_diff_deg = d;

    res->freq_diff_hz = sig_out->freq - sig_in->freq;
    return ET_OK;
}
