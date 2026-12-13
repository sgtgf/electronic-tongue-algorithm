/**
 * @file    et_frame.h
 * @brief   结果打包成 60 字节定长帧（小端序）+ CRC16 校验
 *
 * 帧格式（总长 60 字节）：
 *   偏移  长度  内容
 *   0     2     帧头 0xAA 0x55
 *   2     1     协议版本（=ET_FRAME_VER=1）
 *   3     1     状态码（et_result_t.status，0 成功）
 *   4     2     序号 seq（uint16，小端）
 *   6     4     输入基波幅值  in.amp        (float32，小端)
 *   10    4     输入基波频率  in.freq  Hz
 *   14    4     输入基波相位  in.phase_deg 度
 *   18    4     输入 THD      in.thd
 *   22    4     输入残差占峰峰 in.res_pp
 *   26    4     输出基波幅值  out.amp
 *   30    4     输出基波频率  out.freq
 *   34    4     输出基波相位  out.phase_deg
 *   38    4     输出 THD      out.thd
 *   42    4     输出残差占峰峰 out.res_pp
 *   46    4     增益          gain
 *   50    4     相位差        phase_diff_deg
 *   54    4     频率差        freq_diff_hz
 *   58    2     CRC16（初值 0xFFFF，多项式 0xA001，覆盖 0..57 共 58 字节，小端存放）
 *
 * 说明：任务书把字段清单写成 "6-8 输入幅值/频率/相位、18-19 输入 THD/残差占峰峰、
 * 26-28 输出幅值/频率/相位、38-39 输出 THD/残差、46-48 增益/相位差/频率差"，
 * 指的是"起始偏移-字段个数-1"；本表按 4 字节 float 展开后正好 60 字节。
 */

#ifndef ET_FRAME_H
#define ET_FRAME_H

#include "et_types.h"

/**
 * @brief  把对比结果打包成 60 字节结果帧
 *
 * @param  res       [in]  对比结果（含状态码），不可为空
 * @param  seq       [in]  帧序号，原样写入偏移 4..5
 * @param  buf       [out] 输出缓冲区，长度至少 buf_size 字节
 * @param  buf_size  [in]  缓冲区长度，字节；必须 >= ET_FRAME_LEN(60)
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_BUF(5) res 或 buf 为空，或 buf_size < 60（缓冲区不足）。
 */
uint16_t et_pack_frame(const et_result_t *res, uint16_t seq,
                       uint8_t *buf, uint16_t buf_size);

#endif /* ET_FRAME_H */
