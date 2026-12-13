/**
 * @file    et_frame.c
 * @brief   结果打包成 60 字节定长帧（小端序）+ CRC16 校验实现
 *
 * CRC 参数：初值 0xFFFF，多项式 0xA001（CRC-16/MODBUS，反射多项式），
 *           输入/输出均不反转、不异或最终值；覆盖帧内偏移 0..57 共 58 字节，
 *           结果按小端写在偏移 58..59。
 */

#include <string.h>

#include "et_frame.h"

/**
 * @brief  按小端序写入 16 位无符号整数
 *
 * @param  dst [out] 目标缓冲区（至少 2 字节）
 * @param  v   [in]  待写入的值
 */
static void et_put_u16le(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
}

/**
 * @brief  把 float 的原 32 位 IEEE-754 位模式按小端序写入缓冲区
 *
 * @param  dst [out] 目标缓冲区（至少 4 字节）
 * @param  v   [in]  待写入的浮点数
 *
 * 说明：先 memcpy 到 uint32_t 再按字节拆开，保证在大端主机上也输出小端帧；
 * 前提是平台 float 为 32 位 IEEE-754 单精度（PC 与 Cortex-M 均满足）。
 */
static void et_put_f32le(uint8_t *dst, float v)
{
    uint32_t u;

    memcpy(&u, &v, sizeof(u));
    dst[0] = (uint8_t)(u & 0xFFu);
    dst[1] = (uint8_t)((u >> 8) & 0xFFu);
    dst[2] = (uint8_t)((u >> 16) & 0xFFu);
    dst[3] = (uint8_t)((u >> 24) & 0xFFu);
}

/**
 * @brief  CRC-16/MODBUS 计算（初值 0xFFFF，多项式 0xA001）
 *
 * @param  data [in] 数据首地址
 * @param  len  [in] 数据长度，字节
 * @return 16 位 CRC 值
 */
static uint16_t et_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t b;

    for (i = 0u; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (b = 0u; b < 8u; b++) {
            if ((crc & 1u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

/**
 * @brief  把对比结果打包成 60 字节结果帧（帧格式见 et_frame.h）
 *
 * @param  res       [in]  对比结果（含状态码），不可为空
 * @param  seq       [in]  帧序号，写入偏移 4..5（小端）
 * @param  buf       [out] 输出缓冲区，长度至少 buf_size 字节
 * @param  buf_size  [in]  缓冲区长度，字节，必须 >= ET_FRAME_LEN(60)
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_BUF(5) res 或 buf 为空，或 buf_size < 60（缓冲区不足）。
 */
uint16_t et_pack_frame(const et_result_t *res, uint16_t seq,
                       uint8_t *buf, uint16_t buf_size)
{
    uint16_t crc;

    if ((res == NULL) || (buf == NULL) || (buf_size < ET_FRAME_LEN)) {
        return ET_ERR_BUF;
    }

    buf[0] = 0xAAu;
    buf[1] = 0x55u;
    buf[2] = (uint8_t)ET_FRAME_VER;
    buf[3] = res->status;
    et_put_u16le(&buf[4], seq);

    et_put_f32le(&buf[6], res->in.amp);
    et_put_f32le(&buf[10], res->in.freq);
    et_put_f32le(&buf[14], res->in.phase_deg);
    et_put_f32le(&buf[18], res->in.thd);
    et_put_f32le(&buf[22], res->in.res_pp);

    et_put_f32le(&buf[26], res->out.amp);
    et_put_f32le(&buf[30], res->out.freq);
    et_put_f32le(&buf[34], res->out.phase_deg);
    et_put_f32le(&buf[38], res->out.thd);
    et_put_f32le(&buf[42], res->out.res_pp);

    et_put_f32le(&buf[46], res->gain);
    et_put_f32le(&buf[50], res->phase_diff_deg);
    et_put_f32le(&buf[54], res->freq_diff_hz);

    crc = et_crc16(buf, (uint16_t)(ET_FRAME_LEN - 2u));
    et_put_u16le(&buf[58], crc);
    return ET_OK;
}
