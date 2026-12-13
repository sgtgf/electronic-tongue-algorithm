/**
 * @file    port_csv.c
 * @brief   PC 仿真移植层：CSV 读写实现
 *
 * 只做文本解析与拼装，不做任何算法计算；算法计算全部在 alg/ 层。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "port_csv.h"

#define PORT_CSV_LINE_MAX 512u /* 单行最大字节数（含换行符与结束符） */

/**
 * @brief  跳过行首的 UTF-8 BOM 与空白字符
 *
 * @param  p [in] 行首指针
 * @return 指向第一个非空白字符的指针
 */
static const char *port_skip_head(const char *p)
{
    /* 去掉 UTF-8 BOM：EF BB BF */
    if ((((unsigned char)p[0]) == 0xEFu) &&
        (((unsigned char)p[1]) == 0xBBu) &&
        (((unsigned char)p[2]) == 0xBFu)) {
        p += 3;
    }
    while ((*p == ' ') || (*p == '\t') || (*p == '\r') || (*p == '\n')) {
        p++;
    }
    return p;
}

/**
 * @brief  解析一行中的两个浮点数
 *
 * @param  line [in]  行首指针（已去掉 BOM 与行首空白）
 * @param  v0   [out] 第 1 个数
 * @param  v1   [out] 第 2 个数
 *
 * @return 1  解析成功；
 *         0  空行或注释行（调用者应跳过）；
 *        -1  格式错误（如只有一个数、非数字开头）。
 */
static int port_parse_2col(const char *line, float *v0, float *v1)
{
    char *end = NULL;
    const char *p = line;
    float a;
    float b;

    if ((*p == '\0') || (*p == '#') || (*p == ';')) {
        return 0; /* 空行 / 注释行 */
    }
    a = strtof(p, &end);
    if (end == p) {
        return -1; /* 不是数字开头（可能是表头） */
    }
    p = end;
    while ((*p == ' ') || (*p == '\t') || (*p == ',') || (*p == ';')) {
        p++;
    }
    if ((*p == '\0') || (*p == '\r') || (*p == '\n') || (*p == '#')) {
        return -1; /* 只有一列 */
    }
    b = strtof(p, &end);
    if (end == p) {
        return -1;
    }
    *v0 = a;
    *v1 = b;
    return 1;
}

/**
 * @brief  读取两列 CSV（实现说明见 port_csv.h）
 *
 * @param  path     [in]  CSV 文件路径
 * @param  buf_in   [out] 输入信号缓冲区
 * @param  buf_out  [out] 输出信号缓冲区
 * @param  cap      [in]  缓冲区容量（元素个数）
 * @param  out_n    [out] 实际采样点数
 *
 * @return PORT_CSV_OK(0) / PORT_CSV_ERR_ARG(-1) / PORT_CSV_ERR_OPEN(-2) /
 *         PORT_CSV_ERR_FORMAT(-3) / PORT_CSV_ERR_CAP(-4) / PORT_CSV_ERR_EMPTY(-5)
 */
int port_csv_read_2col(const char *path, float *buf_in, float *buf_out,
                       uint32_t cap, uint32_t *out_n)
{
    FILE *fp;
    char line[PORT_CSV_LINE_MAX];
    uint32_t n = 0u;
    int header_done = 0;

    if ((path == NULL) || (buf_in == NULL) || (buf_out == NULL) ||
        (out_n == NULL) || (cap == 0u)) {
        return PORT_CSV_ERR_ARG;
    }
    fp = fopen(path, "r");
    if (fp == NULL) {
        return PORT_CSV_ERR_OPEN;
    }
    while (fgets(line, (int)sizeof(line), fp) != NULL) {
        const char *p = port_skip_head(line);
        float a = 0.0f;
        float b = 0.0f;
        int st = port_parse_2col(p, &a, &b);

        if (st == 0) {
            continue; /* 空行 / 注释行 */
        }
        if (st < 0) {
            if (header_done == 0) {
                header_done = 1; /* 首个非数据行视为表头 */
                continue;
            }
            (void)fclose(fp);
            return PORT_CSV_ERR_FORMAT;
        }
        header_done = 1;
        if (n >= cap) {
            (void)fclose(fp);
            return PORT_CSV_ERR_CAP;
        }
        buf_in[n] = a;
        buf_out[n] = b;
        n++;
    }
    (void)fclose(fp);
    if (n == 0u) {
        return PORT_CSV_ERR_EMPTY;
    }
    *out_n = n;
    return PORT_CSV_OK;
}

/**
 * @brief  把配置与结果写成一行 CSV（实现说明见 port_csv.h）
 *
 * @param  path [in] 输出文件路径（覆盖写）
 * @param  cfg  [in] 处理配置
 * @param  res  [in] 处理结果
 * @param  seq  [in] 帧序号
 *
 * @return PORT_CSV_OK(0) / PORT_CSV_ERR_ARG(-1) / PORT_CSV_ERR_OPEN(-2)
 */
int port_csv_write_result(const char *path, const et_config_t *cfg,
                          const et_result_t *res, uint16_t seq)
{
    FILE *fp;

    if ((path == NULL) || (cfg == NULL) || (res == NULL)) {
        return PORT_CSV_ERR_ARG;
    }
    fp = fopen(path, "w");
    if (fp == NULL) {
        return PORT_CSV_ERR_OPEN;
    }
    (void)fprintf(fp,
        "seq,status,fs_hz,f0_cfg_hz,m_in,m_out,use_dc,n,"
        "gain,phase_diff_deg,freq_diff_hz,"
        "in_a0,in_amp,in_freq_hz,in_phase_deg,in_thd,in_res_pp,in_res_rms,"
        "out_a0,out_amp,out_freq_hz,out_phase_deg,out_thd,out_res_pp,out_res_rms\n");
    (void)fprintf(fp,
        "%u,%u,%.9g,%.9g,%u,%u,%u,%lu,"
        "%.9g,%.9g,%.9g,"
        "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
        "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
        (unsigned)seq, (unsigned)res->status,
        (double)cfg->fs, (double)cfg->f0,
        (unsigned)cfg->m_in, (unsigned)cfg->m_out, (unsigned)cfg->use_dc,
        (unsigned long)cfg->n,
        (double)res->gain, (double)res->phase_diff_deg, (double)res->freq_diff_hz,
        (double)res->in.a0, (double)res->in.amp, (double)res->in.freq,
        (double)res->in.phase_deg, (double)res->in.thd,
        (double)res->in.res_pp, (double)res->in.res_rms,
        (double)res->out.a0, (double)res->out.amp, (double)res->out.freq,
        (double)res->out.phase_deg, (double)res->out.thd,
        (double)res->out.res_pp, (double)res->out.res_rms);
    if (fclose(fp) != 0) {
        return PORT_CSV_ERR_OPEN;
    }
    return PORT_CSV_OK;
}
