/**
 * @file    app_main.c
 * @brief   PC 端主流程：读 CSV -> 调用 et_process 拟合与对比 -> 写结果 CSV + 打印结果帧
 *
 * 用法：
 *   et_app <input.csv> <output.csv> [fs] [f0] [m_in] [m_out] [use_dc]
 *
 *   input.csv   两列数据（第 1 列输入信号，第 2 列输出信号），首行可为表头；
 *   output.csv  输出结果（一行，含配置、输入/输出拟合参数与对比参数）；
 *   fs          采样率 Hz，默认 10000；
 *   f0          激励基频 Hz，默认 0（由输入信号 FFT 粗估后自动细化）。>0 时输入频率
 *               固定用该值（不再估输入频率），但输出通道仍会做 ±1 bin 的频差细化
 *               （ET_REFINE_FREQ_DIFF=1），用于算 freq_diff；
 *   m_in/m_out  输入/输出谐波阶数，默认 3；
 *   use_dc      是否含直流项，默认 1。
 *
 * 返回码：0 成功；2 命令行错误；3 读 CSV 失败；4 算法处理失败；5 写结果失败。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "et_api.h"
#include "port_csv.h"

/* 采样缓冲与 FFT 工作区全静态分配（算法层内部另有静态工作区） */
static float g_sig_in[ET_MAX_N];
static float g_sig_out[ET_MAX_N];

/**
 * @brief  打印使用说明
 *
 * @param  prog [in] 程序名（argv[0]）
 */
static void app_usage(const char *prog)
{
    printf("usage: %s <input.csv> <output.csv> [fs] [f0] [m_in] [m_out] [use_dc]\n", prog);
    printf("  defaults: fs=10000 Hz, f0=0 (FFT coarse + LS refine), m_in=3, m_out=3, use_dc=1\n");
    printf("  note: f0=0 requires n to be a power of 2 (FFT estimator); otherwise returns ET_ERR_N\n");
    printf("        f0>0 keeps the input frequency fixed but still refines the output freq_diff\n");
}

/**
 * @brief  打包并打印 60 字节结果帧的十六进制内容
 *
 * @param  res [in] 处理结果
 * @param  seq [in] 帧序号
 */
static void app_print_frame(const et_result_t *res, uint16_t seq)
{
    uint8_t frame[ET_FRAME_LEN];
    uint16_t rc;
    uint16_t i;

    rc = et_pack_frame(res, seq, frame, (uint16_t)sizeof(frame));
    if (rc != ET_OK) {
        printf("pack frame failed, rc=%u\n", (unsigned)rc);
        return;
    }
    printf("frame(%u bytes, seq=%u) =", (unsigned)sizeof(frame), (unsigned)seq);
    for (i = 0u; i < (uint16_t)sizeof(frame); i++) {
        printf(" %02X", (unsigned)frame[i]);
    }
    printf("\n");
}

/**
 * @brief  程序入口：解析命令行 -> 读 CSV -> 拟合 -> 打印 -> 写结果 CSV
 *
 * @param  argc [in] 参数个数
 * @param  argv [in] 参数数组
 *
 * @return 0 成功；2 命令行错误；3 读 CSV 失败；4 算法处理失败；5 写结果失败。
 */
int main(int argc, char **argv)
{
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;
    uint32_t n = 0u;
    int irc;

    if (argc < 3) {
        app_usage(argv[0]);
        return 2;
    }

    /* ---- 默认配置，再按命令行覆盖 ---- */
    cfg.fs = 10000.0f;
    cfg.f0 = 0.0f;
    cfg.m_in = 3u;
    cfg.m_out = 3u;
    cfg.use_dc = 1u;
    cfg.n = 0u;
    if (argc > 3) {
        cfg.fs = strtof(argv[3], NULL);
    }
    if (argc > 4) {
        cfg.f0 = strtof(argv[4], NULL);
    }
    if (argc > 5) {
        cfg.m_in = (uint8_t)strtoul(argv[5], NULL, 10);
    }
    if (argc > 6) {
        cfg.m_out = (uint8_t)strtoul(argv[6], NULL, 10);
    }
    if (argc > 7) {
        cfg.use_dc = (uint8_t)strtoul(argv[7], NULL, 10);
    }

    /* ---- 读 CSV（两列：输入、输出） ---- */
    irc = port_csv_read_2col(argv[1], g_sig_in, g_sig_out, ET_MAX_N, &n);
    if (irc != PORT_CSV_OK) {
        printf("read csv failed: %d (0=ok, -1=arg, -2=open, -3=format, -4=cap, -5=empty)\n", irc);
        return 3;
    }
    cfg.n = n;
    printf("== electronic-tongue sine fit (PC app) ==\n");
    printf("input file : %s\n", argv[1]);
    printf("samples    : %lu\n", (unsigned long)n);
    printf("config     : fs=%g Hz, f0=%g Hz (%s), m_in=%u, m_out=%u, use_dc=%u\n",
           (double)cfg.fs, (double)cfg.f0,
           (cfg.f0 > 0.0f) ? "fixed" : "auto-estimate",
           (unsigned)cfg.m_in, (unsigned)cfg.m_out, (unsigned)cfg.use_dc);

    /* ---- 算法处理 ---- */
    rc = et_process(g_sig_in, g_sig_out, &cfg, &res);
    if (rc != ET_OK) {
        printf("et_process failed, rc=%u (1=n/param, 2=order, 3=singular, 4=amp0)\n",
               (unsigned)rc);
        return 4;
    }

    /* ---- 打印结果 ---- */
    printf("\n%-16s %14s %14s\n", "param", "input", "output");
    printf("%-16s %14.7f %14.7f\n", "a0", (double)res.in.a0, (double)res.out.a0);
    printf("%-16s %14.7f %14.7f\n", "amp(A1)", (double)res.in.amp, (double)res.out.amp);
    printf("%-16s %14.7f %14.7f\n", "freq(Hz)", (double)res.in.freq, (double)res.out.freq);
    printf("%-16s %14.7f %14.7f\n", "phase(deg)", (double)res.in.phase_deg, (double)res.out.phase_deg);
    printf("%-16s %14.7f %14.7f\n", "thd", (double)res.in.thd, (double)res.out.thd);
    printf("%-16s %14.7f %14.7f\n", "res_pp", (double)res.in.res_pp, (double)res.out.res_pp);
    printf("%-16s %14.7f %14.7f\n", "res_rms", (double)res.in.res_rms, (double)res.out.res_rms);
    printf("\ngain=%.7f  phase_diff=%.7f deg  freq_diff=%.7f Hz  status=%u\n",
           (double)res.gain, (double)res.phase_diff_deg,
           (double)res.freq_diff_hz, (unsigned)res.status);

    /* ---- 结果帧（十六进制），便于与下位机协议对帧 ---- */
    app_print_frame(&res, 1u);

    /* ---- 写结果 CSV ---- */
    irc = port_csv_write_result(argv[2], &cfg, &res, 1u);
    if (irc != PORT_CSV_OK) {
        printf("write csv failed: %d\n", irc);
        return 5;
    }
    printf("result written: %s\n", argv[2]);
    return 0;
}
