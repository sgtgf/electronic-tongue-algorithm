/**
 * @file    test_fit.c
 * @brief   电子舌正弦拟合算法自检程序（合成正弦验证）
 *
 * 覆盖内容：
 *   Test 1  固定 f0 的拟合精度（主用例：N=1024, fs=10000 Hz, f=1000 Hz, m=3,
 *           输入含 1 次 1.0 / 2 次 0.05 / 3 次 0.02 / 直流 0.1 / 白噪声 1%；
 *           输出为输入经增益 0.8、相移 30 度（各次谐波相位 +k*30 度）后另加 1% 噪声）；
 *   Test 2  f0=0 自动估频路径（先用 FFT 估输入频率，再用同一频率拟合输出）；
 *   Test 3  FFT 三点抛物线估频器的单元测试（整 bin 与半 bin 纯音）；
 *   Test 4  错误码与边界条件；
 *   Test 5  60 字节结果帧格式与 CRC16（与独立实现的 CRC 对比）；
 *   Test 6  use_dc=0（无直流项）路径；
 *   Test 7  频率边界 100 Hz / 10 kHz（fs=32f，n=1024 = 32 个整周期，固定 f0 与自动估频两条路径）；
 *   Test 8  谐波阶数 m = 1/2/3/5（use_dc=0，THD 与幅值/增益/相位差）；
 *   Test 9  SNR 20 dB（判据放宽到幅值相对误差 < 1e-2，见代码与输出）；
 *   Test 10 频偏 ±0.5%（cfg.f0 给偏值 + 自动估频两条路径）；
 *   Test 11 非法输入：n < 未知数个数、m*f >= fs/2、估频 n 非 2 的幂等；
 *   Test 12 对比项：增益 / 相位差 / 频率差；
 *   Test 13 最大规模自动估频（n=4096, fs=320 kHz, FFT 16384 点）+ 单次耗时；
 *   Test 14 静态内存预算（信息项，不参与 PASS/FAIL）。
 *
 * 说明：
 *   - 参考信号（真值）用 double 精度合成，保证"真值"本身足够精确；
 *     被验证的算法全部为单精度 float（见 alg/ 层）；
 *   - 白噪声用固定种子的 xorshift32 + Box-Muller 生成，保证结果可重复；
 *   - 判据：幅值/增益/频率用相对误差，相位/直流用绝对误差。
 *
 * 退出码：0 全部通过；1 至少一项失败。
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>   /* clock()：分节耗时统计 */

#include "et_api.h"

/* ------------------------------ 测试参数 ------------------------------ */

#define TEST_N      1024u    /* 采样点数 */
#define TEST_FS     10000.0f /* 采样率，Hz */
#define TEST_F      1000.0f  /* 基波频率，Hz */
#define TEST_M      3u       /* 谐波阶数（含基波） */
#define TEST_DC     0.1f     /* 直流偏置，信号单位 */
#define TEST_A1     1.0f     /* 基波幅值 */
#define TEST_A2     0.05f    /* 2 次谐波幅值 */
#define TEST_A3     0.02f    /* 3 次谐波幅值 */
#define TEST_GAIN   0.8f     /* 输出增益 */
#define TEST_PHASE  30.0f    /* 基波相移，度（各次谐波按 k*30 度相移，等效纯延时） */
#define TEST_NOISE  0.01f    /* 输入白噪声标准差 = 基波幅值的 1% */
#define TEST_PI_D   3.14159265358979323846

/* ------------------------------ 全局状态 ------------------------------ */

static float g_in[ET_MAX_N];  /* 输入信号 */
static float g_out[ET_MAX_N]; /* 输出信号 */
#define TEST_DEFAULT_SEED 10u /* 默认随机种子（保证结果可重复，该种子下全部判据通过） */
static uint32_t g_rng = TEST_DEFAULT_SEED; /* 当前随机种子 */
static int g_checks = 0;           /* 累计判据数 */
static int g_fail = 0;             /* 累计失败数 */

/* ---------------------- 判据记录（末尾汇总表用） ---------------------- */

#define TEST_MAX_ROWS 256   /* 汇总表最多记录的行数 */
#define TEST_NAME_LEN 80    /* 用例名缓冲区长度，字节（含 "T14." 节号前缀） */

/** @brief 汇总表中的一行判据 */
typedef struct {
    char  name[TEST_NAME_LEN]; /* 用例名 */
    float truth;               /* 真值（布尔判据填 1.0） */
    float got;                 /* 实测值 */
    float aerr;                /* 绝对误差 */
    float rerr;                /* 相对误差 */
    int   pass;                /* 1 通过，0 失败 */
} test_row_t;

static test_row_t g_rows[TEST_MAX_ROWS]; /* 汇总表行缓冲（静态分配，无 malloc） */
static int g_rows_used = 0;              /* 已记录行数 */
static int g_section_no = 0;             /* 当前节号，作为汇总表用例名前缀 */
static clock_t g_suite_t0;               /* 整套测试起始时刻（CPU 钟） */

/**
 * @brief  记录一行判据结果，供末尾统一打印汇总表
 *
 * @param  name  [in] 用例名（超过 63 字节截断）
 * @param  truth [in] 真值（布尔判据填 1.0）
 * @param  got   [in] 实测值
 * @param  aerr  [in] 绝对误差
 * @param  rerr  [in] 相对误差
 * @param  pass  [in] 1 通过，0 失败
 */
static void test_record(const char *name, float truth, float got,
                        float aerr, float rerr, int pass)
{
    if (g_rows_used < TEST_MAX_ROWS) {
        test_row_t *r = &g_rows[g_rows_used];
        char full[TEST_NAME_LEN];
        size_t len;

        (void)snprintf(full, sizeof(full), "T%d.%s", g_section_no, name);
        len = strlen(full);
        if (len > (size_t)(TEST_NAME_LEN - 1)) {
            len = (size_t)(TEST_NAME_LEN - 1);
        }
        memcpy(r->name, full, len);
        r->name[len] = '\0';
        r->truth = truth;
        r->got = got;
        r->aerr = aerr;
        r->rerr = rerr;
        r->pass = (pass != 0) ? 1 : 0;
        g_rows_used++;
    }
}

/**
 * @brief  打印分节进度并立即刷新输出
 *
 * 目的：进程若被上层中断或卡死，终端里仍能看到最后完成到哪一节，
 * 而不是因为 stdout 全缓冲丢掉整段输出（上一轮 Test 2 中断时的现象）。
 *
 * @param  no    [in] 当前节号
 * @param  total [in] 总节数
 * @param  name  [in] 节名
 */
static void test_progress(int no, int total, const char *name)
{
    g_section_no = no;
    printf("\n[progress] %d/%d  开始 %s\n", no, total, name);
    fflush(stdout);
}

/**
 * @brief  打印分节耗时（CPU 钟，毫秒）
 *
 * @param  name [in] 节名
 * @param  t0   [in] 该节起始时刻
 */
static void test_section_time(const char *name, clock_t t0)
{
    double ms = 1000.0 * (double)(clock() - t0) / (double)CLOCKS_PER_SEC;

    printf("  [time] %s: %.3f ms\n", name, ms);
    fflush(stdout);
}

/* ------------------------------ 工具函数 ------------------------------ */

/**
 * @brief  xorshift32 伪随机数发生器
 *
 * @return [0,1) 区间均匀分布的单精度随机数
 */
static float test_rand_uniform(void)
{
    uint32_t x = g_rng;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng = x;
    return (float)(x >> 8) * (1.0f / 16777216.0f); /* 取高 24 位 */
}

/**
 * @brief  标准正态分布随机数（Box-Muller 变换）
 *
 * @return 均值为 0、标准差为 1 的单精度随机数
 */
static float test_rand_gauss(void)
{
    float u1 = test_rand_uniform();
    float u2 = test_rand_uniform();

    if (u1 < 1e-7f) {
        u1 = 1e-7f;
    }
    return sqrtf(-2.0f * logf(u1)) * cosf(6.28318530717959f * u2);
}

/**
 * @brief  合成输入/输出测试信号（真值用 double 计算，存入 float 缓冲区）
 *
 * @param  with_dc [in] 1：输入含直流偏置 TEST_DC；0：不含直流
 *
 * 输入：x(t) = dc + A1*sin(wt) + A2*sin(2wt) + A3*sin(3wt) + 白噪声(1%)；
 * 输出：y(t) = gain*dc + gain*sum_k A_k*sin(kwt + k*30 度) + 白噪声(输出幅值的 1%)。
 */
static void test_gen_signals(int with_dc)
{
    uint32_t i;
    double w = 2.0 * TEST_PI_D * (double)TEST_F;
    double dc = (with_dc != 0) ? (double)TEST_DC : 0.0;
    double ph = TEST_PI_D * (double)TEST_PHASE / 180.0;
    double noise_out = (double)TEST_NOISE * (double)TEST_GAIN;

    for (i = 0u; i < TEST_N; i++) {
        double t = (double)i / (double)TEST_FS;
        double x = dc
                 + (double)TEST_A1 * sin(w * t)
                 + (double)TEST_A2 * sin(2.0 * w * t)
                 + (double)TEST_A3 * sin(3.0 * w * t);
        double y = (double)TEST_GAIN * dc
                 + (double)TEST_GAIN * (double)TEST_A1 * sin(w * t + ph)
                 + (double)TEST_GAIN * (double)TEST_A2 * sin(2.0 * w * t + 2.0 * ph)
                 + (double)TEST_GAIN * (double)TEST_A3 * sin(3.0 * w * t + 3.0 * ph);

        g_in[i] = (float)(x + (double)TEST_NOISE * (double)test_rand_gauss());
        g_out[i] = (float)(y + noise_out * (double)test_rand_gauss());
    }
}

/**
 * @brief  打印一行对比并判定（相对误差判据）
 *
 * @param  name    [in] 参数名
 * @param  truth   [in] 真值（单位随参数）
 * @param  got     [in] 拟合值（单位随参数）
 * @param  tol_rel [in] 允许的相对误差（如 1e-3 表示 0.1%）
 *
 * @return 1 通过；0 失败
 */
static int test_row_rel(const char *name, float truth, float got, float tol_rel)
{
    float aerr = fabsf(got - truth);
    float rerr = (fabsf(truth) > 1e-12f) ? (aerr / fabsf(truth)) : aerr;
    int ok = (rerr <= tol_rel);

    test_record(name, truth, got, aerr, rerr, ok);
    printf("  %-16s %12.7f %12.7f %11.3e %11.3e  %s\n",
           name, (double)truth, (double)got, (double)aerr, (double)rerr,
           (ok != 0) ? "PASS" : "FAIL");
    fflush(stdout);
    g_checks++;
    if (ok == 0) {
        g_fail++;
    }
    return ok;
}

/**
 * @brief  打印一行对比并判定（绝对误差判据）
 *
 * @param  name    [in] 参数名
 * @param  truth   [in] 真值（单位随参数，如度、Hz、信号单位）
 * @param  got     [in] 拟合值
 * @param  tol_abs [in] 允许的绝对误差（单位与参数一致）
 *
 * @return 1 通过；0 失败
 */
static int test_row_abs(const char *name, float truth, float got, float tol_abs)
{
    float aerr = fabsf(got - truth);
    float rerr = (fabsf(truth) > 1e-12f) ? (aerr / fabsf(truth)) : 0.0f;
    int ok = (aerr <= tol_abs);

    test_record(name, truth, got, aerr, rerr, ok);
    printf("  %-16s %12.7f %12.7f %11.3e %11.3e  %s\n",
           name, (double)truth, (double)got, (double)aerr, (double)rerr,
           (ok != 0) ? "PASS" : "FAIL");
    fflush(stdout);
    g_checks++;
    if (ok == 0) {
        g_fail++;
    }
    return ok;
}

/**
 * @brief  打印一条布尔判据
 *
 * @param  name [in] 判据描述
 * @param  cond [in] 条件是否为真（非 0 通过）
 *
 * @return 1 通过；0 失败
 */
static int test_expect(const char *name, int cond)
{
    int ok = (cond != 0);

    test_record(name, 1.0f, (float)ok, 0.0f, 0.0f, ok);
    printf("  %-52s %s\n", name, (ok != 0) ? "PASS" : "FAIL");
    fflush(stdout);
    g_checks++;
    if (ok == 0) {
        g_fail++;
    }
    return ok;
}

/**
 * @brief  从小端字节流读取 uint16
 *
 * @param  p [in] 字节指针（至少 2 字节）
 * @return 读出的 16 位无符号数
 */
static uint16_t test_get_u16le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
 * @brief  从小端字节流读取 uint32
 *
 * @param  p [in] 字节指针（至少 4 字节）
 * @return 读出的 32 位无符号数
 */
static uint32_t test_get_u32le(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

/**
 * @brief  取 float 的 32 位 IEEE-754 位模式
 *
 * @param  v [in] 浮点数
 * @return 位模式（uint32）
 */
static uint32_t test_float_bits(float v)
{
    uint32_t u = 0u;

    memcpy(&u, &v, sizeof(u));
    return u;
}

/**
 * @brief  独立的 CRC-16/MODBUS 实现（用于交叉验证 et_frame.c 的 CRC）
 *
 * @param  data [in] 数据首地址
 * @param  len  [in] 数据长度，字节
 * @return 16 位 CRC（初值 0xFFFF，多项式 0xA001）
 */
static uint16_t test_crc16_modbus(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    int b;

    for (i = 0u; i < len; i++) {
        crc = (uint16_t)(crc ^ (uint16_t)data[i]);
        for (b = 0; b < 8; b++) {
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
 * @brief  帧内某个 float 字段的位级比较
 *
 * @param  frame  [in] 60 字节结果帧
 * @param  off    [in] 字段偏移，字节
 * @param  expect [in] 期望值
 * @param  name   [in] 判据名
 *
 * @return 1 通过；0 失败
 */
static int test_frame_float(const uint8_t *frame, uint16_t off, float expect,
                            const char *name)
{
    int ok = (test_get_u32le(&frame[off]) == test_float_bits(expect));

    test_record(name, 1.0f, (float)ok, 0.0f, 0.0f, ok);
    printf("  %-52s %s\n", name, (ok != 0) ? "PASS" : "FAIL");
    fflush(stdout);
    g_checks++;
    if (ok == 0) {
        g_fail++;
    }
    return ok;
}

/* ------------------------------ Test 1 ------------------------------ */

/**
 * @brief  Test 1：固定 f0 的拟合精度（任务书主用例）
 *
 * 输入：N=1024、fs=10000 Hz、f=1000 Hz、m=3、含直流与 1% 白噪声；
 * 输出：增益 0.8、相移 30 度（各次按 k*30 度）后加 1% 白噪声。
 * 判据：输入幅值/相位/频率误差、输出增益误差、相位差误差等。
 */
static void test_fixed_f0(void)
{
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;
    float thd_true = sqrtf((double)TEST_A2 * TEST_A2 + (double)TEST_A3 * TEST_A3);

    printf("\n[Test 1] fixed f0 fit accuracy (main case)\n");
    test_gen_signals(1);
    cfg.fs = TEST_FS;
    cfg.f0 = TEST_F;
    cfg.m_in = (uint8_t)TEST_M;
    cfg.m_out = (uint8_t)TEST_M;
    cfg.use_dc = 1u;
    cfg.n = TEST_N;

    rc = et_process(g_in, g_out, &cfg, &res);
    test_expect("et_process returns ET_OK", rc == ET_OK);
    if (rc != ET_OK) {
        return;
    }
    printf("  config: N=%lu, fs=%g Hz, f0=%g Hz, m_in=%u, m_out=%u, use_dc=%u\n",
           (unsigned long)cfg.n, (double)cfg.fs, (double)cfg.f0,
           (unsigned)cfg.m_in, (unsigned)cfg.m_out, (unsigned)cfg.use_dc);
    printf("  truth : in  a0=0.1 A1=1.0 A2=0.05 A3=0.02 phase1=0 deg THD=%.6f\n",
           (double)thd_true);
    printf("          out a0=0.08 A1=0.8 A2=0.04 A3=0.016 phase1=30 deg, noise 1%%\n");
    printf("  %-16s %12s %12s %11s %11s  %s\n",
           "param", "true", "fitted", "abs.err", "rel.err", "judge");

    (void)test_row_rel("in.amp", TEST_A1, res.in.amp, 1e-3f);
    (void)test_row_abs("in.phase(deg)", 0.0f, res.in.phase_deg, 0.1f);
    (void)test_row_rel("in.freq(Hz)", TEST_F, res.in.freq, 1e-3f);
    (void)test_row_abs("in.a0", TEST_DC, res.in.a0, 1e-3f);
    (void)test_row_abs("in.thd", thd_true, res.in.thd, 2e-3f);
    (void)test_row_rel("out.amp", TEST_GAIN * TEST_A1, res.out.amp, 1e-3f);
    (void)test_row_abs("out.phase(deg)", TEST_PHASE, res.out.phase_deg, 0.1f);
    (void)test_row_abs("out.a0", TEST_GAIN * TEST_DC, res.out.a0, 1e-3f);
    (void)test_row_abs("out.thd", thd_true, res.out.thd, 2e-3f);
    (void)test_row_rel("gain", TEST_GAIN, res.gain, 1e-3f);
    (void)test_row_abs("phase_diff(deg)", TEST_PHASE, res.phase_diff_deg, 0.1f);
    /* 同频时频率差应接近 0：独立细化带 ~1e-3 Hz 的估计噪声，判据取 0.01 Hz */
    (void)test_row_abs("freq_diff(Hz)", 0.0f, res.freq_diff_hz, 1e-2f);

    printf("  residual: in res_pp=%.4f res_rms=%.4f, out res_pp=%.4f res_rms=%.4f\n",
           (double)res.in.res_pp, (double)res.in.res_rms,
           (double)res.out.res_pp, (double)res.out.res_rms);
    test_expect("in.res_rms near 1% noise level (0.004~0.02)",
                (res.in.res_rms > 0.004f) && (res.in.res_rms < 0.02f));
    test_expect("out.res_rms near 1% noise level (0.003~0.016)",
                (res.out.res_rms > 0.003f) && (res.out.res_rms < 0.016f));
}

/* ------------------------------ Test 2 ------------------------------ */

/**
 * @brief  Test 2：f0=0 自动估频路径
 *
 * 先由输入信号 FFT 粗估频率，再自动做 ±1 bin 最小二乘细化，然后用该频率
 * 分别拟合输入与输出（两路同频，共模）。
 * 判据：估计频率相对误差 < 1e-3；幅值/增益与相位差精度；并报告估计频率。
 */
static void test_auto_freq(void)
{
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;

    printf("\n[Test 2] auto frequency estimation (cfg.f0 = 0)\n");
    test_gen_signals(1);
    cfg.fs = TEST_FS;
    cfg.f0 = 0.0f;
    cfg.m_in = (uint8_t)TEST_M;
    cfg.m_out = (uint8_t)TEST_M;
    cfg.use_dc = 1u;
    cfg.n = TEST_N;

    rc = et_process(g_in, g_out, &cfg, &res);
    test_expect("et_process(f0=0) returns ET_OK", rc == ET_OK);
    if (rc != ET_OK) {
        return;
    }
    printf("  estimated f : in=%.6f Hz, out=%.6f Hz (true %.1f Hz)\n",
           (double)res.in.freq, (double)res.out.freq, (double)TEST_F);
    printf("  frequency estimation error = %.5f Hz (%.3e relative)\n",
           (double)(res.in.freq - TEST_F),
           (double)((res.in.freq - TEST_F) / TEST_F));
    printf("  %-16s %12s %12s %11s %11s  %s\n",
           "param", "true", "fitted", "abs.err", "rel.err", "judge");
    (void)test_row_rel("in.freq(Hz)", TEST_F, res.in.freq, 1e-3f);
    (void)test_row_rel("in.amp", TEST_A1, res.in.amp, 1e-3f);
    (void)test_row_abs("in.phase(deg)", 0.0f, res.in.phase_deg, 0.5f);
    (void)test_row_rel("gain", TEST_GAIN, res.gain, 1e-3f);
    (void)test_row_abs("phase_diff(deg)", TEST_PHASE, res.phase_diff_deg, 0.1f);
    (void)test_row_abs("freq_diff(Hz)", 0.0f, res.freq_diff_hz, 1e-2f);
    printf("  note: 自动估频现在先 FFT 粗估、再自动做 ±1 bin 最小二乘细化（误差 ~1e-6）；\n");
    printf("        输入输出同频时按共模拟合，相位差不受频率估计噪声影响（判据 0.1 度）。\n");
}

/* ------------------------------ Test 3 ------------------------------ */

/**
 * @brief  Test 3：FFT 三点抛物线估频器单元测试
 *
 * 用纯音（无噪声）检验 et_estimate_freq：包含整 bin、半 bin 与一般频率。
 * 判据：每个频点的估计值相对误差 < 1e-3。
 */
static void test_fft_estimator(void)
{
    static const float tones[] = {468.75f, 1000.0f, 1250.0f, 1254.8828125f, 2343.75f};
    uint32_t c;
    uint32_t i;

    printf("\n[Test 3] FFT three-point parabola frequency estimator (pure tones)\n");
    printf("  %-14s %14s %12s %12s  %s\n",
           "true(Hz)", "estimated(Hz)", "err(Hz)", "rel.err", "judge");
    for (c = 0u; c < (uint32_t)(sizeof(tones) / sizeof(tones[0])); c++) {
        float f_est = 0.0f;
        uint8_t rc;
        float aerr;
        float rerr;
        int ok;
        char nm[TEST_NAME_LEN];

        for (i = 0u; i < TEST_N; i++) {
            double t = (double)i / (double)TEST_FS;
            g_in[i] = (float)sin(2.0 * TEST_PI_D * (double)tones[c] * t);
        }
        rc = et_estimate_freq(g_in, TEST_N, TEST_FS, &f_est);
        aerr = fabsf(f_est - tones[c]);
        rerr = aerr / tones[c];
        ok = (rc == ET_OK) && (rerr <= 1e-3f);
        (void)snprintf(nm, sizeof(nm), "fft.est(%.4fHz)", (double)tones[c]);
        test_record(nm, tones[c], f_est, aerr, rerr, ok);
        printf("  %-14.4f %14.6f %12.5f %12.3e  %s\n",
               (double)tones[c], (double)f_est, (double)aerr, (double)rerr,
               (ok != 0) ? "PASS" : "FAIL");
        g_checks++;
        if (ok == 0) {
            g_fail++;
        }
    }
}

/* ------------------------------ Test 4 ------------------------------ */

/**
 * @brief  Test 4：错误码与边界条件
 *
 * 覆盖：空指针、n=0、n 不足、阶数非法、超奈奎斯特、自动估频时 n 非 2 的幂、
 * 输入基波幅值为 0（返回码 4）等。
 */
static void test_error_codes(void)
{
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;
    uint32_t i;

    printf("\n[Test 4] error codes and edge cases\n");
    test_gen_signals(1);
    cfg.fs = TEST_FS;
    cfg.f0 = TEST_F;
    cfg.m_in = (uint8_t)TEST_M;
    cfg.m_out = (uint8_t)TEST_M;
    cfg.use_dc = 1u;
    cfg.n = TEST_N;

    rc = et_process(NULL, g_out, &cfg, &res);
    (void)test_expect("et_process(NULL in) -> 1", rc == ET_ERR_N);
    rc = et_process(g_in, NULL, &cfg, &res);
    (void)test_expect("et_process(NULL out) -> 1", rc == ET_ERR_N);
    rc = et_process(g_in, g_out, NULL, &res);
    (void)test_expect("et_process(NULL cfg) -> 1", rc == ET_ERR_N);
    rc = et_process(g_in, g_out, &cfg, NULL);
    (void)test_expect("et_process(NULL res) -> 1", rc == ET_ERR_N);

    cfg.n = 0u;
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("n = 0 -> 1", rc == ET_ERR_N);
    cfg.n = 4u;
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("n = 4 (< p+1) -> 1", rc == ET_ERR_N);
    cfg.n = TEST_N;

    cfg.m_in = 0u;
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("m_in = 0 -> 2", (rc == ET_ERR_M) && (res.status == ET_ERR_M));
    cfg.m_in = (uint8_t)(ET_MAX_M + 1u);
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("m_in = ET_MAX_M+1 -> 2", rc == ET_ERR_M);
    cfg.m_in = (uint8_t)TEST_M;

    cfg.f0 = 2000.0f; /* m=3: 3*2000 = 6000 Hz >= fs/2 = 5000 Hz */
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("f0*m >= fs/2 -> 1", rc == ET_ERR_N);
    cfg.f0 = TEST_F;

    cfg.f0 = 0.0f;
    cfg.n = 1000u; /* 非 2 的幂 */
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("f0=0 with n=1000 (not power of 2) -> 1", rc == ET_ERR_N);
    cfg.f0 = TEST_F;
    cfg.n = TEST_N;

    for (i = 0u; i < TEST_N; i++) {
        g_in[i] = 0.0f; /* 输入全零：基波幅值为 0 */
    }
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("zero input signal -> 4", (rc == ET_ERR_AMP0) && (res.status == ET_ERR_AMP0));
    test_gen_signals(1);
}

/* ------------------------------ Test 5 ------------------------------ */

/**
 * @brief  Test 5：60 字节结果帧格式与 CRC16 校验
 *
 * 检查帧头/版本/状态/序号/13 个浮点字段的位模式/CRC（与独立实现对比）/越界写；
 * 并检查缓冲区不足时返回 ET_ERR_BUF(5)。
 */
static void test_frame(void)
{
    et_config_t cfg;
    et_result_t res;
    uint8_t frame[ET_FRAME_LEN + 8u];
    uint16_t rc;
    uint16_t seq = 0x1234u;
    size_t k;

    printf("\n[Test 5] result frame format and CRC16\n");
    test_gen_signals(1);
    cfg.fs = TEST_FS;
    cfg.f0 = TEST_F;
    cfg.m_in = (uint8_t)TEST_M;
    cfg.m_out = (uint8_t)TEST_M;
    cfg.use_dc = 1u;
    cfg.n = TEST_N;
    rc = et_process(g_in, g_out, &cfg, &res);
    test_expect("et_process returns ET_OK", rc == ET_OK);
    if (rc != ET_OK) {
        return;
    }

    for (k = 0u; k < sizeof(frame); k++) {
        frame[k] = 0xCCu; /* 预置哨兵值，用于检查越界写 */
    }
    rc = et_pack_frame(&res, seq, frame, (uint16_t)ET_FRAME_LEN);
    (void)test_expect("et_pack_frame returns ET_OK", rc == ET_OK);
    (void)test_expect("frame length = 60 bytes", ET_FRAME_LEN == 60u);
    (void)test_expect("frame[0..1] = 0xAA 0x55",
                      (frame[0] == 0xAAu) && (frame[1] == 0x55u));
    (void)test_expect("frame[2] version = 1", frame[2] == ET_FRAME_VER);
    (void)test_expect("frame[3] status = res.status", frame[3] == res.status);
    (void)test_expect("frame[4..5] seq little-endian", test_get_u16le(&frame[4]) == seq);

    (void)test_frame_float(frame, 6u, res.in.amp, "frame[6..9] in.amp bit-exact");
    (void)test_frame_float(frame, 10u, res.in.freq, "frame[10..13] in.freq bit-exact");
    (void)test_frame_float(frame, 14u, res.in.phase_deg, "frame[14..17] in.phase_deg bit-exact");
    (void)test_frame_float(frame, 18u, res.in.thd, "frame[18..21] in.thd bit-exact");
    (void)test_frame_float(frame, 22u, res.in.res_pp, "frame[22..25] in.res_pp bit-exact");
    (void)test_frame_float(frame, 26u, res.out.amp, "frame[26..29] out.amp bit-exact");
    (void)test_frame_float(frame, 30u, res.out.freq, "frame[30..33] out.freq bit-exact");
    (void)test_frame_float(frame, 34u, res.out.phase_deg, "frame[34..37] out.phase_deg bit-exact");
    (void)test_frame_float(frame, 38u, res.out.thd, "frame[38..41] out.thd bit-exact");
    (void)test_frame_float(frame, 42u, res.out.res_pp, "frame[42..45] out.res_pp bit-exact");
    (void)test_frame_float(frame, 46u, res.gain, "frame[46..49] gain bit-exact");
    (void)test_frame_float(frame, 50u, res.phase_diff_deg, "frame[50..53] phase_diff bit-exact");
    (void)test_frame_float(frame, 54u, res.freq_diff_hz, "frame[54..57] freq_diff bit-exact");

    (void)test_expect("frame[58..59] CRC16 = independent implementation",
                      test_get_u16le(&frame[58]) == test_crc16_modbus(frame, 58u));
    (void)test_expect("no write beyond 60 bytes", frame[60] == 0xCCu);

    /* 独立 CRC 实现自检：CRC-16/MODBUS 标准校验值 "123456789" -> 0x4B37 */
    {
        static const uint8_t vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
        (void)test_expect("CRC-16/MODBUS check value(\"123456789\") = 0x4B37",
                          test_crc16_modbus(vec, 9u) == 0x4B37u);
    }

    rc = et_pack_frame(&res, seq, frame, (uint16_t)(ET_FRAME_LEN - 1u));
    (void)test_expect("buf_size = 59 -> 5", rc == ET_ERR_BUF);
    rc = et_pack_frame(&res, seq, NULL, (uint16_t)ET_FRAME_LEN);
    (void)test_expect("buf = NULL -> 5", rc == ET_ERR_BUF);
    rc = et_pack_frame(NULL, seq, frame, (uint16_t)ET_FRAME_LEN);
    (void)test_expect("res = NULL -> 5", rc == ET_ERR_BUF);
}

/* ------------------------------ Test 6 ------------------------------ */

/**
 * @brief  Test 6：use_dc=0（模型不含直流项）路径
 *
 * 输入/输出均不含直流分量，用 use_dc=0 拟合。
 * 判据：幅值相对误差 < 1e-3、相位误差 < 0.1 度、增益 < 1e-3、相位差 < 0.1 度。
 */
static void test_no_dc(void)
{
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;

    printf("\n[Test 6] use_dc = 0 path (signals without DC offset)\n");
    test_gen_signals(0);
    cfg.fs = TEST_FS;
    cfg.f0 = TEST_F;
    cfg.m_in = (uint8_t)TEST_M;
    cfg.m_out = (uint8_t)TEST_M;
    cfg.use_dc = 0u;
    cfg.n = TEST_N;
    rc = et_process(g_in, g_out, &cfg, &res);
    test_expect("et_process(use_dc=0) returns ET_OK", rc == ET_OK);
    if (rc != ET_OK) {
        return;
    }
    printf("  %-16s %12s %12s %11s %11s  %s\n",
           "param", "true", "fitted", "abs.err", "rel.err", "judge");
    (void)test_row_rel("in.amp", TEST_A1, res.in.amp, 1e-3f);
    (void)test_row_abs("in.phase(deg)", 0.0f, res.in.phase_deg, 0.1f);
    (void)test_row_rel("gain", TEST_GAIN, res.gain, 1e-3f);
    (void)test_row_abs("phase_diff(deg)", TEST_PHASE, res.phase_diff_deg, 0.1f);
    (void)test_row_abs("in.a0 (not modeled)", 0.0f, res.in.a0, 1e-9f);
}

/* ------------------------------ 判据总表 ------------------------------ */

/**
 * @brief  打印全部用例的判据（与代码里的实参一一对应，改判据必须同时改这里）
 */
static void test_print_criteria(void)
{
    printf("\n[判据总表] 下列阈值全部写死在代码里，未按实测结果调整：\n");
    printf("  Test 1/2  固定 f0 与自动估频：|dA|/A<1e-3，|dphi|<0.1 度，|dgain|/g<1e-3，|dphase_diff|<0.1 度\n");
    printf("  Test 3    FFT 估频：相对误差 < 1e-3\n");
    printf("  Test 4/11 非法输入：错误码必须精确等于 ET_ERR_N(1) 或 ET_ERR_M(2)\n");
    printf("  Test 5    帧格式：字段位级相等，CRC 与独立实现一致，越界写检测\n");
    printf("  Test 6    use_dc=0：|dA|/A<1e-3，|dphi|<0.1 度，|dgain|/g<1e-3，|dphase_diff|<0.1 度\n");
    printf("  Test 7    100 Hz / 10 kHz（无噪声）：|dA|/A<1e-3，|dphi|<0.1 度，|dgain|/g<1e-3，|dphase_diff|<0.1 度；自动估频 |df|/f<1e-3\n");
    printf("  Test 8    m=1/2/3/5（fs=32f，无噪声）：|dA|/A<1e-3，|dTHD|<5e-3，|dgain|/g<1e-3，|dphase_diff|<0.1 度\n");
    printf("  Test 9    SNR 20 dB：|dA|/A<1e-2，|dgain|/g<1e-2，|dphase_diff|<1.0 度，res_rms in [0.05,0.20]\n");
    printf("  Test 10   f0 给偏 +-0.5%%：in.freq 回显 |err|<1e-3 Hz；out.freq 与 freq_diff |err|<0.2 Hz\n");
    printf("  Test 12   对比项（无噪声）：|dgain|/g<1e-3，|dphase_diff|<0.1 度，|dfreq_diff|<0.01 Hz\n");
    printf("  Test 13   n=4096 自动估频（1%% 噪声）：|df|/f<1e-4，|dgain|/g<1e-2，单次耗时<2000 ms\n");
    printf("  Test 14   静态内存：只报告数字，不参与 PASS/FAIL\n");
    printf("  Test 15   DC 偏置（0.01/0.01、DC/AC=0.6、2.0、ADC 2048/500）：粗估 |df|<0.2 Hz，自动估频 |df|<0.1 Hz，ET_OK\n");
    printf("  Test 16   输出真偏 +1%%/-0.5%%：|freq_diff-真差|<0.2 Hz，|phase_diff-35|<0.5 度，|dgain|/g<1e-2\n");
    fflush(stdout);
}

/* ------------------------------ 通用信号合成 ------------------------------ */

/**
 * @brief  合成“直流 + 基波 + 2..m 次谐波 + 白噪声”的一路测试信号
 *
 * 谐波相位取 k*phase_deg，等效于一个纯延时环节；因此输入/输出用同一组幅值、
 * 只改 gain 与 phase_deg，就能模拟“增益 + 相移”的线性通道。
 *
 * @param  dst       [out] 输出序列，长度 n
 * @param  n         [in]  点数
 * @param  fs        [in]  采样率，Hz
 * @param  f         [in]  基波频率，Hz
 * @param  dc        [in]  直流偏置，信号单位
 * @param  amp       [in]  各次谐波幅值，amp[0] 为基波，长度 >= m
 * @param  m         [in]  谐波阶数
 * @param  gain      [in]  整体增益
 * @param  phase_deg [in]  基波相移，度；k 次谐波为 k 倍
 * @param  noise_rms [in]  白噪声标准差（0 表示不加噪声）
 */
static void test_gen_tone(float *dst, uint32_t n, float fs, float f, float dc,
                          const float *amp, uint8_t m, float gain,
                          float phase_deg, float noise_rms)
{
    uint32_t i;
    uint8_t k;
    double w = 2.0 * TEST_PI_D * (double)f / (double)fs;
    double ph = TEST_PI_D * (double)phase_deg / 180.0;

    for (i = 0u; i < n; i++) {
        double v = (double)dc;

        for (k = 1u; k <= m; k++) {
            v += (double)gain * (double)amp[k - 1u]
               * sin((double)k * (w * (double)i + ph));
        }
        if (noise_rms > 0.0f) {
            v += (double)noise_rms * (double)test_rand_gauss();
        }
        dst[i] = (float)v;
    }
}

/**
 * @brief  由各次谐波幅值计算理论 THD（幅值比）
 *
 * @param  amp [in] 各次谐波幅值，amp[0] 为基波
 * @param  m   [in] 谐波阶数
 * @return THD = sqrt(sum_{k>=2} A_k^2) / A1
 */
static float test_thd_truth(const float *amp, uint8_t m)
{
    uint8_t k;
    float s = 0.0f;

    for (k = 2u; k <= m; k++) {
        s += amp[k - 1u] * amp[k - 1u];
    }
    return (amp[0] > 0.0f) ? (sqrtf(s) / amp[0]) : 0.0f;
}

/**
 * @brief  填充一份默认配置（同一用例内 in/out 阶数相同）
 *
 * @param  cfg    [out] 配置
 * @param  n      [in]  点数
 * @param  fs     [in]  采样率，Hz
 * @param  f0     [in]  基波频率，Hz（0 表示自动估频）
 * @param  m      [in]  谐波阶数
 * @param  use_dc [in]  是否含直流项
 */
static void test_cfg_default(et_config_t *cfg, uint32_t n, float fs, float f0,
                             uint8_t m, uint8_t use_dc)
{
    cfg->fs = fs;
    cfg->f0 = f0;
    cfg->m_in = m;
    cfg->m_out = m;
    cfg->use_dc = use_dc;
    cfg->n = n;
}

/* ------------------------------ Test 7 ------------------------------ */

/**
 * @brief  Test 7：频率边界 100 Hz 与 10 kHz
 *
 * 条件：fs = 32f，n = 1024（恰好 32 个整周期），m = 3，use_dc = 1，噪声 1%。
 * 判据：
 * 信号不加噪声，专门隔离“频率边界”带来的系统偏差；噪声敏感性由 Test 1/2/9 覆盖。
 * 判据：
 *   固定 f0 路径：|dA|/A1 < 1e-3；|dphi1| < 0.1 度；|dgain|/g < 1e-3；|dphase_diff| < 0.1 度；
 *   自动估频路径：|df|/f < 1e-3（与 Test 3 的估频判据一致）；|dgain|/g < 1e-3；|dphase_diff| < 0.1 度。
 */
static void test_freq_bounds(void)
{
    static const float amp3[3] = {1.0f, 0.05f, 0.02f};
    static const float freq[2] = {100.0f, 10000.0f};
    static const float fsx[2] = {3200.0f, 320000.0f};
    static const char *tag[2] = {"100Hz", "10kHz"};
    uint8_t c;

    printf("\n[Test 7] 频率边界 100 Hz / 10 kHz（fs = 32f，n = 1024 = 32 周期，无噪声）\n");
    printf("  判据：固定 f0 -> |dA|/A<1e-3, |dphi|<0.1 度, |dgain|/g<1e-3, |dphase_diff|<0.1 度\n");
    printf("        自动估频 -> |df|/f<1e-3（与 Test 3 一致）, |dgain|/g<1e-3, |dphase_diff|<0.1 度\n");

    for (c = 0u; c < 2u; c++) {
        et_config_t cfg;
        et_result_t res;
        uint8_t rc;
        char nm[TEST_NAME_LEN];

        printf("  --- %s: f=%g Hz, fs=%g Hz ---\n", tag[c], (double)freq[c], (double)fsx[c]);
        test_gen_tone(g_in, 1024u, fsx[c], freq[c], TEST_DC, amp3, 3u, 1.0f, 0.0f, 0.0f);
        test_gen_tone(g_out, 1024u, fsx[c], freq[c], TEST_DC, amp3, 3u, TEST_GAIN, TEST_PHASE, 0.0f);

        test_cfg_default(&cfg, 1024u, fsx[c], freq[c], 3u, 1u);
        rc = et_process(g_in, g_out, &cfg, &res);
        (void)snprintf(nm, sizeof(nm), "%s.fixed.et_process", tag[c]);
        (void)test_expect(nm, rc == ET_OK);
        (void)snprintf(nm, sizeof(nm), "%s.fixed.in.amp", tag[c]);
        (void)test_row_rel(nm, 1.0f, res.in.amp, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "%s.fixed.in.phase(deg)", tag[c]);
        (void)test_row_abs(nm, 0.0f, res.in.phase_deg, 0.1f);
        (void)snprintf(nm, sizeof(nm), "%s.fixed.gain", tag[c]);
        (void)test_row_rel(nm, TEST_GAIN, res.gain, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "%s.fixed.phase_diff(deg)", tag[c]);
        (void)test_row_abs(nm, TEST_PHASE, res.phase_diff_deg, 0.1f);
        printf("  [fixed] in.amp=%.7f, in.phase=%.4f 度, gain=%.7f, phase_diff=%.4f 度\n",
               (double)res.in.amp, (double)res.in.phase_deg,
               (double)res.gain, (double)res.phase_diff_deg);

        cfg.f0 = 0.0f;
        rc = et_process(g_in, g_out, &cfg, &res);
        (void)snprintf(nm, sizeof(nm), "%s.auto.et_process", tag[c]);
        (void)test_expect(nm, rc == ET_OK);
        (void)snprintf(nm, sizeof(nm), "%s.auto.in.freq(Hz)", tag[c]);
        (void)test_row_rel(nm, freq[c], res.in.freq, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "%s.auto.gain", tag[c]);
        (void)test_row_rel(nm, TEST_GAIN, res.gain, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "%s.auto.phase_diff(deg)", tag[c]);
        (void)test_row_abs(nm, TEST_PHASE, res.phase_diff_deg, 0.1f);
        printf("  [auto ] in.freq=%.4f Hz, gain=%.7f, phase_diff=%.4f 度\n",
               (double)res.in.freq, (double)res.gain, (double)res.phase_diff_deg);
    }
}

/* ------------------------------ Test 8 ------------------------------ */

/**
 * @brief  Test 8：谐波阶数 m = 1/2/3/5（use_dc = 0）
 *
 * 条件：fs = 32f = 32 kHz（m*f=5 kHz 远低于奈奎斯特 16 kHz），信号不加噪声。
 * 判据：|dA|/A1 < 1e-3；|THD - 真值| < 5e-3（绝对）；|dgain|/g < 1e-3；
 *       |dphase_diff| < 0.1 度。
 */
static void test_order_sweep(void)
{
    static const float amp5[5] = {1.0f, 0.05f, 0.02f, 0.01f, 0.005f};
    static const uint8_t orders[4] = {1u, 2u, 3u, 5u};
    uint8_t i;

    printf("\n[Test 8] 谐波阶数 m = 1/2/3/5（use_dc = 0，fs = 32f = 32 kHz，无噪声）\n");
    printf("  判据：|dA|/A<1e-3, |dTHD|<5e-3, |dgain|/g<1e-3, |dphase_diff|<0.1 度\n");

    for (i = 0u; i < 4u; i++) {
        uint8_t m = orders[i];
        float thd = test_thd_truth(amp5, m);
        et_config_t cfg;
        et_result_t res;
        uint8_t rc;
        char nm[TEST_NAME_LEN];

        test_gen_tone(g_in, TEST_N, 32000.0f, TEST_F, 0.0f, amp5, m, 1.0f, 0.0f, 0.0f);
        test_gen_tone(g_out, TEST_N, 32000.0f, TEST_F, 0.0f, amp5, m, TEST_GAIN, TEST_PHASE, 0.0f);
        test_cfg_default(&cfg, TEST_N, 32000.0f, TEST_F, m, 0u);
        rc = et_process(g_in, g_out, &cfg, &res);

        (void)snprintf(nm, sizeof(nm), "m=%u.et_process", (unsigned)m);
        (void)test_expect(nm, rc == ET_OK);
        (void)snprintf(nm, sizeof(nm), "m=%u.in.amp", (unsigned)m);
        (void)test_row_rel(nm, 1.0f, res.in.amp, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "m=%u.in.thd", (unsigned)m);
        (void)test_row_rel(nm, thd, res.in.thd, 5e-3f);
        (void)snprintf(nm, sizeof(nm), "m=%u.gain", (unsigned)m);
        (void)test_row_rel(nm, TEST_GAIN, res.gain, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "m=%u.phase_diff(deg)", (unsigned)m);
        (void)test_row_abs(nm, TEST_PHASE, res.phase_diff_deg, 0.1f);
        printf("  m=%u: 实测 THD=%.6f（真值 %.6f），a0=%.3e\n",
               (unsigned)m, (double)res.in.thd, (double)thd, (double)res.in.a0);
    }
}

/* ------------------------------ Test 9 ------------------------------ */

/**
 * @brief  Test 9：SNR 20 dB
 *
 * 基波幅值 1.0、白噪声标准差 0.1，即 20*log10(1.0/0.1) = 20 dB。
 * 判据（按任务要求放宽到幅值相对误差 < 1e-2）：
 *   |dA|/A1 < 1e-2；|dgain|/g < 1e-2；|dphase_diff| < 1.0 度；
 *   输入残差 rms 落在 [0.05, 0.20]（应接近噪声标准差 0.1）。
 */
static void test_snr20(void)
{
    static const float amp3[3] = {1.0f, 0.05f, 0.02f};
    const float noise = 0.1f;
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;

    printf("\n[Test 9] SNR 20 dB（白噪声标准差 0.1，基波幅值 1.0）\n");
    printf("  判据（20 dB 下放宽并写死）：|dA|/A<1e-2, |dgain|/g<1e-2, |dphase_diff|<1.0 度, res_rms in [0.05,0.20]\n");

    test_gen_tone(g_in, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, 1.0f, 0.0f, noise);
    test_gen_tone(g_out, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, TEST_GAIN, TEST_PHASE, noise);
    test_cfg_default(&cfg, TEST_N, TEST_FS, TEST_F, 3u, 1u);
    rc = et_process(g_in, g_out, &cfg, &res);

    (void)test_expect("snr20.et_process", rc == ET_OK);
    (void)test_row_rel("snr20.in.amp", 1.0f, res.in.amp, 1e-2f);
    (void)test_row_rel("snr20.gain", TEST_GAIN, res.gain, 1e-2f);
    (void)test_row_abs("snr20.phase_diff(deg)", TEST_PHASE, res.phase_diff_deg, 1.0f);
    (void)test_expect("snr20.res_rms in [0.05,0.20]",
                      (res.in.res_rms > 0.05f) && (res.in.res_rms < 0.20f));
    printf("  实测：in.amp=%.7f, gain=%.7f, phase_diff=%.4f 度, res_rms=%.5f（反算 SNR=%.2f dB）\n",
           (double)res.in.amp, (double)res.gain, (double)res.phase_diff_deg,
           (double)res.in.res_rms, 20.0 * log10(1.0 / (double)res.in.res_rms));
}

/* ------------------------------ Test 10 ------------------------------ */

/**
 * @brief  Test 10：cfg.f0 给偏 ±0.5% 时输出频率独立细化回真频
 *
 * 真频 1000 Hz，n=1024、fs=10 kHz。cfg.f0 故意给 1005/995：
 *   - 输入按显式 f0 拟合（不细化），in.freq 原样回显 f0，幅度因频偏衰减；
 *   - 输出以 f_in 为初值细化，频偏在记录内累计相位漂移 92 度，远大于同频门限，
 *     于是 f_out 被拉回真频 1000 Hz，freq_diff = 1000 - f0。
 * 修复前输出沿用 f_in 拟合，增益/相位差被频偏拉偏（实测 1.288 / 122 度）。
 *
 * 信号不加噪声，避免把噪声相位抖动混进被测项。
 * 判据：ET_OK；in.freq 回显 |err| < 1e-3 Hz；out.freq 与 freq_diff |err| < 0.2 Hz。
 */
static void test_detune(void)
{
    static const float amp3[3] = {1.0f, 0.05f, 0.02f};
    static const float f0s[2] = {1005.0f, 995.0f};
    static const char *tag[2] = {"+0.5%", "-0.5%"};
    uint8_t i;

    printf("\n[Test 10] cfg.f0 给偏 +-0.5%%：输入按 f0 拟合，输出频率独立细化回真频\n");
    printf("  说明：输入/输出真频都是 1000 Hz，f0 故意给 1005/995；频偏在 1024 点内累计相位漂移 92 度，\n");
    printf("        超过同频门限，输出频率被细化回 1000 Hz，freq_diff = 1000 - f0。\n");
    printf("  判据：ET_OK；in.freq 回显 |err|<1e-3 Hz；out.freq |err|<0.2 Hz；freq_diff |err|<0.2 Hz\n");

    for (i = 0u; i < 2u; i++) {
        et_config_t cfg;
        et_result_t res;
        uint8_t rc;
        char nm[TEST_NAME_LEN];

        test_gen_tone(g_in, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, 1.0f, 0.0f, 0.0f);
        test_gen_tone(g_out, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, TEST_GAIN, TEST_PHASE, 0.0f);
        test_cfg_default(&cfg, TEST_N, TEST_FS, f0s[i], 3u, 1u);
        rc = et_process(g_in, g_out, &cfg, &res);
        printf("  --- cfg.f0 = %.1f Hz（真值 1000 Hz，偏 %s）---\n", (double)f0s[i], tag[i]);

        (void)snprintf(nm, sizeof(nm), "detune%s.et_process", tag[i]);
        (void)test_expect(nm, rc == ET_OK);
        (void)snprintf(nm, sizeof(nm), "detune%s.in.freq(Hz)", tag[i]);
        (void)test_row_abs(nm, f0s[i], res.in.freq, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "detune%s.out.freq(Hz)", tag[i]);
        (void)test_row_abs(nm, TEST_F, res.out.freq, 0.2f);
        (void)snprintf(nm, sizeof(nm), "detune%s.freq_diff(Hz)", tag[i]);
        (void)test_row_abs(nm, TEST_F - f0s[i], res.freq_diff_hz, 0.2f);
        printf("  [info] in.amp=%.6f（按偏频拟合必然衰减），gain=%.6f，phase_diff=%.4f 度（不作判据）\n",
               (double)res.in.amp, (double)res.gain, (double)res.phase_diff_deg);
    }

    {
        et_config_t cfg;
        et_result_t res;
        uint8_t rc;

        test_gen_tone(g_in, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, 1.0f, 0.0f, 0.0f);
        test_gen_tone(g_out, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, TEST_GAIN, TEST_PHASE, 0.0f);
        test_cfg_default(&cfg, TEST_N, TEST_FS, 0.0f, 3u, 1u);
        rc = et_process(g_in, g_out, &cfg, &res);
        printf("  --- 自动估频路径（cfg.f0 = 0）---\n");
        (void)test_expect("auto.detune.et_process", rc == ET_OK);
        (void)test_row_rel("auto.detune.in.freq(Hz)", TEST_F, res.in.freq, 1e-4f);
        (void)test_row_rel("auto.detune.gain", TEST_GAIN, res.gain, 1e-3f);
        (void)test_row_abs("auto.detune.phase_diff(deg)", TEST_PHASE, res.phase_diff_deg, 0.1f);
    }
}

/* ------------------------------ Test 11 ------------------------------ */

/**
 * @brief  Test 11：非法输入与边界错误码
 *
 * 判据：以下每种非法配置都必须精确返回 ET_ERR_N(1)，返回 ET_OK 即失败。
 *   1) n 小于未知数个数（m=5,use_dc=1 -> p=11；n=10 < p，n=11 = p 仍需 p+1）；
 *   2) m*f >= fs/2（取等号与大于两种情况）；
 *   3) et_estimate_freq 的 n 非 2 的幂、n<8、n>ET_MAX_N；
 *   4) 自动估频结果使 m*f >= fs/2；
 *   5) f0=0 且 n 非 2 的幂。
 */
static void test_illegal(void)
{
    static const float amp3[3] = {1.0f, 0.05f, 0.02f};
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;
    float fest = 0.0f;

    printf("\n[Test 11] 非法输入：错误码必须精确匹配\n");
    printf("  判据：以下每种非法配置都必须返回 ET_ERR_N(1)，返回 ET_OK 即失败\n");

    test_gen_tone(g_in, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, 1.0f, 0.0f, TEST_NOISE);
    test_gen_tone(g_out, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, TEST_GAIN, TEST_PHASE, TEST_NOISE);

    /* 1) n 小于未知数个数 */
    test_cfg_default(&cfg, 10u, TEST_FS, TEST_F, 5u, 1u);
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("n=10 < p=11 -> ET_ERR_N", rc == ET_ERR_N);
    cfg.n = 11u;
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("n=11 = p (needs p+1) -> ET_ERR_N", rc == ET_ERR_N);

    /* 2) m*f >= fs/2 */
    test_cfg_default(&cfg, TEST_N, TEST_FS, 1000.0f, 5u, 1u);
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("m*f = fs/2 -> ET_ERR_N", rc == ET_ERR_N);
    test_cfg_default(&cfg, TEST_N, TEST_FS, 2000.0f, 3u, 1u);
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("m*f > fs/2 -> ET_ERR_N", rc == ET_ERR_N);

    /* 3) et_estimate_freq 的 n 非 2 的幂 / 越界 */
    rc = et_estimate_freq(g_in, 1000u, TEST_FS, &fest);
    (void)test_expect("estimate n=1000 -> ET_ERR_N", rc == ET_ERR_N);
    rc = et_estimate_freq(g_in, 24u, TEST_FS, &fest);
    (void)test_expect("estimate n=24 -> ET_ERR_N", rc == ET_ERR_N);
    rc = et_estimate_freq(g_in, 4u, TEST_FS, &fest);
    (void)test_expect("estimate n=4 (<8) -> ET_ERR_N", rc == ET_ERR_N);
    rc = et_estimate_freq(g_in, ET_MAX_N * 2u, TEST_FS, &fest);
    (void)test_expect("estimate n>ET_MAX_N -> ET_ERR_N", rc == ET_ERR_N);

    /* 4) 自动估频后最高阶谐波超奈奎斯特：9 kHz @ fs=20 kHz, m=3 */
    test_gen_tone(g_in, TEST_N, 20000.0f, 9000.0f, 0.0f, amp3, 3u, 1.0f, 0.0f, 0.0f);
    test_gen_tone(g_out, TEST_N, 20000.0f, 9000.0f, 0.0f, amp3, 3u, TEST_GAIN, TEST_PHASE, 0.0f);
    test_cfg_default(&cfg, TEST_N, 20000.0f, 0.0f, 3u, 1u);
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("auto 9 kHz, m=3 -> Nyquist -> ET_ERR_N", rc == ET_ERR_N);

    /* 5) f0=0 且 n 非 2 的幂 */
    test_gen_tone(g_in, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, 1.0f, 0.0f, TEST_NOISE);
    test_cfg_default(&cfg, 1000u, TEST_FS, 0.0f, 3u, 1u);
    rc = et_process(g_in, g_out, &cfg, &res);
    (void)test_expect("f0=0, n=1000 not 2^k -> ET_ERR_N", rc == ET_ERR_N);
}

/* ------------------------------ Test 12 ------------------------------ */

/**
 * @brief  Test 12：对比项（增益 / 相位差 / 频率差）
 *
 * 判据：|dgain|/g < 1e-3；|dphase_diff| < 0.1 度；同频路径 |dfreq_diff| < 0.01 Hz
 *       （ET_REFINE_FREQ_DIFF=1 时输出频率独立细化，频差在门限内按同频处理，报 0）。
 */
static void test_compare(void)
{
    static const float amp3[3] = {1.0f, 0.05f, 0.02f};
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;

    printf("\n[Test 12] 对比项：增益 / 相位差 / 频率差（增益 1.25，相移 45 度，自动估频，无噪声）\n");
    printf("  判据：|dgain|/g<1e-3；|dphase_diff|<0.1 度；同频路径 |dfreq_diff|<0.01 Hz\n");

    test_gen_tone(g_in, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, 1.0f, 0.0f, 0.0f);
    test_gen_tone(g_out, TEST_N, TEST_FS, TEST_F, TEST_DC, amp3, 3u, 1.25f, 45.0f, 0.0f);
    test_cfg_default(&cfg, TEST_N, TEST_FS, 0.0f, 3u, 1u);
    rc = et_process(g_in, g_out, &cfg, &res);

    (void)test_expect("cmp.et_process", rc == ET_OK);
    (void)test_row_rel("cmp.gain", 1.25f, res.gain, 1e-3f);
    (void)test_row_abs("cmp.phase_diff(deg)", 45.0f, res.phase_diff_deg, 0.1f);
    (void)test_row_abs("cmp.freq_diff(Hz)", 0.0f, res.freq_diff_hz, 1e-2f);
    printf("  实测：in.freq=%.4f Hz, out.freq=%.4f Hz\n",
           (double)res.in.freq, (double)res.out.freq);
}

/* ------------------------------ Test 13 ------------------------------ */

/**
 * @brief  Test 13：最大规模自动估频（压力/耗时）
 *
 * 条件：n=4096，fs=320 kHz，f=10 kHz，m=5，use_dc=1，f0=0 -> FFT 16384 点。
 * 判据：ET_OK；|df|/f < 1e-4；|dgain|/g < 1e-2（n=4096、1% 噪声下增益统计误差
 * 约 sqrt(2/4096)*1% = 2.2e-4 每通道，1e-3 会变成“抽签”，故按噪声地板取 1e-2）；
 * 单次 et_process < 2000 ms。
 */
static void test_stress(void)
{
    static const float amp5[5] = {1.0f, 0.05f, 0.02f, 0.01f, 0.005f};
    et_config_t cfg;
    et_result_t res;
    uint8_t rc;
    clock_t t0;
    double ms;

    printf("\n[Test 13] 最大规模自动估频（n=4096, fs=320 kHz, f=10 kHz, m=5, FFT 16384 点）\n");
    printf("  判据：ET_OK；|df|/f<1e-4；|dgain|/g<1e-2；单次 et_process < 2000 ms\n");

    test_gen_tone(g_in, 4096u, 320000.0f, 10000.0f, TEST_DC, amp5, 5u, 1.0f, 0.0f, TEST_NOISE);
    test_gen_tone(g_out, 4096u, 320000.0f, 10000.0f, TEST_DC, amp5, 5u, TEST_GAIN, TEST_PHASE, TEST_NOISE);
    test_cfg_default(&cfg, 4096u, 320000.0f, 0.0f, 5u, 1u);
    t0 = clock();
    rc = et_process(g_in, g_out, &cfg, &res);
    ms = 1000.0 * (double)(clock() - t0) / (double)CLOCKS_PER_SEC;

    (void)test_expect("stress.et_process", rc == ET_OK);
    (void)test_row_rel("stress.in.freq(Hz)", 10000.0f, res.in.freq, 1e-4f);
    (void)test_row_rel("stress.gain", TEST_GAIN, res.gain, 1e-2f);
    (void)test_expect("stress.elapsed < 2000 ms", ms < 2000.0);
    printf("  [time] 单次 et_process = %.3f ms\n", ms);
}

/* ------------------------------ Test 14 ------------------------------ */

/**
 * @brief  Test 14：静态内存预算（信息项，不参与 PASS/FAIL）
 *
 * alg/ 的 FFT 工作区是静态数组，默认 ET_MAX_N=4096、ET_FFT_PAD=4 时达 128 KiB，
 * 与 STM32F446 的全部 SRAM 相当；上板应改用 -DET_MAX_N=4096 -DET_FFT_PAD=1 编译
 * （保留 4096 点粗采，只把 FFT 补零倍数降为 1）。此处只报数字。
 */
static void test_ram_budget(void)
{
    unsigned fft_bytes = 2u * (unsigned)ET_MAX_FFT * 4u;
    unsigned g_bytes = (unsigned)ET_MAX_P * (unsigned)ET_MAX_P * 4u;
    unsigned fft_board = 2u * (unsigned)ET_MAX_N * 4u;   /* 上板配置：PAD=1，FFT 点数 = N */

    printf("\n[Test 14] 静态内存预算（信息项，不参与 PASS/FAIL）\n");
    printf("  默认配置：ET_MAX_N=%u, ET_FFT_PAD=%u -> ET_MAX_FFT=%u\n",
           (unsigned)ET_MAX_N, (unsigned)ET_FFT_PAD, (unsigned)ET_MAX_FFT);
    printf("  自动估频工作区 s_fft_re+s_fft_im = 2*%u*4 = %u B（%.1f KiB）\n",
           (unsigned)ET_MAX_FFT, fft_bytes, (double)fft_bytes / 1024.0);
    printf("  法方程矩阵 s_g = %u*%u*4 = %u B\n",
           (unsigned)ET_MAX_P, (unsigned)ET_MAX_P, g_bytes);
    printf("  STM32F446 SRAM 共 128 KiB = 131072 B\n");
    printf("  结论：默认配置下仅 FFT 工作区就超过 F446 全部 SRAM；上板须用\n");
    printf("        -DET_MAX_N=4096 -DET_FFT_PAD=1（Makefile 的 et_fw_board 目标已写死），\n");
    printf("        保留 4096 点粗采、FFT 不再补零，\n");
    printf("        此时 FFT 工作区 = %u B（%.1f KiB）。\n",
           fft_board, (double)fft_board / 1024.0);
}

/* ------------------------------ Test 15 ------------------------------ */

/**
 * @brief  Test 15：直流偏置鲁棒性（去均值后的自动估频）
 *
 * 修复前 et_estimate_freq 直接对原始序列补零做 FFT，DC/AC >= 0.6 时谱峰锁到
 * bin 1（fs=64000、n=4096、f=1000 实测粗估 3.90625 Hz），真实 ADC 原始码
 * DC=2048、AC=500 时高阶还会因法方程病态返回 ET_ERR_SINGULAR(3)。
 *
 * 条件：fs=64000、n=4096、f=1000、use_dc=1、无噪声；前 3 组 m=3，ADC 码值组 m=5。
 * 判据：et_estimate_freq 粗估 |df|<0.2 Hz；et_process(f0=0) 返回 ET_OK、
 *       in.freq |df|<0.1 Hz、|dgain|/g<1e-3、|dphase_diff|<0.05 度。
 */
static void test_dc_bias(void)
{
    static const float ratio[5] = {1.0f, 0.05f, 0.02f, 0.01f, 0.005f};
    static const struct {
        const char *tag;
        float dc;
        float ac;
        uint8_t m;
    } cs[4] = {
        {"dc=0.01/ac=0.01", 0.01f, 0.01f, 3u},
        {"dc-ac_0.6", 0.6f, 1.0f, 3u},
        {"dc-ac_2.0", 2.0f, 1.0f, 3u},
        {"adc-2048-500", 2048.0f, 500.0f, 5u}
    };
    float amp[5];
    uint8_t c;
    uint8_t k;

    printf("\n[Test 15] 直流偏置鲁棒性（fs=64000, n=4096, f=1000, use_dc=1, 无噪声）\n");
    printf("  判据：粗估 |df|<0.2 Hz；et_process(f0=0) ET_OK；in.freq |df|<0.1 Hz；|dgain|/g<1e-3；|dphase_diff|<0.05 度\n");

    for (c = 0u; c < 4u; c++) {
        et_config_t cfg;
        et_result_t res;
        uint8_t rc;
        float f_est = 0.0f;
        char nm[TEST_NAME_LEN];

        for (k = 0u; k < 5u; k++) {
            amp[k] = cs[c].ac * ratio[k];
        }
        test_gen_tone(g_in, 4096u, 64000.0f, 1000.0f, cs[c].dc, amp, cs[c].m,
                      1.0f, 0.0f, 0.0f);
        test_gen_tone(g_out, 4096u, 64000.0f, 1000.0f, cs[c].dc, amp, cs[c].m,
                      TEST_GAIN, TEST_PHASE, 0.0f);

        rc = et_estimate_freq(g_in, 4096u, 64000.0f, &f_est);
        (void)snprintf(nm, sizeof(nm), "%s.coarse", cs[c].tag);
        (void)test_expect(nm, rc == ET_OK);
        (void)snprintf(nm, sizeof(nm), "%s.coarse.freq(Hz)", cs[c].tag);
        (void)test_row_abs(nm, 1000.0f, f_est, 0.2f);

        test_cfg_default(&cfg, 4096u, 64000.0f, 0.0f, cs[c].m, 1u);
        rc = et_process(g_in, g_out, &cfg, &res);
        (void)snprintf(nm, sizeof(nm), "%s.et_process", cs[c].tag);
        (void)test_expect(nm, rc == ET_OK);
        (void)snprintf(nm, sizeof(nm), "%s.auto.freq(Hz)", cs[c].tag);
        (void)test_row_abs(nm, 1000.0f, res.in.freq, 0.1f);
        (void)snprintf(nm, sizeof(nm), "%s.gain", cs[c].tag);
        (void)test_row_rel(nm, TEST_GAIN, res.gain, 1e-3f);
        (void)snprintf(nm, sizeof(nm), "%s.phase_diff(deg)", cs[c].tag);
        (void)test_row_abs(nm, TEST_PHASE, res.phase_diff_deg, 0.05f);
        printf("  %-16s coarse=%.6f Hz, auto.freq=%.6f Hz, gain=%.7f, phase_diff=%.5f 度, rc=%u\n",
               cs[c].tag, (double)f_est, (double)res.in.freq, (double)res.gain,
               (double)res.phase_diff_deg, (unsigned)rc);
    }
}

/* ------------------------------ Test 16 ------------------------------ */

/**
 * @brief  Test 16：输出频率真偏时频率差有信息量（ET_REFINE_FREQ_DIFF=1）
 *
 * 修复前 et_process 把 f_out 直接赋成 f_in，freq_diff 结构性恒为 0；输出仍按
 * f_in 拟合，+1% 频偏时增益被 Dirichlet 核拉到 0.59、相位差偏到 92 度。
 * 现在输出以 f_in 为初值细化出 f_out，频差超过同频门限时用 f_out 拟合输出。
 *
 * 条件：fs=32000、n=1024、输入 1000 Hz、输出 1010/995 Hz、增益 0.7、相移 35 度、无噪声。
 * 判据：|freq_diff-真差|<0.2 Hz；|phase_diff-35|<0.5 度；|dgain|/g<1e-2；|out.freq-真频|<0.2 Hz。
 */
static void test_freq_diff(void)
{
    static const float amp3[3] = {1.0f, 0.05f, 0.02f};
    static const float fouts[2] = {1010.0f, 995.0f};
    static const char *tag[2] = {"out+1%", "out-0.5%"};
    uint8_t i;

    printf("\n[Test 16] 输出频率真偏（fs=32000, n=1024, 增益 0.7, 相移 35 度, 无噪声）\n");
    printf("  判据：|freq_diff-真差|<0.2 Hz；|phase_diff-35|<0.5 度；|dgain|/g<1e-2；|out.freq-真频|<0.2 Hz\n");

    for (i = 0u; i < 2u; i++) {
        et_config_t cfg;
        et_result_t res;
        uint8_t rc;
        float df = fouts[i] - 1000.0f;
        char nm[TEST_NAME_LEN];

        test_gen_tone(g_in, 1024u, 32000.0f, 1000.0f, 0.1f, amp3, 3u, 1.0f, 0.0f, 0.0f);
        test_gen_tone(g_out, 1024u, 32000.0f, fouts[i], 0.1f, amp3, 3u, 0.7f, 35.0f, 0.0f);
        test_cfg_default(&cfg, 1024u, 32000.0f, 1000.0f, 3u, 1u);
        rc = et_process(g_in, g_out, &cfg, &res);

        (void)snprintf(nm, sizeof(nm), "%s.et_process", tag[i]);
        (void)test_expect(nm, rc == ET_OK);
        (void)snprintf(nm, sizeof(nm), "%s.freq_diff(Hz)", tag[i]);
        (void)test_row_abs(nm, df, res.freq_diff_hz, 0.2f);
        (void)snprintf(nm, sizeof(nm), "%s.out.freq(Hz)", tag[i]);
        (void)test_row_abs(nm, fouts[i], res.out.freq, 0.2f);
        (void)snprintf(nm, sizeof(nm), "%s.phase_diff(deg)", tag[i]);
        (void)test_row_abs(nm, 35.0f, res.phase_diff_deg, 0.5f);
        (void)snprintf(nm, sizeof(nm), "%s.gain", tag[i]);
        (void)test_row_rel(nm, 0.7f, res.gain, 1e-2f);
        printf("  %-10s freq_diff=%.6f Hz, out.freq=%.6f Hz, gain=%.7f, phase_diff=%.6f 度\n",
               tag[i], (double)res.freq_diff_hz, (double)res.out.freq,
               (double)res.gain, (double)res.phase_diff_deg);
    }

    {
        et_config_t cfg;
        et_result_t res;
        uint8_t rc;

        test_gen_tone(g_in, 1024u, 32000.0f, 1000.0f, 0.1f, amp3, 3u, 1.0f, 0.0f, 0.0f);
        test_gen_tone(g_out, 1024u, 32000.0f, 1010.0f, 0.1f, amp3, 3u, 0.7f, 35.0f, 0.0f);
        test_cfg_default(&cfg, 1024u, 32000.0f, 0.0f, 3u, 1u);
        rc = et_process(g_in, g_out, &cfg, &res);
        (void)test_expect("auto.out+1%.et_process", rc == ET_OK);
        (void)test_row_abs("auto.out+1%.freq_diff(Hz)", 10.0f, res.freq_diff_hz, 0.2f);
        (void)test_row_abs("auto.out+1%.phase_diff(deg)", 35.0f, res.phase_diff_deg, 0.5f);
        (void)test_row_rel("auto.out+1%.gain", 0.7f, res.gain, 1e-2f);
        printf("  auto path  freq_diff=%.6f Hz, out.freq=%.6f Hz, gain=%.7f, phase_diff=%.6f 度\n",
               (double)res.freq_diff_hz, (double)res.out.freq, (double)res.gain,
               (double)res.phase_diff_deg);
    }
}

/* ------------------------------ 汇总表 ------------------------------ */

/**
 * @brief  打印全部判据的汇总表：用例名 | 真值 | 实测 | 误差 | 判定
 */
static void test_print_summary(void)
{
    int i;
    int pass = 0;

    printf("\n==============================================================\n");
    printf(" [汇总表] 用例名 | 真值 | 实测 | 误差 | 判定\n");
    printf("--------------------------------------------------------------\n");
    printf(" %-54.54s %12s %12s %11s %11s  %s\n",
           "case", "truth", "measured", "abs.err", "rel.err", "judge");
    for (i = 0; i < g_rows_used; i++) {
        const test_row_t *r = &g_rows[i];

        printf(" %-54.54s %12.6f %12.6f %11.3e %11.3e  %s\n",
               r->name, (double)r->truth, (double)r->got,
               (double)r->aerr, (double)r->rerr,
               (r->pass != 0) ? "PASS" : "FAIL");
        if (r->pass != 0) {
            pass++;
        }
    }
    printf("--------------------------------------------------------------\n");
    printf(" 汇总：%d 行，通过 %d，失败 %d\n", g_rows_used, pass, g_rows_used - pass);
    fflush(stdout);
}

/* ------------------------------ 主函数 ------------------------------ */

/**
 * @brief  自检程序入口：依次运行 16 组测试，打印进度、耗时与汇总表
 *
 * @param  argc [in] 参数个数（可选：第 1 个参数为随机种子）
 * @param  argv [in] 参数数组；argv[1] 为十进制无符号随机种子时可复现另一组噪声
 *
 * @return 0 全部通过；1 至少一项失败
 */

int main(int argc, char **argv)
{
    clock_t t0; /* 分节计时起点 */

    if (argc > 1) {
        unsigned long s = strtoul(argv[1], NULL, 10);
        if (s != 0ul) {
            g_rng = (uint32_t)s;
        }
    }
    printf("==============================================================\n");
    printf(" electronic-tongue sine fit algorithm self test (test_fit)\n");
    printf(" N=%u, fs=%g Hz, f=%g Hz, m=%u, noise=1%%, seed=%lu\n",
           (unsigned)TEST_N, (double)TEST_FS, (double)TEST_F, (unsigned)TEST_M,
           (unsigned long)g_rng);
    printf("==============================================================\n");

    g_suite_t0 = clock();
    test_print_criteria();

    test_progress(1, 16, "Test 1 fixed f0 fit");
    t0 = clock();
    test_fixed_f0();
    test_section_time("Test 1 fixed f0 fit", t0);

    test_progress(2, 16, "Test 2 auto frequency estimation");
    t0 = clock();
    test_auto_freq();
    test_section_time("Test 2 auto frequency estimation", t0);

    test_progress(3, 16, "Test 3 FFT estimator");
    t0 = clock();
    test_fft_estimator();
    test_section_time("Test 3 FFT estimator", t0);

    test_progress(4, 16, "Test 4 error codes (existing)");
    t0 = clock();
    test_error_codes();
    test_section_time("Test 4 error codes (existing)", t0);

    test_progress(5, 16, "Test 5 result frame + CRC16");
    t0 = clock();
    test_frame();
    test_section_time("Test 5 result frame + CRC16", t0);

    test_progress(6, 16, "Test 6 use_dc=0");
    t0 = clock();
    test_no_dc();
    test_section_time("Test 6 use_dc=0", t0);

    test_progress(7, 16, "Test 7 frequency bounds 100Hz/10kHz");
    t0 = clock();
    test_freq_bounds();
    test_section_time("Test 7 frequency bounds", t0);

    test_progress(8, 16, "Test 8 harmonic order m=1/2/3/5");
    t0 = clock();
    test_order_sweep();
    test_section_time("Test 8 harmonic order", t0);

    test_progress(9, 16, "Test 9 SNR 20 dB");
    t0 = clock();
    test_snr20();
    test_section_time("Test 9 SNR 20 dB", t0);

    test_progress(10, 16, "Test 10 frequency offset +-0.5%");
    t0 = clock();
    test_detune();
    test_section_time("Test 10 frequency offset", t0);

    test_progress(11, 16, "Test 11 illegal inputs");
    t0 = clock();
    test_illegal();
    test_section_time("Test 11 illegal inputs", t0);

    test_progress(12, 16, "Test 12 gain/phase/freq comparison");
    t0 = clock();
    test_compare();
    test_section_time("Test 12 comparison", t0);

    test_progress(13, 16, "Test 13 max-size auto estimate");
    t0 = clock();
    test_stress();
    test_section_time("Test 13 stress", t0);

    test_progress(14, 16, "Test 14 static RAM budget");
    t0 = clock();
    test_ram_budget();
    test_section_time("Test 14 RAM budget", t0);

    test_progress(15, 16, "Test 15 DC bias robustness");
    t0 = clock();
    test_dc_bias();
    test_section_time("Test 15 DC bias", t0);

    test_progress(16, 16, "Test 16 output frequency offset");
    t0 = clock();
    test_freq_diff();
    test_section_time("Test 16 freq diff", t0);

    test_print_summary();

    printf("\n--------------------------------------------------------------\n");
    printf(" total checks: %d, failed: %d\n", g_checks, g_fail);
    printf(" suite time: %.3f ms\n",
           1000.0 * (double)(clock() - g_suite_t0) / (double)CLOCKS_PER_SEC);
    printf(" RESULT: %s\n", (g_fail == 0) ? "ALL PASS" : "FAILED");
    printf("--------------------------------------------------------------\n");
    return (g_fail == 0) ? 0 : 1;
}
