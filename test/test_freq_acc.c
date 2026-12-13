/**
 * @file    test_freq_acc.c
 * @brief   频率估计精度自检：et_estimate_freq（FFT 粗估）+ et_refine_freq（最小二乘细化）
 *
 * 覆盖内容：
 *   A. 任务书判据工况：N=4096、fs=64000 Hz、f=1000 Hz、1% 白噪声、20 个随机种子，
 *      判据为"细化后频率相对误差 <= 1e-5"；同时打印粗估值，用来说明为什么必须细化。
 *   B. 同一工况无噪声：看残余系统偏差（理论上应接近 0）。
 *   C. 100 Hz~10 kHz 全频段扫（带 2/3 次谐波），只报告不判死，
 *      并换算成"精采 32 个周期上的相位影响"（2*pi*32*相对误差，单位度）。
 *   D. 参数与错误码：空指针、点数越界、频率越界、n 不是 2 的幂。
 *
 * 真值用 double 合成，被验证的算法全部是单精度 float；噪声用固定种子 xorshift32 +
 * Box-Muller，结果完全可重复。
 *
 * 退出码：0 全部通过；1 至少一项失败。
 */

#include <math.h>
#include <stdio.h>

#include "et_api.h"

/* ------------------------------ 测试参数 ------------------------------ */

#define ACC_N        4096u    /* 采样点数（粗采） */
#define ACC_FS       64000.0f /* 采样率，Hz */
#define ACC_F        1000.0    /* 基波频率，Hz */
#define ACC_NOISE    0.01      /* 白噪声标准差 = 基波幅值的 1% */
#define ACC_SEEDS    20u       /* A 组逐条列出的种子数 */
#define ACC_STAT_SEEDS 200u    /* A 组统计用的独立噪声实现数 */
#define ACC_TOL_REL  1.0e-5    /* 任务书判据：相对误差 <= 1e-5 */
#define ACC_PI_D     3.14159265358979323846

/* ------------------------------ 全局状态 ------------------------------ */

static float g_x[ET_MAX_N];  /* 合成信号缓冲 */
static uint32_t g_rng = 1u;  /* 随机种子 */
static int g_checks = 0;     /* 累计判据数 */
static int g_fail = 0;       /* 累计失败数 */

/* ------------------------------ 工具函数 ------------------------------ */

/**
 * @brief  xorshift32 伪随机数发生器
 *
 * @return [0,1) 区间均匀分布的单精度随机数
 */
static float acc_rand_uniform(void)
{
    uint32_t x = g_rng;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g_rng = x;
    return (float)(x >> 8) * (1.0f / 16777216.0f);
}

/**
 * @brief  标准正态随机数（Box-Muller）
 *
 * @return 均值 0、标准差 1 的单精度随机数
 */
static float acc_rand_gauss(void)
{
    float u1 = acc_rand_uniform();
    float u2 = acc_rand_uniform();

    if (u1 < 1.0e-7f) {
        u1 = 1.0e-7f;
    }
    return sqrtf(-2.0f * logf(u1)) * cosf(6.28318530717959f * u2);
}

/**
 * @brief  合成测试信号：直流 0.1 + 基波 1.0 + 可选谐波 + 可选噪声
 *
 * @param  n     [in] 点数
 * @param  fs    [in] 采样率，Hz
 * @param  f     [in] 基波频率，Hz
 * @param  h2    [in] 2 次谐波幅值
 * @param  h3    [in] 3 次谐波幅值
 * @param  noise [in] 白噪声标准差（0 表示无噪声）
 * @param  seed  [in] 随机种子
 */
static void acc_gen(uint32_t n, float fs, double f, double h2, double h3,
                    double noise, uint32_t seed)
{
    uint32_t i;

    g_rng = seed;
    for (i = 0u; i < n; i++) {
        double t = (double)i / (double)fs;
        double v = 0.1 + sin(2.0 * ACC_PI_D * f * t);

        if (h2 != 0.0) {
            v += h2 * sin(2.0 * 2.0 * ACC_PI_D * f * t);
        }
        if (h3 != 0.0) {
            v += h3 * sin(3.0 * 2.0 * ACC_PI_D * f * t);
        }
        if (noise > 0.0) {
            v += noise * (double)acc_rand_gauss();
        }
        g_x[i] = (float)v;
    }
}

/**
 * @brief  记录一条判据结果
 *
 * @param  name [in] 判据名
 * @param  got  [in] 实测值
 * @param  tol  [in] 容差
 *
 * @return 1 通过；0 失败
 */
static int acc_check(const char *name, double got, double tol)
{
    int ok = (got <= tol);

    printf("  %-34s %12.4e  tol=%.1e  %s\n", name, got, tol, (ok != 0) ? "PASS" : "FAIL");
    g_checks++;
    if (ok == 0) {
        g_fail++;
    }
    return ok;
}

/* ------------------------------ 测试用例 ------------------------------ */

/**
 * @brief  A 组：任务书判据工况（1 kHz、1% 噪声、20 个种子）
 *
 * 同时统计粗估与细化后的相对误差最大值，直接回答"1e-5 达不达得到"。
 */
static void acc_case_a(void)
{
    double worst_c = 0.0;
    double worst_r = 0.0;
    uint32_t s;

    printf("\n[A] criterion case: N=%u, fs=%.0f Hz, f=%.0f Hz, noise=%.1f%%, %u seeds\n",
           (unsigned)ACC_N, (double)ACC_FS, ACC_F, 100.0 * ACC_NOISE, (unsigned)ACC_SEEDS);
    printf("  %6s %16s %12s %18s %12s\n", "seed", "coarse(Hz)", "rel", "refined(Hz)", "rel");
    for (s = 1u; s <= ACC_SEEDS; s++) {
        float fc = 0.0f;
        float fr = 0.0f;
        double ec;
        double er;

        acc_gen(ACC_N, ACC_FS, ACC_F, 0.0, 0.02, ACC_NOISE, s);
        if (et_estimate_freq(g_x, ACC_N, ACC_FS, &fc) != ET_OK) {
            printf("  seed %u: et_estimate_freq failed\n", (unsigned)s);
            g_checks++;
            g_fail++;
            continue;
        }
        if (et_refine_freq(g_x, ACC_N, ACC_FS, fc, &fr) != ET_OK) {
            printf("  seed %u: et_refine_freq failed\n", (unsigned)s);
            g_checks++;
            g_fail++;
            continue;
        }
        ec = fabs((double)fc - ACC_F) / ACC_F;
        er = fabs((double)fr - ACC_F) / ACC_F;
        if (ec > worst_c) {
            worst_c = ec;
        }
        if (er > worst_r) {
            worst_r = er;
        }
        printf("  %6u %16.6f %12.3e %18.9f %12.3e\n",
               (unsigned)s, (double)fc, ec, (double)fr, er);
    }
    printf("  worst coarse  = %.3e (对应 %.4f Hz)\n", worst_c, worst_c * ACC_F);
    printf("  worst refined = %.3e (对应 %.4f Hz)\n", worst_r, worst_r * ACC_F);
    (void)acc_check("A1 refined worst rel err <= 1e-5", worst_r, ACC_TOL_REL);

    /* 统计层面：换 200 次独立噪声实现，看尾部会不会超判据 */
    {
        double sum = 0.0;
        double sum2 = 0.0;
        double wmax = 0.0;
        uint32_t over = 0u;
        uint32_t i;

        for (i = 0u; i < ACC_STAT_SEEDS; i++) {
            float fc = 0.0f;
            float fr = 0.0f;
            double e;

            acc_gen(ACC_N, ACC_FS, ACC_F, 0.0, 0.02, ACC_NOISE, i * 7919u + 13u);
            if ((et_estimate_freq(g_x, ACC_N, ACC_FS, &fc) != ET_OK) ||
                (et_refine_freq(g_x, ACC_N, ACC_FS, fc, &fr) != ET_OK)) {
                continue;
            }
            e = fabs((double)fr - ACC_F) / ACC_F;
            sum += e;
            sum2 += e * e;
            if (e > wmax) {
                wmax = e;
            }
            if (e > ACC_TOL_REL) {
                over++;
            }
        }
        {
            double mean = sum / (double)ACC_STAT_SEEDS;
            double sd = sqrt(sum2 / (double)ACC_STAT_SEEDS - mean * mean);

            printf("  %u 次独立噪声实现：最大 %.3e，均值 %.3e，标准差 %.3e，超判据次数 %u\n",
                   (unsigned)ACC_STAT_SEEDS, wmax, mean, sd, (unsigned)over);
        }
        (void)acc_check("A2 200-implementation max rel err <= 1e-5", wmax, ACC_TOL_REL);
        (void)acc_check("A3 no implementation exceeds 1e-5", (double)over, 0.0);
    }
}

/**
 * @brief  B 组：无噪声，看细化后的残余系统偏差
 */
static void acc_case_b(void)
{
    float fc = 0.0f;
    float fr = 0.0f;
    double rel;

    printf("\n[B] noiseless, same operating point (residual systematic bias)\n");
    acc_gen(ACC_N, ACC_FS, ACC_F, 0.0, 0.02, 0.0, 7u);
    if ((et_estimate_freq(g_x, ACC_N, ACC_FS, &fc) != ET_OK) ||
        (et_refine_freq(g_x, ACC_N, ACC_FS, fc, &fr) != ET_OK)) {
        printf("  frequency estimation failed\n");
        g_checks++;
        g_fail++;
        return;
    }
    rel = fabs((double)fr - ACC_F) / ACC_F;
    printf("  coarse=%.6f Hz  refined=%.9f Hz  rel=%.3e\n", (double)fc, (double)fr, rel);
    /*
     * 无噪声时细化值应落在真值上，剩下的偏差来自单精度代价函数的数值地板
     * （4096 点、float 累加，实测约 1e-6 相对），与判据 1e-5 差一个量级。
     */
    (void)acc_check("B1 noiseless rel err <= 2e-6 (numeric floor)", rel, 2.0e-6);
}

/**
 * @brief  C 组：全频段扫（带谐波），报告细化前后的最坏误差与相位影响
 */
static void acc_case_c(void)
{
    static const double freq[8] = { 100.0, 200.0, 500.0, 1000.0, 2000.0, 5000.0, 8000.0, 10000.0 };
    unsigned k;

    printf("\n[C] band sweep 100 Hz~10 kHz, 5 seeds each, 2nd %.0f%% / 3rd %.0f%% harmonics\n",
           2.0, 2.0);
    printf("  %9s %14s %14s %14s\n", "f(Hz)", "coarse worst", "refined worst", "phase impact");
    for (k = 0u; k < 8u; k++) {
        double wc = 0.0;
        double wr = 0.0;
        uint32_t s;

        for (s = 1u; s <= 5u; s++) {
            float fc = 0.0f;
            float fr = 0.0f;
            double ec;
            double er;

            acc_gen(ACC_N, ACC_FS, freq[k], 0.02, 0.02, ACC_NOISE, 100u + s);
            if ((et_estimate_freq(g_x, ACC_N, ACC_FS, &fc) != ET_OK) ||
                (et_refine_freq(g_x, ACC_N, ACC_FS, fc, &fr) != ET_OK)) {
                continue;
            }
            ec = fabs((double)fc - freq[k]) / freq[k];
            er = fabs((double)fr - freq[k]) / freq[k];
            if (ec > wc) {
                wc = ec;
            }
            if (er > wr) {
                wr = er;
            }
        }
        printf("  %9.1f %14.3e %14.3e %11.3f deg\n",
               freq[k], wc, wr, 2.0 * 32.0 * wr * 57.29577951308232);
        if (wr > 1.0e-3) {
            g_fail++; /* 只防"彻底跑飞"，具体精度不在这里判死 */
        }
        g_checks++;
    }
    printf("  (phase impact = 2*pi*32*rel, 即精采 32 个周期上的相位偏差上界)\n");
}

/**
 * @brief  D 组：参数与错误码
 */
static void acc_case_d(void)
{
    float f = 0.0f;
    float x = 0.0f;

    printf("\n[D] parameter and error-code checks\n");
    acc_gen(ACC_N, ACC_FS, ACC_F, 0.0, 0.0, 0.0, 3u);

    printf("  refine(NULL x)            -> %u\n", (unsigned)et_refine_freq(NULL, ACC_N, ACC_FS, ACC_F, &f));
    printf("  refine(NULL f_out)        -> %u\n", (unsigned)et_refine_freq(g_x, ACC_N, ACC_FS, ACC_F, NULL));
    printf("  refine(n=4)               -> %u\n", (unsigned)et_refine_freq(g_x, 4u, ACC_FS, ACC_F, &f));
    printf("  refine(n>ET_MAX_N)        -> %u\n",
           (unsigned)et_refine_freq(g_x, (uint32_t)ET_MAX_N + 1u, ACC_FS, ACC_F, &f));
    printf("  refine(fs=0)              -> %u\n", (unsigned)et_refine_freq(g_x, ACC_N, 0.0f, ACC_F, &f));
    printf("  refine(f=0)               -> %u\n", (unsigned)et_refine_freq(g_x, ACC_N, ACC_FS, 0.0f, &f));
    printf("  refine(f>=fs/2)           -> %u\n",
           (unsigned)et_refine_freq(g_x, ACC_N, ACC_FS, 0.5f * ACC_FS, &f));

    (void)acc_check("D1 NULL x rejected",
                    (et_refine_freq(NULL, ACC_N, ACC_FS, ACC_F, &f) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
    (void)acc_check("D2 NULL f_out rejected",
                    (et_refine_freq(g_x, ACC_N, ACC_FS, ACC_F, NULL) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
    (void)acc_check("D3 n=4 rejected",
                    (et_refine_freq(g_x, 4u, ACC_FS, ACC_F, &f) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
    (void)acc_check("D4 n>ET_MAX_N rejected",
                    (et_refine_freq(g_x, (uint32_t)ET_MAX_N + 1u, ACC_FS, ACC_F, &f) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
    (void)acc_check("D5 fs=0 rejected",
                    (et_refine_freq(g_x, ACC_N, 0.0f, ACC_F, &f) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
    (void)acc_check("D6 f=0 rejected",
                    (et_refine_freq(g_x, ACC_N, ACC_FS, 0.0f, &f) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
    (void)acc_check("D7 f>=fs/2 rejected",
                    (et_refine_freq(g_x, ACC_N, ACC_FS, 0.5f * ACC_FS, &f) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
    (void)acc_check("D8 et_estimate_freq(n not pow2) rejected",
                    (et_estimate_freq(g_x, 1000u, ACC_FS, &x) == ET_ERR_N) ? 0.0 : 1.0, 0.0);
}

/**
 * @brief  程序入口
 *
 * @return 0 全部通过；1 至少一项失败
 */
int main(void)
{
    printf("==============================================================\n");
    printf(" frequency estimation accuracy self test (test_freq_acc)\n");
    printf(" criterion: relative frequency error <= 1e-5 at 1 kHz / 1%% noise\n");
    printf("==============================================================\n");

    acc_case_a();
    acc_case_b();
    acc_case_c();
    acc_case_d();

    printf("\n--------------------------------------------------------------\n");
    printf(" total checks: %d, failed: %d\n", g_checks, g_fail);
    printf(" RESULT: %s\n", (g_fail == 0) ? "ALL PASS" : "FAILED");
    printf("--------------------------------------------------------------\n");
    return (g_fail == 0) ? 0 : 1;
}
