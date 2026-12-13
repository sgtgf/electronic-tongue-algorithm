/**
 * @file    et_fit.c
 * @brief   电子舌正弦激励-响应拟合核心实现
 *
 * 数学方法（严格按任务书）：
 *   模型  y(t) = A0 + sum_{k=1..m}[ a_k*sin(2*pi*k*f*t) + b_k*cos(2*pi*k*f*t) ]，
 *         a 配 sin、b 配 cos；
 *   设计矩阵 Phi 不显式存储，逐点边造边累加 G = Phi^T*Phi（只累加上三角）与
 *   b = Phi^T*y，随后镜像成对称矩阵，做 Cholesky 分解 G = L*L^T，
 *   前代解 L*z = b、回代解 L^T*theta = z；
 *   参数合成 A_k = sqrt(a_k^2+b_k^2)，phi_k = atan2(b_k,a_k) 转度；
 *   THD = sqrt(sum_{k>=2} A_k^2) / A1（A1 = 0 时置 0）；
 *   残差 r = y - yhat，指标 max|r|/(max(y)-min(y)) 与 RMS。
 *
 * 频率估计（cfg.f0 == 0 时）：
 *   先把输入序列减去原 n 点均值（不去均值时直流偏置会把谱峰锁到 bin 1），
 *   再补零到 ET_FFT_PAD 倍（仍为 2 的幂）做 radix-2 FFT，在 1..Nfft/2-1
 *   号 bin 中找幅度最大 bin，再在峰值 bin 及左右各 1 bin 上对"对数功率"做
 *   三点抛物线插值，得到亚 bin 精度的频率；随后自动调用 et_refine_freq
 *   在 ±1 个原始 bin 内做一次最小二乘细化（cfg.f0 > 0 的固定路径不细化）。
 *
 * 频率细化（et_refine_freq，可选）：
 *   粗估是在谱峰上插值，受矩形窗旁瓣与负频镜像影响，存在与噪声无关的系统偏差
 *   （实测 fs=64000、n=4096、f=1000 时约 3.7e-5）。细化改在 f0±1 个 bin 内直接
 *   最小化"单频 2 参数最小二乘"的残差平方和：纯正弦在真实频率处残差为 0，
 *   所以最小值理论上落在真值上。残差用两遍扫描直接累加（避免 q-投影 的相消误差），
 *   搜索用 5 点粗扫 + 黄金分割。实测相对误差压到 5e-6 量级。
 *
 * 实现约定：
 *   - 全部数据与运算使用单精度 float；
 *   - 相位用递推（每采样点加固定角增量并折回 [0,2*pi)），而不是直接算
 *     2*pi*k*f*i/fs，避免大角度在单精度下 tan 级分辨率损失；
 *   - 工作区为文件内静态数组，不使用 malloc，不使用 VLA；
 *     因此本模块不可重入（同一时刻只允许一个计算在使用工作区）。
 */

#include <math.h>
#include <string.h>

#include "et_api.h"

/* ------------------------- 静态工作区（全静态分配） ------------------------- */

static float s_g[ET_MAX_P][ET_MAX_P]; /* 法方程矩阵 G = Phi^T*Phi，先累加上三角 */
static float s_rhs[ET_MAX_P];         /* 法方程右端 b = Phi^T*y */
static float s_phi[ET_MAX_P];         /* 当前采样点的设计矩阵一行 */
static float s_theta[ET_MAX_P];       /* 解出的模型系数 theta */
static float s_ang[ET_MAX_M];         /* 各阶谐波当前相位角，rad */
static float s_dang[ET_MAX_M];        /* 各阶谐波每采样点相位增量，rad/点 */
static float s_fft_re[ET_MAX_FFT];    /* 自动估频 FFT 实部工作区 */
static float s_fft_im[ET_MAX_FFT];    /* 自动估频 FFT 虚部工作区 */

/* ----------------------------- 内部工具函数 ----------------------------- */

/**
 * @brief  初始化各阶谐波的相位递推状态（从 t=0 开始）
 *
 * @param  f   [in] 基波频率，Hz
 * @param  fs  [in] 采样率，Hz
 * @param  m   [in] 谐波阶数
 *
 * 第 k 阶角增量 = 2*pi*k*f/fs（rad/点）。调用前已由 et_fit_signal / et_process
 * 保证 m*f < fs/2，因此增量 < pi，每步最多折回一次 2*pi 即可。
 */
static void et_phase_init(float f, float fs, uint8_t m)
{
    uint8_t k;

    for (k = 0u; k < m; k++) {
        s_dang[k] = ET_TWO_PI * (f * (float)(k + 1u)) / fs;
        s_ang[k] = 0.0f;
    }
}

/**
 * @brief  生成当前采样点的设计矩阵一行，并推进到下一采样点的相位
 *
 * @param  use_dc [in]  1：第一列为常数 1（直流项）；0：无直流列
 * @param  m      [in]  谐波阶数
 * @param  phi    [out] 设计矩阵行，长度 p = 2*m + (use_dc ? 1 : 0)
 *
 * 列顺序：直流（可选）-> 第 1 阶 sin、cos -> 第 2 阶 sin、cos -> ...
 * 单位：phi 各列量纲为 1（基函数值）。
 */
static void et_phi_next(uint8_t use_dc, uint8_t m, float *phi)
{
    uint8_t idx = 0u;
    uint8_t k;

    if (use_dc != 0u) {
        phi[idx] = 1.0f;
        idx++;
    }
    for (k = 0u; k < m; k++) {
        phi[idx] = sinf(s_ang[k]);
        idx++;
        phi[idx] = cosf(s_ang[k]);
        idx++;
    }
    /* 推进相位并折回 [0, 2*pi)（单次减法足够：每步增量 < pi） */
    for (k = 0u; k < m; k++) {
        float a = s_ang[k] + s_dang[k];
        if (a >= ET_TWO_PI) {
            a -= ET_TWO_PI;
        }
        s_ang[k] = a;
    }
}

/**
 * @brief  逐点累加法方程 G = Phi^T*Phi（仅上三角）与 b = Phi^T*y，并统计 y 的极值
 *
 * @param  y      [in]  采样序列，长度 n
 * @param  n      [in]  采样点数
 * @param  fs     [in]  采样率，Hz
 * @param  f      [in]  基波频率，Hz
 * @param  m      [in]  谐波阶数
 * @param  use_dc [in]  是否含直流项
 * @param  p      [in]  参数个数 p = 2*m + (use_dc ? 1 : 0)
 * @param  ymin   [out] y 的最小值
 * @param  ymax   [out] y 的最大值
 *
 * 说明：G 只累加 i<=j 的上三角元素，函数末尾镜像到下三角，得到完整对称矩阵。
 * 这样既省一半乘法，也保证数值上严格对称，便于 Cholesky 分解。
 */
static void et_accumulate(const float *y, uint32_t n, float fs, float f,
                          uint8_t m, uint8_t use_dc, uint8_t p,
                          float *ymin, float *ymax)
{
    uint32_t i;
    uint8_t r;
    uint8_t c;
    float lo;
    float hi;

    memset(s_g, 0, sizeof(s_g));
    memset(s_rhs, 0, sizeof(s_rhs));
    et_phase_init(f, fs, m);

    lo = y[0];
    hi = y[0];
    for (i = 0u; i < n; i++) {
        float yi = y[i];

        if (yi < lo) {
            lo = yi;
        }
        if (yi > hi) {
            hi = yi;
        }
        et_phi_next(use_dc, m, s_phi);
        for (r = 0u; r < p; r++) {
            float pr = s_phi[r];
            s_rhs[r] += pr * yi;
            for (c = r; c < p; c++) {
                s_g[r][c] += pr * s_phi[c]; /* 只累加上三角（r <= c） */
            }
        }
    }

    /* 上三角镜像到下三角：G 对称 */
    for (r = 0u; r < p; r++) {
        for (c = 0u; c < r; c++) {
            s_g[r][c] = s_g[c][r];
        }
    }
    *ymin = lo;
    *ymax = hi;
}

/**
 * @brief  Cholesky 分解 G = L*L^T（只算下三角）并解 G*theta = rhs
 *
 * @param  p [in] 矩阵阶数（= 参数个数）
 *
 * @return ET_OK(0) 成功；
 *         ET_ERR_SINGULAR(3) 对角元 <= 0（矩阵非正定或奇异）。
 *
 * 输入 s_g 为完整对称矩阵（原地被 L 的下三角覆盖），s_rhs 为右端；
 * 解出的系数写入 s_theta。分解、前代、回代全部为单精度 float 运算。
 */
static uint8_t et_chol_solve(uint8_t p)
{
    uint8_t i;
    uint8_t j;
    uint8_t k;

    /* 1) 分解：L[j][j] = sqrt(G[j][j] - sum_{k<j} L[j][k]^2)，
     *          L[i][j] = (G[i][j] - sum_{k<j} L[i][k]*L[j][k]) / L[j][j]   (i > j) */
    for (j = 0u; j < p; j++) {
        float sum = s_g[j][j];

        for (k = 0u; k < j; k++) {
            sum -= s_g[j][k] * s_g[j][k];
        }
        if (!(sum > 0.0f)) {
            return ET_ERR_SINGULAR;
        }
        s_g[j][j] = sqrtf(sum);
        for (i = (uint8_t)(j + 1u); i < p; i++) {
            float t = s_g[i][j];
            for (k = 0u; k < j; k++) {
                t -= s_g[i][k] * s_g[j][k];
            }
            s_g[i][j] = t / s_g[j][j];
        }
    }

    /* 2) 前代解 L*z = rhs，z 暂存于 s_theta */
    for (i = 0u; i < p; i++) {
        float t = s_rhs[i];
        for (k = 0u; k < i; k++) {
            t -= s_g[i][k] * s_theta[k];
        }
        s_theta[i] = t / s_g[i][i];
    }

    /* 3) 回代解 L^T*theta = z */
    for (j = p; j > 0u; j--) {
        i = (uint8_t)(j - 1u);
        {
            float t = s_theta[i];
            for (k = (uint8_t)(i + 1u); k < p; k++) {
                t -= s_g[k][i] * s_theta[k];
            }
            s_theta[i] = t / s_g[i][i];
        }
    }
    return ET_OK;
}

/**
 * @brief  由解出的系数 theta 合成单通道参数（a0、基波幅值/频率/相位、THD）
 *
 * @param  m      [in]  谐波阶数
 * @param  use_dc [in]  是否含直流项
 * @param  sig    [in,out] 结果结构体，本函数写 a0/amp/phase_deg/thd（freq 由调用者填）
 *
 * 幅值 A_k = sqrt(a_k^2 + b_k^2)，相位 phi_k = atan2(b_k, a_k)（度）；
 * THD = sqrt(sum_{k>=2} A_k^2) / A1，A1 = 0 时置 0。
 */
static void et_make_params(uint8_t m, uint8_t use_dc, et_sig_t *sig)
{
    uint8_t k;
    uint8_t base = (use_dc != 0u) ? 1u : 0u;
    float a1 = s_theta[base];
    float b1 = s_theta[base + 1u];
    float thd_sq = 0.0f;

    sig->a0 = (use_dc != 0u) ? s_theta[0] : 0.0f;
    sig->amp = sqrtf(a1 * a1 + b1 * b1);
    sig->phase_deg = atan2f(b1, a1) * ET_RAD2DEG;

    for (k = 2u; k <= m; k++) {
        uint8_t ia = (uint8_t)(base + 2u * (uint8_t)(k - 1u));
        float ak = s_theta[ia];
        float bk = s_theta[(uint8_t)(ia + 1u)];
        thd_sq += ak * ak + bk * bk;
    }
    if (sig->amp > 0.0f) {
        sig->thd = sqrtf(thd_sq) / sig->amp;
    } else {
        sig->thd = 0.0f;
    }
}

/**
 * @brief  由 theta 回算拟合波形，统计残差指标 res_pp 与 res_rms
 *
 * @param  y       [in]  采样序列，长度 n
 * @param  n       [in]  采样点数
 * @param  fs      [in]  采样率，Hz
 * @param  f       [in]  基波频率，Hz
 * @param  m       [in]  谐波阶数
 * @param  use_dc  [in]  是否含直流项
 * @param  ymin    [in]  y 的最小值
 * @param  ymax    [in]  y 的最大值
 * @param  sig     [in,out] 结果结构体，本函数写 res_pp 与 res_rms
 *
 * res_pp  = max|y - yhat| / (max(y)-min(y))（峰峰值为 0 时置 0）；
 * res_rms = sqrt(mean((y - yhat)^2))。
 */
static void et_residual(const float *y, uint32_t n, float fs, float f,
                        uint8_t m, uint8_t use_dc, float ymin, float ymax,
                        et_sig_t *sig)
{
    uint32_t i;
    uint8_t r;
    uint8_t p = (uint8_t)(2u * (uint32_t)m + ((use_dc != 0u) ? 1u : 0u));
    float rmax = 0.0f;
    float sumsq = 0.0f;

    et_phase_init(f, fs, m);
    for (i = 0u; i < n; i++) {
        float yhat = 0.0f;
        float diff;

        et_phi_next(use_dc, m, s_phi);
        for (r = 0u; r < p; r++) {
            yhat += s_phi[r] * s_theta[r];
        }
        diff = y[i] - yhat;
        if (diff < 0.0f) {
            diff = -diff;
        }
        if (diff > rmax) {
            rmax = diff;
        }
        /* 注意：此处 diff 已取绝对值，平方不受影响 */
        sumsq += diff * diff;
    }
    sig->res_rms = sqrtf(sumsq / (float)n);
    if (ymax > ymin) {
        sig->res_pp = rmax / (ymax - ymin);
    } else {
        sig->res_pp = 0.0f;
    }
}

/**
 * @brief  对单通道信号做最小二乘正弦拟合（实现见 et_fit.h 的接口说明）
 *
 * @param  y       [in]  采样序列，长度 n，信号单位
 * @param  n       [in]  采样点数，1..ET_MAX_N，且 n >= p+1
 * @param  fs      [in]  采样率，Hz
 * @param  f       [in]  基波频率，Hz，> 0 且 m*f < fs/2
 * @param  m       [in]  谐波阶数，1..ET_MAX_M
 * @param  use_dc  [in]  1：含直流项；0：不含
 * @param  sig     [out] 拟合结果
 *
 * @return ET_OK(0) 成功；ET_ERR_N(1) 参数/点数非法；ET_ERR_M(2) 阶数非法；
 *         ET_ERR_SINGULAR(3) 法方程奇异（对角元 <= 0）。
 */
uint8_t et_fit_signal(const float *y, uint32_t n, float fs, float f,
                      uint8_t m, uint8_t use_dc, et_sig_t *sig)
{
    uint8_t p;
    float ymin = 0.0f;
    float ymax = 0.0f;

    if ((y == NULL) || (sig == NULL)) {
        return ET_ERR_N;
    }
    if ((m < 1u) || (m > ET_MAX_M)) {
        return ET_ERR_M;
    }
    if (use_dc > 1u) {
        return ET_ERR_N;
    }
    if (!(fs > 0.0f) || !(f > 0.0f)) {
        return ET_ERR_N;
    }
    if ((n == 0u) || (n > ET_MAX_N)) {
        return ET_ERR_N;
    }

    p = (uint8_t)(2u * (uint32_t)m + ((use_dc != 0u) ? 1u : 0u));
    if (n < ((uint32_t)p + 1u)) {
        return ET_ERR_N; /* 方程数不足以唯一确定 p 个参数 */
    }
    if (!(f * (float)m < 0.5f * fs)) {
        return ET_ERR_N; /* 最高阶谐波达到或超过奈奎斯特频率 */
    }

    et_accumulate(y, n, fs, f, m, use_dc, p, &ymin, &ymax);
    if (et_chol_solve(p) != ET_OK) {
        return ET_ERR_SINGULAR;
    }

    memset(sig, 0, sizeof(*sig));
    et_make_params(m, use_dc, sig);
    et_residual(y, n, fs, f, m, use_dc, ymin, ymax, sig);
    sig->freq = f;
    return ET_OK;
}

/**
 * @brief  原地 radix-2 FFT（时域抽取，位反转重排）
 *
 * @param  re [in,out] 实部数组，长度 n
 * @param  im [in,out] 虚部数组，长度 n
 * @param  n  [in]     FFT 点数，必须是 2 的幂，2..ET_MAX_FFT
 *
 * 采用负指数（正变换）：X[k] = sum x[i]*exp(-j*2*pi*k*i/n)。
 * 旋转因子用 cosf/sinf 按蝶形逐次计算，避免递推乘法的误差累积。
 * 计算量为 O(n log n)，无额外内存分配。
 */
static void et_fft(float *re, float *im, uint32_t n)
{
    uint32_t i;
    uint32_t j;
    uint32_t len;
    uint32_t half;
    uint32_t k;

    /* ---- 位反转重排 ---- */
    j = 0u;
    for (i = 1u; i < n; i++) {
        uint32_t bit = n >> 1;
        while ((j & bit) != 0u) {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if (i < j) {
            float tr = re[i];
            float ti = im[i];
            re[i] = re[j];
            im[i] = im[j];
            re[j] = tr;
            im[j] = ti;
        }
    }

    /* ---- 蝶形运算 ---- */
    for (len = 2u; len <= n; len <<= 1) {
        half = len >> 1;
        for (i = 0u; i < n; i += len) {
            for (k = 0u; k < half; k++) {
                float ang = -ET_TWO_PI * (float)k / (float)len;
                float wr = cosf(ang);
                float wi = sinf(ang);
                uint32_t i0 = i + k;
                uint32_t i1 = i0 + half;
                float ur = re[i0];
                float ui = im[i0];
                float vr = re[i1] * wr - im[i1] * wi;
                float vi = re[i1] * wi + im[i1] * wr;

                re[i0] = ur + vr;
                im[i0] = ui + vi;
                re[i1] = ur - vr;
                im[i1] = ui - vi;
            }
        }
    }
}

/**
 * @brief  取 FFT 结果的第 k 个 bin 的功率（|X[k]|^2）
 *
 * @param  k [in] bin 序号，0..nfft-1
 * @return 功率值（信号单位的平方）
 */
static float et_fft_power(uint32_t k)
{
    return s_fft_re[k] * s_fft_re[k] + s_fft_im[k] * s_fft_im[k];
}

/**
 * @brief  自动估计单通道信号基频（实现见 et_fit.h 的接口说明）
 *
 * @param  x      [in]  采样序列，长度 n
 * @param  n      [in]  采样点数，2 的幂，8..ET_MAX_N
 * @param  fs     [in]  采样率，Hz
 * @param  f_out  [out] 估计出的基波频率，Hz
 *
 * @return ET_OK(0) 成功；ET_ERR_N(1) 指针为空 / n 非 2 的幂 / 越界 / fs 非法 / 无能量。
 */
uint8_t et_estimate_freq(const float *x, uint32_t n, float fs, float *f_out)
{
    uint32_t i;
    uint32_t k;
    uint32_t kmax = 0u;
    uint32_t half;
    uint32_t nfft;
    float mmax = 0.0f;
    float f_est;
    float mean;

    if ((x == NULL) || (f_out == NULL)) {
        return ET_ERR_N;
    }
    if (!(fs > 0.0f)) {
        return ET_ERR_N;
    }
    if ((n < 8u) || (n > ET_MAX_N)) {
        return ET_ERR_N;
    }
    if ((n & (n - 1u)) != 0u) {
        return ET_ERR_N; /* radix-2 FFT 要求 n 是 2 的幂 */
    }

    /*
     * 先去均值：真实 ADC 原始码的直流偏置可能有几百上千（如 2048），不去掉
     * 时直流泄漏会盖过基波，谱峰锁到 bin 1，估频彻底失效。
     */
    mean = 0.0f;
    for (i = 0u; i < n; i++) {
        mean += x[i];
    }
    mean /= (float)n;

    /* 补零到 nfft = ET_FFT_PAD*n（仍是 2 的幂），再算 FFT */
    nfft = n * ET_FFT_PAD;
    for (i = 0u; i < n; i++) {
        s_fft_re[i] = x[i] - mean;
        s_fft_im[i] = 0.0f;
    }
    for (i = n; i < nfft; i++) {
        s_fft_re[i] = 0.0f;
        s_fft_im[i] = 0.0f;
    }
    et_fft(s_fft_re, s_fft_im, nfft);

    /* 在 1..nfft/2-1 号 bin 中找幅度最大者（跳过直流与奈奎斯特） */
    half = nfft >> 1;
    for (k = 1u; k < half; k++) {
        float pw = et_fft_power(k);
        if (pw > mmax) {
            mmax = pw;
            kmax = k;
        }
    }
    if (!(mmax > 0.0f)) {
        return ET_ERR_N; /* 信号无能量，无法估频 */
    }

    /* 三点抛物线插值（在对数功率上做，等价于对数幅度，仅差常数因子 2） */
    f_est = (float)kmax * fs / (float)nfft;
    if ((kmax >= 2u) && ((kmax + 1u) < half)) {
        float y0 = logf(et_fft_power(kmax - 1u) + 1e-30f);
        float y1 = logf(et_fft_power(kmax) + 1e-30f);
        float y2 = logf(et_fft_power(kmax + 1u) + 1e-30f);
        float den = y0 - 2.0f * y1 + y2;
        float delta = 0.0f;

        if (den < 0.0f) { /* 峰附近对数幅度应为上凸 */
            delta = 0.5f * (y0 - y2) / den;
            if (delta > 0.5f) {
                delta = 0.5f;
            }
            if (delta < -0.5f) {
                delta = -0.5f;
            }
        }
        f_est = ((float)kmax + delta) * fs / (float)nfft;
    }
    *f_out = f_est;
    return ET_OK;
}

/* --------------------------- 频率细化（局部最小二乘） --------------------------- */

/** 黄金分割迭代次数：区间宽度每次乘 0.618，18 次后收缩到约 1/800 */
#define ET_REFINE_ITERS 22u

/** 细化时每隔多少个采样点重算一次旋转因子（抑制单精度累积相位漂移） */
#define ET_REFINE_RESYNC 256u

/** 黄金分割比例 (sqrt(5)-1)/2 */
#define ET_REFINE_GOLD 0.6180339887f

/**
 * @brief  把单位复数旋转因子推进一步：(cr,ci) <- (cr,ci)*(wr,wi)
 *
 * @param  cr [in,out] 旋转因子实部（初值 1）
 * @param  ci [in,out] 旋转因子虚部（初值 0）
 * @param  wr [in]     步进旋转因子实部 = cos(2*pi*f/fs)
 * @param  wi [in]     步进旋转因子虚部 = sin(2*pi*f/fs)
 */
static void et_rot_step(float *cr, float *ci, float wr, float wi)
{
    float nr = (*cr) * wr - (*ci) * wi;

    *ci = (*cr) * wi + (*ci) * wr;
    *cr = nr;
}

/**
 * @brief  给定频率 f 下"去均值 + 单频正余弦 2 参数最小二乘"的残差平方和 RSS(f)
 *
 * 模型：x[i] = mean + a*sin(w*i) + b*cos(w*i) + r[i]，w = 2*pi*f/fs。
 * 第一遍累加 2x2 法方程矩阵 G = [s·s s·c; s·c c·c] 与右端 [s·x; c·x]，解出 a、b；
 * 第二遍把残差 r[i] 直接平方求和。
 *
 * 为什么走第二遍：RSS 也能写成 sum(x^2) - b^T*G^-1*b，但两项都约等于
 * n*A^2/2 = 2048 量级，相减后只剩 1e-1 量级；单精度相消会把有效位吃光
 * （误差可达 1e-2），使细化器在 1 mHz 量级完全失去分辨力。直接累加残差
 * 不存在相消问题，残差本身就是 1e-1 量级，精度反而够。
 *
 * @param  x    [in] 采样序列，长度 n
 * @param  n    [in] 采样点数
 * @param  mean [in] 序列均值（调用者已算好，用于去掉直流分量）
 * @param  fs   [in] 采样率，Hz
 * @param  f    [in] 候选频率，Hz
 *
 * @return 残差平方和；数值退化（2x2 矩阵非正定）时返回极大值，让细化器避开该点。
 */
static float et_ls_rss(const float *x, uint32_t n, float mean, float fs, float f)
{
    float w = ET_TWO_PI * f / fs;
    float wr = cosf(w);
    float wi = sinf(w);
    float cr = 1.0f;
    float ci = 0.0f;
    float ss = 0.0f;
    float cc = 0.0f;
    float sc = 0.0f;
    float bs = 0.0f;
    float bc = 0.0f;
    float s1 = 0.0f;
    float c1 = 0.0f;
    float vsum = 0.0f;
    float fn = (float)n;
    float sbar;
    float cbar;
    float det;
    float ta;
    float tb;
    float rss = 0.0f;
    uint32_t i;

    for (i = 0u; i < n; i++) {
        float v;
        float s;
        float c;

        if ((i & (ET_REFINE_RESYNC - 1u)) == 0u) {
            /* 每 ET_REFINE_RESYNC 点用 sinf/cosf 重算一次，消除旋转半径的累积漂移 */
            float ph = ET_TWO_PI * f * (float)i / fs;
            cr = cosf(ph);
            ci = sinf(ph);
        }
        s = ci; /* sin(w*i) */
        c = cr; /* cos(w*i) */
        v = x[i] - mean;
        s1 += s;
        c1 += c;
        vsum += v;
        ss += s * s;
        cc += c * c;
        sc += s * c;
        bs += v * s;
        bc += v * c;
        et_rot_step(&cr, &ci, wr, wi);
    }

    /*
     * 把 sin、cos 两个基函数对"常数项"正交化，等价于三参数（直流 + sin + cos）
     * 联合最小二乘：
     *   模型 x[i] = a*(s_i-sbar) + b*(c_i-cbar) + d + e_i
     * 只是减均值而不正交化基函数时，记录长度不是整数个周期就会有偏差
     * （实测 100 Hz、4096 点、fs=64000 为 6.4 个周期，偏差 -0.024 Hz）。
     */
    sbar = s1 / fn;
    cbar = c1 / fn;
    ss = ss - fn * sbar * sbar;
    cc = cc - fn * cbar * cbar;
    sc = sc - fn * sbar * cbar;
    bs = bs - sbar * vsum;
    bc = bc - cbar * vsum;

    det = ss * cc - sc * sc;
    if (!(det > 0.0f)) {
        return 3.0e38f; /* 退化：返回极大残差（单精度最大约 3.4e38） */
    }
    ta = (bs * cc - bc * sc) / det; /* sin 项系数 a */
    tb = (bc * ss - bs * sc) / det; /* cos 项系数 b */

    cr = 1.0f;
    ci = 0.0f;
    for (i = 0u; i < n; i++) {
        float r;

        if ((i & (ET_REFINE_RESYNC - 1u)) == 0u) {
            float ph = ET_TWO_PI * f * (float)i / fs;
            cr = cosf(ph);
            ci = sinf(ph);
        }
        r = (x[i] - mean) - (ta * (ci - sbar) + tb * (cr - cbar));
        rss += r * r;
        et_rot_step(&cr, &ci, wr, wi);
    }
    return rss;
}

/**
 * @brief  以粗估频率为初值做局部最小二乘细化（实现见 et_fit.h 的接口说明）
 *
 * @param  x        [in]  采样序列，长度 n
 * @param  n        [in]  采样点数，8..ET_MAX_N
 * @param  fs       [in]  采样率，Hz（必须是平台回填的实际采样率）
 * @param  f_coarse [in]  粗估频率，Hz，>0 且 < fs/2
 * @param  f_out    [out] 细化后的频率，Hz
 *
 * @return ET_OK(0) 成功；ET_ERR_N(1) 参数非法或搜索区间退化。
 */
uint8_t et_refine_freq(const float *x, uint32_t n, float fs, float f_coarse, float *f_out)
{
    float sum = 0.0f;
    float mean;
    float bin;
    float lo;
    float hi;
    float best;
    float lo2;
    float hi2;
    float c;
    float d;
    float fc;
    float fd;
    uint32_t i;
    uint8_t k;
    uint8_t jbest = 0u;

    if ((x == NULL) || (f_out == NULL)) {
        return ET_ERR_N;
    }
    if ((n < 8u) || (n > ET_MAX_N)) {
        return ET_ERR_N;
    }
    if (!(fs > 0.0f) || !(f_coarse > 0.0f) || !(f_coarse < 0.5f * fs)) {
        return ET_ERR_N;
    }

    for (i = 0u; i < n; i++) {
        sum += x[i];
    }
    mean = sum / (float)n;

    /* ---- 1) 在 f_coarse ± 1 个原始 bin 内 5 点粗扫，定位残差最小的一段 ---- */
    bin = fs / (float)n;
    lo = f_coarse - bin;
    hi = f_coarse + bin;
    if (!(lo > 1.0e-3f)) {
        lo = 1.0e-3f;
    }
    if (!(hi < 0.49f * fs)) {
        hi = 0.49f * fs;
    }
    if (!(hi > lo)) {
        return ET_ERR_N; /* 频率贴边，搜索区间退化 */
    }

    best = et_ls_rss(x, n, mean, fs, lo);
    for (k = 1u; k <= 4u; k++) {
        float pk = lo + (hi - lo) * (0.25f * (float)k);
        float rk = et_ls_rss(x, n, mean, fs, pk);

        if (rk < best) {
            best = rk;
            jbest = k;
        }
    }

    /* ---- 2) 以最优点为中心取半段作为黄金分割区间（贴边时向内收） ---- */
    if (jbest == 0u) {
        lo2 = lo;
        hi2 = lo + 0.5f * (hi - lo);
    } else if (jbest >= 4u) {
        lo2 = hi - 0.5f * (hi - lo);
        hi2 = hi;
    } else {
        lo2 = lo + 0.25f * (hi - lo) * (float)(jbest - 1u);
        hi2 = lo + 0.25f * (hi - lo) * (float)(jbest + 1u);
    }

    /* ---- 3) 黄金分割：每次丢掉残差较大的一侧，区间按 0.618 收缩 ---- */
    c = hi2 - ET_REFINE_GOLD * (hi2 - lo2);
    d = lo2 + ET_REFINE_GOLD * (hi2 - lo2);
    fc = et_ls_rss(x, n, mean, fs, c);
    fd = et_ls_rss(x, n, mean, fs, d);
    for (i = 0u; i < ET_REFINE_ITERS; i++) {
        if (fc < fd) {
            hi2 = d;
            d = c;
            fd = fc;
            c = hi2 - ET_REFINE_GOLD * (hi2 - lo2);
            fc = et_ls_rss(x, n, mean, fs, c);
        } else {
            lo2 = c;
            c = d;
            fc = fd;
            d = lo2 + ET_REFINE_GOLD * (hi2 - lo2);
            fd = et_ls_rss(x, n, mean, fs, d);
        }
    }

    *f_out = 0.5f * (lo2 + hi2);
    return ET_OK;
}

/**
 * @brief  记录错误码并清空结果结构体（供 et_process 内部统一出口使用）
 *
 * @param  res  [out] 结果结构体
 * @param  code [in]  错误码（ET_ERR_*）
 * @return 原样返回 code，便于写成 return et_fail(res, ET_ERR_xxx);
 */
static uint8_t et_fail(et_result_t *res, uint8_t code)
{
    memset(res, 0, sizeof(*res));
    res->status = code;
    return code;
}

/**
 * @brief  电子舌正弦拟合主入口（实现见 et_api.h 的接口说明）
 *
 * @param  in   [in]  输入信号采样序列，长度 cfg->n
 * @param  out  [in]  输出信号采样序列，长度 cfg->n
 * @param  cfg  [in]  处理配置
 * @param  res  [out] 处理结果（失败时清零，status 置错误码）
 *
 * @return ET_OK(0) 成功；ET_ERR_N(1) 参数/点数非法；ET_ERR_M(2) 阶数非法；
 *         ET_ERR_SINGULAR(3) 法方程奇异；ET_ERR_AMP0(4) 输入基波幅值为 0。
 */
uint8_t et_process(const float *in, const float *out,
                   const et_config_t *cfg, et_result_t *res)
{
    uint8_t rc;
    uint8_t mmax;
    uint8_t p_in;
    uint8_t p_out;
    float f_in;
    float f_out;

    if ((in == NULL) || (out == NULL) || (cfg == NULL) || (res == NULL)) {
        return ET_ERR_N;
    }
    memset(res, 0, sizeof(*res));

    /* ---- 1) 配置合法性检查 ---- */
    if ((cfg->m_in < 1u) || (cfg->m_in > ET_MAX_M) ||
        (cfg->m_out < 1u) || (cfg->m_out > ET_MAX_M)) {
        return et_fail(res, ET_ERR_M);
    }
    if (cfg->use_dc > 1u) {
        return et_fail(res, ET_ERR_N);
    }
    if (!(cfg->fs > 0.0f) || !(cfg->f0 >= 0.0f)) {
        return et_fail(res, ET_ERR_N);
    }
    if ((cfg->n == 0u) || (cfg->n > ET_MAX_N)) {
        return et_fail(res, ET_ERR_N);
    }
    p_in = (uint8_t)(2u * (uint32_t)cfg->m_in + ((cfg->use_dc != 0u) ? 1u : 0u));
    p_out = (uint8_t)(2u * (uint32_t)cfg->m_out + ((cfg->use_dc != 0u) ? 1u : 0u));
    if ((cfg->n < ((uint32_t)p_in + 1u)) || (cfg->n < ((uint32_t)p_out + 1u))) {
        return et_fail(res, ET_ERR_N);
    }
    mmax = (cfg->m_in > cfg->m_out) ? cfg->m_in : cfg->m_out;

    /* ---- 2) 确定拟合频率：固定 f0 或由输入信号自动估计 ---- */
    if (cfg->f0 > 0.0f) {
        if (!(cfg->f0 * (float)mmax < 0.5f * cfg->fs)) {
            return et_fail(res, ET_ERR_N); /* 最高阶谐波超过奈奎斯特频率 */
        }
        f_in = cfg->f0;
        f_out = cfg->f0;
    } else {
        if ((cfg->n & (cfg->n - 1u)) != 0u) {
            return et_fail(res, ET_ERR_N); /* 自动估频要求 n 是 2 的幂 */
        }
        rc = et_estimate_freq(in, cfg->n, cfg->fs, &f_in);
        if (rc != ET_OK) {
            return et_fail(res, rc);
        }
        /*
         * 粗估之后自动细化：FFT 三点插值有系统性偏差（ET_FFT_PAD=1 时可达
         * 1e-3 量级），±1 个原始 bin 的最小二乘细化能把它压到 1e-6 量级。
         * 细化失败（频率贴边导致搜索区间退化）时保留粗估值继续，不把整次
         * 测量判死。
         */
        {
            float f_ref = 0.0f;

            rc = et_refine_freq(in, cfg->n, cfg->fs, f_in, &f_ref);
            if (rc == ET_OK) {
                f_in = f_ref;
            }
        }
        f_out = f_in;
#if (ET_FREQ_EST_OUT_SEPARATE != 0)
        /* 预留开关：输出单独估频 */
        rc = et_estimate_freq(out, cfg->n, cfg->fs, &f_out);
        if (rc != ET_OK) {
            return et_fail(res, rc);
        }
#endif
        if (!(f_in * (float)mmax < 0.5f * cfg->fs)) {
            return et_fail(res, ET_ERR_N);
        }
    }

#if (ET_REFINE_FREQ_DIFF != 0)
    /*
     * 频率差独立化：以 f_in 为初值对输出信号再细化一次，得到 f_out。
     * 输出通道随后用 f_out 拟合——若仍用 f_in，输入输出差 1% 时增益会被
     * sinc 衰减拉到 0.59（真值 0.70）、相位差被拉到 92 度（真值 35 度）。
     * ±1 bin 的搜索范围足以覆盖电子舌通道的频差（远小于 fs/n）。
     */
    {
        float f_out_ref = 0.0f;

        rc = et_refine_freq(out, cfg->n, cfg->fs, f_in, &f_out_ref);
        if (rc == ET_OK) {
            /*
             * 拟合相位误差上界（度）= 180 * |df| * n / fs。
             * 注意它不是"整段累计漂移"——整段累计漂移是 360*|df|*n/fs；
             * 用错误频率拟合正弦时，相位误差两端各偏一半、中间过零，
             * 幅度只有累计漂移的一半，所以这里取 180 系数。
             *
             * 误差不超过 ET_FIT_PHASE_ERR_DEG 时认为两路同频：仍用 f_in 拟合
             * 输出，相位差保持共模（各通道独立的频率估计噪声不会串进相位差）；
             * 超过门限才用独立 f_out 拟合，增益/相位才不会被频差拉偏。
             */
            float phase_err_deg = 180.0f * fabsf(f_out_ref - f_in)
                                * (float)cfg->n / cfg->fs;

            f_out = (phase_err_deg > ET_FIT_PHASE_ERR_DEG) ? f_out_ref : f_in;
        }
    }
#endif

    /* ---- 3) 输入、输出分别拟合（输出默认用独立细化出的 f_out） ---- */
    rc = et_fit_signal(in, cfg->n, cfg->fs, f_in, cfg->m_in, cfg->use_dc, &res->in);
    if (rc != ET_OK) {
        return et_fail(res, rc);
    }
    rc = et_fit_signal(out, cfg->n, cfg->fs, f_out, cfg->m_out, cfg->use_dc, &res->out);
    if (rc != ET_OK) {
        return et_fail(res, rc);
    }

    /* ---- 4) 参数对比 ---- */
    rc = et_compare(&res->in, &res->out, res);
    if (rc != ET_OK) {
        return et_fail(res, rc);
    }

    res->status = ET_OK;
    return ET_OK;
}
