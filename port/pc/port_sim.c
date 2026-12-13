/**
 * @file    port_sim.c
 * @brief   port.h 的 PC 仿真实现：合成双通道正弦 + 定时器整数分频模拟 + 结果帧解析
 *
 * 用途：让 app/app_fw_main.c（固件主流程）在 PC 上端到端跑通，不接任何硬件。
 *   - 合成信号：可配置频率、幅值、直流、2/3 次谐波、增益、相移、白噪声；
 *   - 定时器模拟：实际采样率 = 定时器时钟 / round(时钟/目标)，分频系数取整，
 *     所以 actual_hz 一般不等于 target_hz，正好验证主流程有没有正确使用回填值；
 *   - 结果帧解析：把 port_send_frame 收到的 60 字节帧按 et_frame.h 的格式解开，
 *     独立重算 CRC16 校验，并与合成真值比对，打印误差与 PASS/FAIL。
 *
 * 注意：本文件属于移植层（port/），允许使用 stdio.h 等标准库；
 *       算法层 alg/ 不允许。帧字段偏移在本文件里另行硬编码，是为了做
 *       "独立解码器"的交叉验证：若 et_frame.h 改了格式，这里的 CRC/字段会立刻对不上。
 *
 * 场景切换：环境变量 ET_SIM_CASE = 0/1/2/3，默认 0（3 是 100 Hz 下边界场景）。
 * 削顶注入：环境变量 ET_SIM_CLIP = 前端限幅码数（0=不限幅）。设为 300 时，
 * 合成波形被钳在 ±300 码（真幅值 500 码只量到 359 码的等效情形），
 * port_adc_get_clip()/port_adc_get_clip_extra() 会如实报出近轨点与平台点，
 * 用于端到端验证 app_fw_main.c 的 ET_FW_ERR_CLIP 判据。
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "port.h"

/* ------------------------------ 仿真参数 ------------------------------ */

#define SIM_PI           3.14159265358979323846

/**
 * 模拟的定时器计数时钟，Hz。
 * 口径与 port/stm32f446 一致：F446 跑 168 MHz 时钟树时 APB1 = 42 MHz、
 * 定时器倍频 x2，TIM2 计数时钟就是 84 MHz。写成 90 MHz 会让 PC 端的
 * "实际采样率"数字和上板结果对不上（主流程用的是回填值，两边都能跑通，
 * 但口径不一致会掩盖移植错误）。
 */
#define SIM_TIMER_CLK_HZ 84000000.0f

/** 16 位定时器的最大分频系数 */
#define SIM_MAX_DIV      65536u

/** 结果帧长度，字节（与 et_config.h 的 ET_FRAME_LEN 一致） */
#define SIM_FRAME_LEN    60u

/** 12 位 ADC 的每码电压，V/LSB（与 port_stm32f446_cfg.h 的 3.3 V / 4096 一致） */
#define SIM_LSB_V        (3.3f / 4096.0f)

/** 近轨判据门限，码（与 PORT_ADC_CLIP_LEVEL 默认值一致） */
#define SIM_CLIP_LEVEL   1900.0f

/* ------------------------------ 场景定义 ------------------------------ */

/**
 * @brief 一个合成场景：电子舌"某种液体"的输入激励与输出响应
 */
typedef struct {
    float f_hz;      /**< 激励频率，Hz */
    float a1;        /**< 基波幅值 */
    float dc;        /**< 直流偏置 */
    float h2;        /**< 2 次谐波幅值 */
    float h3;        /**< 3 次谐波幅值 */
    float gain;      /**< 输出/输入增益 */
    float dphi_deg;  /**< 输出相对输入的基波相移，度 */
    float noise;     /**< 白噪声标准差（相对基波幅值的比例） */
    float tol_freq;  /**< 频率相对误差容差（该工况下可达精度的 2~4 倍） */
    float tol_amp;   /**< 幅值/增益相对误差容差（约 2~3 倍噪声理论标准差） */
    float tol_phs;   /**< 相位差绝对误差容差，度 */
    uint8_t expect_status; /**< 期望的结果帧 status（0=成功；非 0=预期在该段失败） */
    const char *name;/**< 场景说明 */
} sim_case_t;

/**
 * 内置场景表（默认场景对应 README 的 1 kHz 用例）
 *
 * 容差怎么定的：
 *   - 1 kHz / 5 kHz：粗采覆盖 64 / 320 个周期，谐波基函数近似正交，
 *     细化后频率误差 ~1e-6，故容差取判据值 1e-5；
 *     幅值 1σ ≈ 噪声 / sqrt(N/2)：1% 噪声、N=1024 时 4.4e-4，容差取 1e-3（约 2.3σ）。
 *   - 200 Hz：粗采只覆盖 12.8 个周期，2 次谐波与基波基函数不再正交，
 *     2 参数最小二乘代价函数被拉偏，细化后约 3e-5；2% 噪声下幅值 1σ ≈ 8.8e-4，
 *     故容差取 1e-4 / 3e-3，比 1 kHz 场景宽，但仍在"相位影响 < 0.5 度"之内。
 */
static const sim_case_t s_cases[] = {
    { 1000.0f, 1.0f, 0.100f, 0.000f, 0.020f, 0.800f,  30.0f, 0.01f, 1.0e-5f, 1.0e-3f, 5.0e-2f, 0u,
      "1 kHz, gain 0.8, +30 deg, 1% noise, 3rd 2%" },
    { 5000.0f, 1.0f, 0.000f, 0.030f, 0.010f, 1.250f, -45.0f, 0.005f, 1.0e-5f, 1.0e-3f, 5.0e-2f, 0u,
      "5 kHz, gain 1.25, -45 deg, 0.5% noise, 2nd 3%" },
    { 200.0f, 1.0f, 0.050f, 0.020f, 0.000f, 0.500f,  90.0f, 0.02f, 1.0e-4f, 3.0e-3f, 1.0e-1f, 0u,
      "200 Hz, gain 0.5, +90 deg, 2% noise, 2nd 2%" },
    /* 100 Hz 是设计下边界：粗采 4096 点只有 6.4 个周期、细化误差 ~1e-4，
       精确到 1e-5 做不到，容差按"边界工况"放宽到 5e-4（0.05 Hz）。 */
    { 100.0f, 1.0f, 0.050f, 0.020f, 0.000f, 0.600f, -60.0f, 0.01f, 5.0e-4f, 5.0e-3f, 2.0e-1f, 0u,
      "100 Hz (lower bound), gain 0.6, -60 deg, 1% noise, 2nd 2%" },
    /* 99.5 Hz 在设计频段之外：判据留 0.1% 余量后仍应判 ET_FW_ERR_RANGE(7)，
       这一条用来证明"放宽边界"没有把边界外的频率也放进来。
       容差字段在本场景不参与判据（预期就是错误帧）。 */
    { 99.5f, 1.0f, 0.050f, 0.020f, 0.000f, 0.600f, -60.0f, 0.01f, 5.0e-4f, 5.0e-3f, 2.0e-1f, 7u,
      "99.5 Hz (out of band), expect ET_FW_ERR_RANGE(7)" },
    /* 10 kHz 是设计上边界：精采目标 320 kHz，分频 263 -> 319391.6 Hz（-0.19%），
       主流程必须用回填值；容差按 1 kHz 场景同一口径。 */
    { 10000.0f, 1.0f, 0.000f, 0.000f, 0.020f, 0.800f,  45.0f, 0.01f, 1.0e-5f, 1.0e-3f, 5.0e-2f, 0u,
      "10 kHz (upper bound), gain 0.8, +45 deg, 1% noise, 3rd 2%" },
};

/* ------------------------------ 削顶注入 ------------------------------ */

/* 前端限幅码数（0 = 不限幅），由 ET_SIM_CLIP 读入。 */
static float s_clip_codes = 0.0f;
static uint32_t s_clip_near;  /* |code| >= SIM_CLIP_LEVEL 的点数（两路合计） */
static uint32_t s_clip_flat;  /* 被钳住（平台）的点数（两路合计） */
static uint32_t s_clip_run;   /* 最长一段平台的点数 */

/* ------------------------------ 模块状态 ------------------------------ */

static float s_in[PORT_MAX_SAMPLES];  /**< 输入通道采样缓冲（只读借给主流程） */
static float s_out[PORT_MAX_SAMPLES]; /**< 输出通道采样缓冲 */
static uint32_t s_n = 0u;             /**< 本次采集点数 */
static float s_actual_hz = 0.0f;      /**< 最近一次设定的实际采样率 */
static uint8_t s_armed = 0u;          /**< 1：已 start，数据可取；0：空闲 */
static uint8_t s_inited = 0u;         /**< 1：已完成一次性初始化 */
static uint32_t s_rng = 0x12345678u;  /**< 噪声随机种子（固定，结果可复现） */
static clock_t s_t0 = 0;              /**< 毫秒计时起点 */
static const sim_case_t *s_case = NULL; /**< 当前场景 */

/* ------------------------------ 内部工具 ------------------------------ */

/**
 * @brief  xorshift32 伪随机数发生器
 *
 * @return [0,1) 区间的单精度随机数
 */
static float sim_rand_uniform(void)
{
    uint32_t x = s_rng;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_rng = x;
    return (float)(x >> 8) * (1.0f / 16777216.0f);
}

/**
 * @brief  标准正态随机数（Box-Muller）
 *
 * @return 均值 0、标准差 1 的单精度随机数
 */
static float sim_rand_gauss(void)
{
    float u1 = sim_rand_uniform();
    float u2 = sim_rand_uniform();

    if (u1 < 1.0e-7f) {
        u1 = 1.0e-7f;
    }
    return sqrtf(-2.0f * logf(u1)) * cosf(6.28318530717959f * u2);
}

/**
 * @brief  按场景真值合成一路信号（真值用 double 计算，落盘为 float）
 *
 * 输入：x(t) = dc + A1*sin(wt) + A2*sin(2wt) + A3*sin(3wt) + 噪声；
 * 输出：y(t) = gain*[dc + A1*sin(wt+phi) + A2*sin(2wt+2phi) + A3*sin(3wt+3phi)] + 噪声。
 *
 * @param  dst    [out] 目标缓冲
 * @param  n      [in]  点数
 * @param  fs     [in]  实际采样率，Hz
 * @param  is_out [in]  0：输入通道；1：输出通道
 */
static void sim_fill(float *dst, uint32_t n, float fs, int is_out)
{
    const sim_case_t *cs = s_case;
    double w = 2.0 * SIM_PI * (double)cs->f_hz;
    double phi = SIM_PI * (double)cs->dphi_deg / 180.0;
    double amp = (is_out != 0) ? (double)cs->gain : 1.0;
    double dph = (is_out != 0) ? phi : 0.0;
    double sig = (is_out != 0) ? ((double)cs->noise * (double)cs->a1 * (double)cs->gain)
                               : ((double)cs->noise * (double)cs->a1);
    uint32_t i;
    uint32_t run = 0u;   /* 当前连续被钳住的点数 */

    for (i = 0u; i < n; i++) {
        double t = (double)i / (double)fs;
        double v = (double)cs->dc
                 + (double)cs->a1 * sin(w * t + dph)
                 + (double)cs->h2 * sin(2.0 * w * t + 2.0 * dph)
                 + (double)cs->h3 * sin(3.0 * w * t + 3.0 * dph);

        v = amp * v + sig * (double)sim_rand_gauss();

        /* 削顶注入：把电压折算成 12 位码，超过限幅值的部分钳住，
           并如实统计近轨点与平台点（模拟前端先于 ADC 到达量程极限）。 */
        if (s_clip_codes > 0.0f) {
            double code = v / (double)SIM_LSB_V;

            if (code > (double)s_clip_codes) {
                code = (double)s_clip_codes;
                s_clip_flat++;
                run++;
            } else if (code < -(double)s_clip_codes) {
                code = -(double)s_clip_codes;
                s_clip_flat++;
                run++;
            } else {
                run = 0u;   /* 连续平台中断 */
            }
            if (run > s_clip_run) {
                s_clip_run = run;
            }
            if (fabs(code) >= (double)SIM_CLIP_LEVEL) {
                s_clip_near++;
            }
            v = code * (double)SIM_LSB_V;
        }
        dst[i] = (float)v;
    }
}

/**
 * @brief  CRC16/MODBUS（与 et_frame.c 独立实现，用于交叉校验）
 *
 * @param  p   [in] 数据首地址
 * @param  len [in] 字节数
 *
 * @return 16 位校验值
 */
static uint16_t sim_crc16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t b;

    for (i = 0u; i < len; i++) {
        crc = (uint16_t)(crc ^ (uint16_t)p[i]);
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
 * @brief  从帧缓冲按小端序取一个 float32 字段
 *
 * @param  p   [in] 帧首地址
 * @param  off [in] 字段偏移
 *
 * @return 该字段的浮点值
 */
static float sim_get_f32(const uint8_t *p, uint16_t off)
{
    uint32_t u = (uint32_t)p[off]
               | ((uint32_t)p[off + 1u] << 8)
               | ((uint32_t)p[off + 2u] << 16)
               | ((uint32_t)p[off + 3u] << 24);
    float f;

    memcpy(&f, &u, sizeof(f));
    return f;
}

/**
 * @brief  打印一行"误差 vs 容差"的判定
 *
 * @param  name [in] 指标名
 * @param  err  [in] 误差（相对或绝对，由调用者决定）
 * @param  tol  [in] 容差
 * @param  unit [in] 误差单位说明
 */
static void sim_check(const char *name, double err, double tol, const char *unit)
{
    printf("[check ] %-22s err=%11.4e %-6s tol=%.1e  %s\n",
           name, err, unit, tol, (err <= tol) ? "PASS" : "FAIL");
}

/* ------------------------------ port.h 实现 ------------------------------ */

/**
 * @brief  仿真平台初始化：选场景、清状态、起计时（幂等）
 *
 * @return PORT_OK
 */
uint8_t port_init(void)
{
    if (s_inited == 0u) {
        const char *env = getenv("ET_SIM_CASE");
        long idx = 0;

        if (env != NULL) {
            idx = strtol(env, NULL, 10);
        }
        if ((idx < 0) || (idx >= (long)(sizeof(s_cases) / sizeof(s_cases[0])))) {
            idx = 0;
        }
        s_case = &s_cases[idx];
        {
            const char *clip_env = getenv("ET_SIM_CLIP");

            s_clip_codes = (clip_env != NULL) ? (float)strtod(clip_env, NULL) : 0.0f;
            if (!(s_clip_codes > 0.0f)) {
                s_clip_codes = 0.0f;   /* 挡住负数、0、NaN */
            }
        }
        s_t0 = clock();
        s_inited = 1u;

        printf("== et_fw PC simulation (port/pc/port_sim.c) ==\n");
        printf("timer clock : %.0f Hz (integer divider model)\n", (double)SIM_TIMER_CLK_HZ);
        printf("scenario #%ld : %s\n", idx, s_case->name);
        printf("truth       : f=%.3f Hz A1=%.3f dc=%.3f h2=%.3f h3=%.3f gain=%.3f dphi=%+.2f deg noise=%.2f%%\n",
               (double)s_case->f_hz, (double)s_case->a1, (double)s_case->dc,
               (double)s_case->h2, (double)s_case->h3, (double)s_case->gain,
               (double)s_case->dphi_deg, 100.0 * (double)s_case->noise);
        printf("hint        : set ET_SIM_CASE=0..5 to switch scenario, ET_SIM_CLIP=<codes> to inject clipping\n");
    }
    s_armed = 0u;
    return PORT_OK;
}

/**
 * @brief  设定采样率：按 16 位定时器整数分频模拟实际值
 *
 * actual = 定时器时钟 / round(定时器时钟 / target)，分频系数取整后实际值必然
 * 与目标值有偏差（例如目标 64000 Hz 实得 63975.63 Hz），主流程必须用回填值。
 *
 * @param  target_hz [in]  目标采样率，Hz
 * @param  actual_hz [out] 实际采样率，Hz
 *
 * @return PORT_OK / PORT_ERR_PARAM / PORT_ERR_BUSY
 */
uint8_t port_adc_set_rate(float target_hz, float *actual_hz)
{
    uint32_t div;

    if (actual_hz == NULL) {
        return PORT_ERR_PARAM;
    }
    if (!(target_hz > 0.0f)) {
        return PORT_ERR_PARAM;
    }
    if (s_armed != 0u) {
        return PORT_ERR_BUSY; /* 上一次采集还没被 wait 取走 */
    }

    div = (uint32_t)(SIM_TIMER_CLK_HZ / target_hz + 0.5f);
    if (div < 1u) {
        div = 1u;
    }
    if (div > SIM_MAX_DIV) {
        return PORT_ERR_PARAM; /* 超出 16 位定时器能力 */
    }
    s_actual_hz = SIM_TIMER_CLK_HZ / (float)div;
    *actual_hz = s_actual_hz;

    printf("[rate  ] target %9.2f Hz -> divider %5u -> actual %9.2f Hz (diff %+7.2f Hz)\n",
           (double)target_hz, (unsigned)div, (double)s_actual_hz,
           (double)(s_actual_hz - target_hz));
    return PORT_OK;
}

/**
 * @brief  启动一次采集：按当前实际采样率合成双通道数据
 *
 * @param  n [in] 采样点数，1..PORT_MAX_SAMPLES
 *
 * @return PORT_OK / PORT_ERR_PARAM / PORT_ERR_BUSY
 */
uint8_t port_adc_start(uint32_t n)
{
    if ((n == 0u) || (n > PORT_MAX_SAMPLES)) {
        return PORT_ERR_PARAM;
    }
    if (s_armed != 0u) {
        return PORT_ERR_BUSY;
    }
    if (!(s_actual_hz > 0.0f)) {
        return PORT_ERR_PARAM; /* 还没设过采样率 */
    }

    s_n = n;
    s_clip_near = 0u;
    s_clip_flat = 0u;
    s_clip_run  = 0u;
    sim_fill(s_in, n, s_actual_hz, 0);
    sim_fill(s_out, n, s_actual_hz, 1);
    s_armed = 1u;

    printf("[acq   ] n=%u  fs=%.2f Hz  span=%.2f ms\n",
           (unsigned)n, (double)s_actual_hz,
           1000.0 * (double)n / (double)s_actual_hz);
    return PORT_OK;
}

/**
 * @brief  取走采集结果（仿真里数据已就绪，不真正等待）
 *
 * @param  timeout_ms [in]  超时，毫秒；0 表示不等待，直接返回 PORT_ERR_TIMEOUT
 * @param  in         [out] 输入通道缓冲（内部静态缓冲，只读）
 * @param  out        [out] 输出通道缓冲
 * @param  n          [out] 实际点数
 *
 * @return PORT_OK / PORT_ERR_PARAM / PORT_ERR_BUSY / PORT_ERR_TIMEOUT
 */
uint8_t port_adc_wait(uint32_t timeout_ms, const float **in, const float **out, uint32_t *n)
{
    if ((in == NULL) || (out == NULL) || (n == NULL)) {
        return PORT_ERR_PARAM;
    }
    if (timeout_ms == 0u) {
        return PORT_ERR_TIMEOUT; /* 不等待语义：仿真里没有"立刻可用"以外的情形 */
    }
    if (s_armed == 0u) {
        return PORT_ERR_BUSY; /* 还没 start */
    }

    *in = s_in;
    *out = s_out;
    *n = s_n;
    s_armed = 0u;
    return PORT_OK;
}

/**
 * @brief  "发送"结果帧：解析字段、独立校验 CRC，并与场景真值比对
 *
 * @param  buf [in] 帧数据
 * @param  len [in] 字节数，必须是 60
 *
 * @return PORT_OK 帧格式与 CRC 都正确；PORT_ERR_PARAM / PORT_ERR_IO
 */
uint8_t port_send_frame(const uint8_t *buf, uint16_t len)
{
    float in_amp;
    float in_freq;
    float in_phase;
    float in_thd;
    float in_res;
    float out_amp;
    float out_freq;
    float out_phase;
    float out_thd;
    float out_res;
    float gain;
    float phase_diff;
    float freq_diff;
    uint16_t crc_rx;
    uint16_t crc_calc;
    int ok = 1;

    if (buf == NULL) {
        return PORT_ERR_PARAM;
    }
    if (len != SIM_FRAME_LEN) {
        return PORT_ERR_PARAM;
    }

    in_amp = sim_get_f32(buf, 6u);
    in_freq = sim_get_f32(buf, 10u);
    in_phase = sim_get_f32(buf, 14u);
    in_thd = sim_get_f32(buf, 18u);
    in_res = sim_get_f32(buf, 22u);
    out_amp = sim_get_f32(buf, 26u);
    out_freq = sim_get_f32(buf, 30u);
    out_phase = sim_get_f32(buf, 34u);
    out_thd = sim_get_f32(buf, 38u);
    out_res = sim_get_f32(buf, 42u);
    gain = sim_get_f32(buf, 46u);
    phase_diff = sim_get_f32(buf, 50u);
    freq_diff = sim_get_f32(buf, 54u);
    crc_rx = (uint16_t)((uint16_t)buf[58] | ((uint16_t)buf[59] << 8));
    crc_calc = sim_crc16(buf, (uint16_t)(SIM_FRAME_LEN - 2u));

    printf("[frame ] %u bytes  hdr=%02X %02X  ver=%u  status=%u  seq=%u  crc=0x%04X (%s)\n",
           (unsigned)len, (unsigned)buf[0], (unsigned)buf[1], (unsigned)buf[2],
           (unsigned)buf[3], (unsigned)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8)),
           (unsigned)crc_rx, (crc_rx == crc_calc) ? "PASS" : "FAIL");
    printf("        in : amp=%.6f freq=%.6f phase=%+.4f deg thd=%.6f res_pp=%.6f\n",
           (double)in_amp, (double)in_freq, (double)in_phase, (double)in_thd, (double)in_res);
    printf("        out: amp=%.6f freq=%.6f phase=%+.4f deg thd=%.6f res_pp=%.6f\n",
           (double)out_amp, (double)out_freq, (double)out_phase, (double)out_thd, (double)out_res);
    printf("        cmp: gain=%.6f phase_diff=%+.4f deg freq_diff=%.6f Hz\n",
           (double)gain, (double)phase_diff, (double)freq_diff);

    if ((buf[0] != 0xAAu) || (buf[1] != 0x55u) || (buf[2] != 1u) || (crc_rx != crc_calc)) {
        ok = 0;
    }
    /* 帧头/CRC 之外还要核对 status：成功场景必须是 0，越界场景必须是对应错误码
       （错误帧里各字段按约定全 0，不能再拿去和真值比）。 */
    {
        /* ET_SIM_CLIP 注入时，本轮必须被判成 ET_FW_ERR_CLIP(11) */
        uint8_t expect = (s_clip_codes > 0.0f) ? 11u : s_case->expect_status;

        if (buf[3] != expect) {
            ok = 0;
        }
        if (buf[3] != 0u) {
            printf("[result] error frame status=%u (expect %u), accuracy checks skipped\n",
                   (unsigned)buf[3], (unsigned)expect);
            return (ok != 0) ? PORT_OK : PORT_ERR_IO;
        }
    }

    /* 与合成真值比对（频率/幅值/增益用相对误差，相位用绝对误差） */
    {
        double er_f = fabs((double)in_freq - (double)s_case->f_hz) / (double)s_case->f_hz;
        double er_a = fabs((double)in_amp - (double)s_case->a1) / (double)s_case->a1;
        double er_g = fabs((double)gain - (double)s_case->gain) / (double)s_case->gain;
        double er_p = fabs((double)phase_diff - (double)s_case->dphi_deg);
        int pass = 0;

        sim_check("freq relative", er_f, (double)s_case->tol_freq, "rel");
        if (er_f <= (double)s_case->tol_freq) { pass++; }
        sim_check("in.amp relative", er_a, (double)s_case->tol_amp, "rel");
        if (er_a <= (double)s_case->tol_amp) { pass++; }
        sim_check("gain relative", er_g, (double)s_case->tol_amp, "rel");
        if (er_g <= (double)s_case->tol_amp) { pass++; }
        sim_check("phase_diff absolute", er_p, (double)s_case->tol_phs, "deg");
        if (er_p <= (double)s_case->tol_phs) { pass++; }
        printf("[result] %d/4 accuracy checks PASS%s\n", pass,
               (ok != 0) ? "" : "  (frame format/CRC check FAILED)");
    }

    return (ok != 0) ? PORT_OK : PORT_ERR_IO;
}

/**
 * @brief  读取消顶点数：PC 仿真没有真正的 ADC 端点码，端点计数恒为 0/0
 *
 * 仿真层的信号由 sim_fill 直接按 float 合成，不经过 12 位量化，因此永远不会
 * 出现 raw==0 / raw==4095。非 0/4095 的削顶（前端限幅）由
 * port_adc_get_clip_extra() 报近轨点与平台点，见 ET_SIM_CLIP。
 *
 * @param  lo [out] raw==0 的点数，恒 0
 * @param  hi [out] raw==4095 的点数，恒 0
 *
 * @return PORT_OK / PORT_ERR_PARAM
 */
uint8_t port_adc_get_clip(uint32_t *lo, uint32_t *hi)
{
    if ((lo == NULL) || (hi == NULL)) {
        return PORT_ERR_PARAM;
    }
    *lo = 0u;
    *hi = 0u;
    return PORT_OK;
}

/**
 * @brief  读取近轨点数与等码平台点数（ET_SIM_CLIP 注入的削顶）
 *
 * 口径与 port/port.h 的 port_adc_get_clip_extra 一致：统计的是最近一次
 * port_adc_start 合成的数据，两路合计。ET_SIM_CLIP=0 时两个计数都是 0。
 *
 * @param  near    [out] |code| >= 1900 的点数
 * @param  flat    [out] 被限幅钳住的点数（波形平台）
 * @param  max_run [out] 最长一段连续平台的点数
 *
 * @return PORT_OK / PORT_ERR_PARAM
 */
uint8_t port_adc_get_clip_extra(uint32_t *near, uint32_t *flat, uint32_t *max_run)
{
    if ((near == NULL) || (flat == NULL) || (max_run == NULL)) {
        return PORT_ERR_PARAM;
    }
    *near    = s_clip_near;
    *flat    = s_clip_flat;
    *max_run = s_clip_run;
    return PORT_OK;
}

/**
 * @brief  毫秒计时（自 port_init 起）
 *
 * @return 毫秒计数
 */
uint32_t port_millis(void)
{
    return (uint32_t)(((clock() - s_t0) * 1000) / CLOCKS_PER_SEC);
}
