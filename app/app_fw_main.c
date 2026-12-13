/**
 * @file    app_fw_main.c
 * @brief   电子舌固件主流程：粗采估频 -> 最小二乘细化 -> 32x 精采 -> 拟合对比 -> 上报结果帧
 *
 * 本文件是"算法层"与"平台层"之间的粘合层，只允许 include：
 *   - port/port.h   （平台契约，唯一的硬件入口）
 *   - alg/et_api.h  （算法对外入口）
 *   - 标准 C 头文件（stdint.h / stddef.h）
 * 不得出现任何厂商头文件（stm32f4xx.h、HAL、CMSIS 等），也不要 include stdio.h；
 * 换芯片时本文件一行不改，只重写 port/ 下的实现。
 *
 * 自适应采样率"三段式"（任务书要求：每周期 32 点，fs = 32*f_in）：
 *   第一段 粗采：目标 64000 Hz、4096 点，覆盖 100 Hz~10 kHz 全频段（6.4~640 点/周期），
 *          用 radix-2 FFT + 三点抛物线估出 f_in 的粗值；
 *   第二段 细化：et_refine_freq 在粗值 ±1 个 FFT bin 内做最小二乘残差最小搜索，
 *          把频率误差从 ~4e-5 压到 ~5e-6（相对值）；
 *   第三段 精采：目标 32*f_in、1024 点，得到 32 点/周期、32 个整周期的数据，
 *          再交给 et_process 做 m=3 谐波拟合与输入输出对比。
 *
 * 为什么必须用平台回填的实际采样率：
 *   定时器只能整数分频，actual_hz 一般不等于 target_hz。本工程按 F446 的
 *   168 MHz 时钟树算：APB1 = 42 MHz、定时器倍频 x2，TIM2 计数时钟 84 MHz；
 *   粗采目标 64000 Hz 时分频 1313，实得 63975.63 Hz（偏 -0.038%）。
 *   若把这点偏差当成 0、直接拿目标值当 fs，1024 点、每周期 32 点的精采
 *   累积相位就差 2*pi*32*3.8e-4 = 0.077 rad = 4.4 度，所以一律用回填值。
 *
 * 结果帧的 status 字节（偏移 3）：
 *   0        本轮成功（成功路径显式清零）；
 *   1..11    ET_FW_ERR_*，告诉主机"是哪一段失败的"。
 *   任何一段失败都会发一帧 status=错误码、其余字段全 0 的结果帧，主机因此能
 *   区分"设备挂了"（一帧都收不到，只能等超时）与"这一轮测量失败"（收到帧，
 *   status != 0）。算法层错误码 ET_ERR_* 不会直接进帧：et_process 一失败就按
 *   ET_FW_ERR_PROCESS(8) 上报，帧里的 status 只表达"主流程走到哪一步断了"。
 *
 * 削顶判据（三类点，任一类超过本次点数的 1%（n/100）就判 ET_FW_ERR_CLIP）：
 *   ① 端点码 raw==0 / raw==4095（撞到 ADC 量程）；
 *   ② 近轨点 |raw-2048| >= PORT_ADC_CLIP_LEVEL（默认 1900 码）；
 *   ③ 等码平台点（波形顶部被削平后连续停在同一码上）。
 *   只看 ① 会漏掉"前端先限幅、ADC 还没到端点"的饱和：真幅值 500 码只量到
 *   359 码时 raw 停在 1748~2348，端点判据全 0，而最小二乘拟合的 res_pp 反而
 *   更小，看上去像一次干净测量。平台没实现统计接口时自动跳过对应检查。
 *
 * 编译开关：
 *   ET_FW_LOOP = 0（默认）单次运行：跑一轮流程后返回，返回码即主流程错误码；
 *   ET_FW_LOOP = 1 循环运行：反复跑，直到某轮返回非 0 错误码才退出。
 *   用 gcc -DET_FW_LOOP=1 打开。
 */

#include <stddef.h>
#include <stdint.h>

#include "app_fw_main.h"
#include "et_api.h"
#include "port.h"

/* ------------------------------ 主流程参数 ------------------------------ */

/** 粗采采样率，Hz（覆盖 100 Hz~10 kHz：6.4~640 点/周期） */
#define ET_FW_COARSE_RATE_HZ 64000.0f

/** 粗采点数（2 的幂，ET_MAX_N 之内，自动估频要求是 2 的幂） */
#define ET_FW_COARSE_N       4096u

/** 精采点数（32 个整周期，够拟合 3 阶谐波 + 直流共 7 个参数） */
#define ET_FW_FINE_N         1024u

/** 每周期采样点数：精采采样率 = ET_FW_PERIOD_POINTS * f_in */
#define ET_FW_PERIOD_POINTS  32.0f

/** 输入/输出拟合的谐波阶数（任务书要求 m_in = m_out = 3） */
#define ET_FW_M              3u

/** 是否拟合直流项（电子舌前端有偏置，固定为 1） */
#define ET_FW_USE_DC         1u

/** 允许的激励频率范围，Hz（超出判为无效，不下发精采） */
#define ET_FW_F_MIN_HZ       100.0f
#define ET_FW_F_MAX_HZ       10000.0f

/**
 * 频段判据的相对余量：判 [99.9, 10010] Hz。
 *
 * 为什么不能卡死在 100.0：100 Hz 时粗采 4096 点只有 6.4 个周期，细化后的
 * 频率带 ~1e-4 的相对误差，实测落在 99.990~99.999878；卡死 100.0 会把
 * 合法的 100 Hz 工况判成 ET_FW_ERR_RANGE。取 0.1%（99.9 Hz）覆盖这个误差，
 * 又拦得住真正的越界（99.5 Hz 仍返回 7）。
 */
#define ET_FW_F_RANGE_TOL    0.001f

/** 单次采集的等待超时，毫秒（4096 点 @ 64 kHz 约 64 ms，留足余量） */
#define ET_FW_WAIT_MS        1000u

/** 削顶门限的分母：饱和点数 > n/ET_FW_CLIP_DIV 判本次采集不可信（即 1%） */
#define ET_FW_CLIP_DIV       100u

/* 主流程返回码 ET_FW_OK / ET_FW_ERR_1..11 定义在 app/app_fw_main.h，
   对上层（main.c、RTOS 任务、上位机协议文档）公开；本文件只实现流程。 */

/* ------------------------------ 模块状态 ------------------------------ */

/** 结果帧序号，每发一帧加 1（uint16，回绕后从 0 重新计数） */
static uint16_t s_seq = 0u;

/* ------------------------------ 内部工具 ------------------------------ */

/**
 * @brief  把结果结构体按字节清零（不依赖 string.h）
 *
 * 失败帧也要走 et_pack_frame，而 et_pack_frame 会把 res 的全部字段写进帧；
 * 失败时 res 可能是未初始化的栈内存，必须先清零，否则会把垃圾浮点数发给主机。
 *
 * @param  res [out] 待清零的结果结构体，不可为空
 */
static void et_fw_zero_result(et_result_t *res)
{
    uint8_t *p = (uint8_t *)(void *)res;
    uint32_t i;

    for (i = 0u; i < (uint32_t)sizeof(*res); i++) {
        p[i] = 0u;
    }
}

/**
 * @brief  失败上报：把错误码写进结果帧的 status 字段并尽力发出去
 *
 * 主机只靠"有没有收到帧"分不清"设备挂了"和"这一轮没测出来"，所以失败也要
 * 发一帧：字段全 0、status 是错误码。发送本身失败就不再重试，也不改错误码
 * ——本轮错误码回答的是"为什么这一轮失败"，不是"为什么没发出去"；真发不出去时
 * 主机侧表现为收不到帧，由主机自己的重试/心跳策略判设备存活。
 *
 * @param  status [in] 本轮错误码（ET_FW_ERR_*），写入帧偏移 3
 */
static void et_fw_report(uint8_t status)
{
    et_result_t res;
    uint8_t  frame[ET_FRAME_LEN];
    uint16_t frc;
    uint8_t  src;

    et_fw_zero_result(&res);
    res.status = status;

    frc = et_pack_frame(&res, s_seq, frame, (uint16_t)sizeof(frame));
    if (frc != ET_OK) {
        return; /* 打包失败连错误帧都组不出来，只能靠 run_once 的返回码报因 */
    }
    src = port_send_frame(frame, (uint16_t)sizeof(frame));
    if (src == PORT_OK) {
        s_seq++; /* 序号按"确实发出去的帧"递增，含失败帧，主机可据此发现丢帧 */
    }
}

/**
 * @brief  失败收尾：先发一帧带错误码的空结果，再返回该错误码
 *
 * @param  status [in] 本轮错误码（ET_FW_ERR_*）
 * @return 原样返回 status，供 run_once 和 main 使用
 */
static uint8_t et_fw_fail(uint8_t status)
{
    et_fw_report(status);
    return status;
}

/**
 * @brief  采集结束后检查前端是否削顶
 *
 * 判据：
 *   ① 端点码 lo/hi：任一类 > n/100（n 为单路点数，计数是两路合计，所以门限
 *      相当于两路总点数的 0.5%）。n < 100 时 n/100 截断为 0，此时门限取 1 点，
 *      否则"只要有一个饱和点也不判超标"就永远触发不了。
 *   ② 近轨点 near：> n/100。
 *   ③ 等码平台：最长平台 max_run >= 该工况周期的 10%（且 >= 3 点），同时
 *      平台总点数 flat > n/100。
 *
 * 为什么 ③ 要按周期算而不是按总点数：100 Hz、粗采 64 kHz 时每周期 640 点，
 * 干净正弦在峰顶会因量化连续出现 6~8 个同码点（约占周期 1%），而真正被
 * 前端限幅削平（限到幅值 60%）的平台约占周期 29.5%，两者差一个数量级。
 * 只按点数判会把干净的 100 Hz 判成削顶。
 *
 * 写成两次比较而不是 lo+hi，是为了在平台返回异常大计数时也不会相加溢出绕过判据。
 *
 * @param  n    [in] 本次采集的单路点数
 * @param  f_hz [in] 本次采集对应的激励频率（用于换算每周期点数），<=0 时按 3 点门限
 * @param  fs_hz[in] 本次采集的实际采样率，<=0 时按 3 点门限
 * @return ET_FW_OK 未削顶或平台不支持削顶统计；ET_FW_ERR_CLIP 削顶超限
 */
static uint8_t et_fw_check_clip(uint32_t n, float f_hz, float fs_hz)
{
#if PORT_HAS_CLIP
    uint32_t lo = 0u;
    uint32_t hi = 0u;
    uint32_t limit;

    if (port_adc_get_clip(&lo, &hi) != PORT_OK) {
        return ET_FW_OK; /* 平台没给统计就不拦截，行为与加接口之前一致 */
    }
    limit = n / ET_FW_CLIP_DIV;
    if (limit == 0u) {
        limit = 1u;
    }
    if ((lo > limit) || (hi > (limit - lo))) {
        return ET_FW_ERR_CLIP;
    }

#if PORT_HAS_CLIP_EXTRA
    {
        uint32_t near_n = 0u;
        uint32_t flat_n = 0u;
        uint32_t max_run = 0u;

        if (port_adc_get_clip_extra(&near_n, &flat_n, &max_run) == PORT_OK) {
            uint32_t run_thr = 3u; /* 至少 3 点同码才算平台 */

            /* 近轨：前端已压到满量程附近 */
            if (near_n > limit) {
                return ET_FW_ERR_CLIP;
            }
            /* 平台长度门限随工况变：周期的 10%。每周期 640 点时门限 64 点，
               每周期 32 点时门限 3 点；量化平台的长度不随周期变，真削顶的平台
               长度与周期成正比，所以这个相对门限能把两者分开。 */
            if ((f_hz > 0.0f) && (fs_hz > 0.0f)) {
                float spp = fs_hz / f_hz; /* 每周期采样点数 */

                if (spp > 30.0f) {
                    run_thr = (uint32_t)(0.10f * spp);
                }
            }
            if ((max_run >= run_thr) && (flat_n > limit)) {
                return ET_FW_ERR_CLIP;
            }
        }
    }
#endif

    return ET_FW_OK;
#else
    (void)n;      /* 平台未实现 PORT_HAS_CLIP：不查削顶 */
    (void)f_hz;
    (void)fs_hz;
    return ET_FW_OK;
#endif
}

/**
 * @brief  执行一轮完整流程（粗采 -> 估频 -> 细化 -> 精采 -> 拟合 -> 上报）
 *
 * 所有平台调用与算法调用的返回码都逐个判断，失败立即停止本轮，并且：
 *   1) 先按错误码发一帧空结果（et_fw_fail），让主机知道是哪一段失败的；
 *   2) 再把同一个错误码作为本轮返回码。
 * 不做"忽略错误继续跑"的处理。
 *
 * @return ET_FW_OK(0) 成功；其余见上方返回码定义。
 */
static uint8_t et_fw_run_once(void)
{
    const float *in = NULL;   /* 当前采集的输入通道（移植层内部缓冲，只读） */
    const float *out = NULL;  /* 当前采集的输出通道 */
    uint32_t n_coarse = 0u;   /* 粗采实际点数 */
    uint32_t n_fine = 0u;     /* 精采实际点数 */
    float fs_coarse = 0.0f;   /* 粗采实际采样率，Hz */
    float fs_fine = 0.0f;     /* 精采实际采样率，Hz */
    float f_coarse = 0.0f;    /* FFT 粗估频率，Hz */
    float f_refined = 0.0f;   /* 最小二乘细化后的频率，Hz */
    float target = 0.0f;      /* 精采目标采样率，Hz */
    et_config_t cfg;
    et_result_t res;
    uint8_t frame[ET_FRAME_LEN];
    uint8_t rc;
    uint16_t frc;

    /* ---- 1) 平台初始化 ---- */
    rc = port_init();
    if (rc != PORT_OK) {
        return et_fw_fail(ET_FW_ERR_INIT);
    }

    /* ---- 2) 粗采：目标 64000 Hz、4096 点 ---- */
    rc = port_adc_set_rate(ET_FW_COARSE_RATE_HZ, &fs_coarse);
    if (rc != PORT_OK) {
        return et_fw_fail(ET_FW_ERR_RATE);
    }
    if (!(fs_coarse > 0.0f)) {
        return et_fw_fail(ET_FW_ERR_RATE); /* 平台没回填实际采样率，相位会算错 */
    }
    rc = port_adc_start(ET_FW_COARSE_N);
    if (rc != PORT_OK) {
        return et_fw_fail(ET_FW_ERR_START);
    }
    rc = port_adc_wait(ET_FW_WAIT_MS, &in, &out, &n_coarse);
    if (rc != PORT_OK) {
        return et_fw_fail(ET_FW_ERR_WAIT);
    }
    if (n_coarse != ET_FW_COARSE_N) {
        return et_fw_fail(ET_FW_ERR_WAIT); /* 点数不符：估算器要求 2 的幂且与配置一致 */
    }
    /* ---- 3) 估频（粗）+ 最小二乘细化（精） ---- */
    rc = et_estimate_freq(in, n_coarse, fs_coarse, &f_coarse);
    if (rc != ET_OK) {
        return et_fw_fail(ET_FW_ERR_EST);
    }
    rc = et_refine_freq(in, n_coarse, fs_coarse, f_coarse, &f_refined);
    if (rc != ET_OK) {
        return et_fw_fail(ET_FW_ERR_REFINE);
    }
    /* 频段判据留 0.1% 余量：100 Hz 的细化值常落在 99.99 附近，卡死 100.0 会误杀 */
    if (!(f_refined >= ET_FW_F_MIN_HZ * (1.0f - ET_FW_F_RANGE_TOL)) ||
        !(f_refined <= ET_FW_F_MAX_HZ * (1.0f + ET_FW_F_RANGE_TOL))) {
        return et_fw_fail(ET_FW_ERR_RANGE); /* 超出设计频段，不给精采下错误采样率 */
    }

    /* 粗采也要查削顶：饱和的粗采会把 f0 估偏，后面精采与拟合全错。
       放在估频之后是因为"等码平台"判据要按每周期点数换算门限，得先知道 f。 */
    if (et_fw_check_clip(n_coarse, f_refined, fs_coarse) != ET_FW_OK) {
        return et_fw_fail(ET_FW_ERR_CLIP);
    }

    /* ---- 4) 精采：目标 32*f_in、1024 点 ---- */
    target = ET_FW_PERIOD_POINTS * f_refined;

    /* 把目标采样率钳进平台支持的范围：100 Hz 时 32*99.99 = 3199.7 低于下边界
       3200，不钳位 platform 会返回 PORT_ERR_PARAM，整轮被判成 RATE 错误。
       钳位后实际采样率由 platform 回填，拟合仍用回填值，不影响相位。 */
    if (target < PORT_FS_MIN_HZ) {
        target = PORT_FS_MIN_HZ;
    }
    if (target > PORT_FS_MAX_HZ) {
        target = PORT_FS_MAX_HZ;
    }
    rc = port_adc_set_rate(target, &fs_fine);
    if (rc != PORT_OK) {
        return et_fw_fail(ET_FW_ERR_RATE);
    }
    if (!(fs_fine > 0.0f)) {
        return et_fw_fail(ET_FW_ERR_RATE);
    }
    rc = port_adc_start(ET_FW_FINE_N);
    if (rc != PORT_OK) {
        return et_fw_fail(ET_FW_ERR_START);
    }
    rc = port_adc_wait(ET_FW_WAIT_MS, &in, &out, &n_fine);
    if (rc != PORT_OK) {
        return et_fw_fail(ET_FW_ERR_WAIT);
    }
    if (n_fine != ET_FW_FINE_N) {
        return et_fw_fail(ET_FW_ERR_WAIT);
    }
    /* 精采是唯一参与拟合的数据，饱和了就没有可信的幅值/相位/THD */
    if (et_fw_check_clip(n_fine, f_refined, fs_fine) != ET_FW_OK) {
        return et_fw_fail(ET_FW_ERR_CLIP);
    }

    /* ---- 5) 双通道拟合与对比：f0 用细化值，fs 用回填的实际值 ---- */
    cfg.fs = fs_fine;
    cfg.f0 = f_refined;
    cfg.m_in = (uint8_t)ET_FW_M;
    cfg.m_out = (uint8_t)ET_FW_M;
    cfg.use_dc = (uint8_t)ET_FW_USE_DC;
    cfg.n = n_fine;
    rc = et_process(in, out, &cfg, &res);
    if (rc != ET_OK) {
        return et_fw_fail(ET_FW_ERR_PROCESS);
    }
    res.status = ET_OK; /* 成功路径显式清状态：帧里 0 就是"这次测得准" */

    /* ---- 6) 打包 60 字节结果帧并上报 ---- */
    frc = et_pack_frame(&res, s_seq, frame, (uint16_t)sizeof(frame));
    if (frc != ET_OK) {
        return et_fw_fail(ET_FW_ERR_PACK);
    }
    rc = port_send_frame(frame, (uint16_t)sizeof(frame));
    if (rc != PORT_OK) {
        /* 这一帧根本没到主机，再补发一帧没有意义：主机侧按超时处理 */
        return ET_FW_ERR_SEND;
    }
    s_seq++;

    return ET_FW_OK;
}

/**
 * @brief  跑固件主流程（公开入口，定义见 app/app_fw_main.h）
 *
 * ET_FW_LOOP = 0：跑一轮就返回，返回码即主流程错误码（0 表示成功）；
 * ET_FW_LOOP = 1：无限循环，某一轮出错则带着错误码退出。
 *
 * 注意：失败的那一轮已经发过一帧 status=错误码 的结果帧，返回码与它是同一个值。
 *
 * @return 主流程错误码（0 成功）
 */
int et_fw_run(void)
{
    uint8_t rc;

#if (ET_FW_LOOP != 0)
    for (;;) {
        rc = et_fw_run_once();
        if (rc != ET_FW_OK) {
            return (int)rc;
        }
    }
#else
    rc = et_fw_run_once();
    return (int)rc;
#endif
}

#ifndef ET_FW_NO_MAIN
/**
 * @brief  独立运行入口（裸机 / PC 仿真）
 *
 * 与 CubeMX 或 Keil 工程链接时用 -DET_FW_NO_MAIN 关掉它，改由工程的 main
 * 调用 et_fw_run()；这样不会出现两个 main 符号。
 */
int main(void)
{
    return et_fw_run();
}
#endif /* ET_FW_NO_MAIN */
