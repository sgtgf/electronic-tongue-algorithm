/**
 * @file    et_config.h
 * @brief   电子舌正弦拟合算法 —— 编译期配置（纯宏定义，不依赖任何头文件）
 *
 * 说明：所有容量宏都带 #ifndef 保护，可在编译命令中用 -DET_MAX_N=1024 等形式覆盖。
 */

#ifndef ET_CONFIG_H
#define ET_CONFIG_H

/* ------------------------------ 容量配置 ------------------------------ */

/**
 * 单次处理允许的最大采样点数 n。
 * 自动估频（cfg.f0 == 0）时 n 必须是 2 的幂，且 n <= ET_MAX_N；
 * 本宏同时决定自动估频 FFT 静态工作区大小（见 ET_MAX_FFT）。
 */
#ifndef ET_MAX_N
#define ET_MAX_N 4096u
#endif

/**
 * 单通道允许的最大谐波阶数 m（不含直流）。
 * 参数个数 p = 2*m + (use_dc ? 1 : 0)，p 的最大值为 ET_MAX_P。
 */
#ifndef ET_MAX_M
#define ET_MAX_M 8u
#endif

/** 法方程系数矩阵的最大阶数（等于最大参数个数 p） */
#define ET_MAX_P (2u * ET_MAX_M + 1u)

/**
 * 自动估频时 FFT 的补零倍数：FFT 点数 nfft = ET_FFT_PAD * n（两者均为 2 的幂）。
 * 补零相当于把信号频谱（DTFT）采样得更密，可显著减小三点抛物线插值的系统偏差：
 *   ET_FFT_PAD = 1 时偏差约 0.14 个 bin；= 4 时约 0.001 个原始 bin（实测）。
 * 要求取 2 的幂（1/2/4/8...）。MCU RAM 紧张时可改为 1 或 2。
 */
#ifndef ET_FFT_PAD
#define ET_FFT_PAD 4u
#endif

/** 自动估频允许的最大 FFT 点数，决定 FFT 静态工作区大小（2 * ET_MAX_FFT * 4 字节） */
#define ET_MAX_FFT (ET_FFT_PAD * ET_MAX_N)

/**
 * 输出信号是否单独估计频率：
 *   0 = 输出沿用输入估出的频率（默认）
 *   1 = 输出也做一次 FFT 自动估频（预留开关；ET_REFINE_FREQ_DIFF=1 时输出频率
 *       还会被后面 ±1 bin 的局部细化覆盖，本开关不再单独起作用）
 */
#ifndef ET_FREQ_EST_OUT_SEPARATE
#define ET_FREQ_EST_OUT_SEPARATE 0
#endif

/**
 * 输出频率差是否独立细化：
 *   1 = （默认）以 f_in 为初值对输出信号再做一次 ±1 bin 的局部最小二乘细化，
 *       得到独立的 f_out，freq_diff_hz = f_out - f_in 才有物理意义；
 *       输出通道随后用 f_out 拟合，增益/相位不会被输入输出频率失配拉偏
 *       （实测输入 1000 Hz、输出 1010 Hz 时，若沿用 f_in 拟合，增益会从
 *       0.70 掉到 0.59、相位差会从 35 度偏到 92 度）；
 *   0 = 旧行为：输出沿用 f_in 拟合，freq_diff_hz 恒为 0。
 * 开关只改 et_process 的行为，不改变接口与结果帧格式。
 */
#ifndef ET_REFINE_FREQ_DIFF
#define ET_REFINE_FREQ_DIFF 1
#endif

/**
 * 判定"输入输出是否同频"的拟合相位误差上界（度）：180 * |df| * n / fs。
 *
 * 量名与公式要对上：一段记录上两路信号的相位差随时间是线性增长的，整段
 * 累计的相位漂移是 360 * |df| * n / fs（2*pi*df*T）；而"用错误的频率去拟合
 * 一段正弦"产生的相位误差是两端各偏一半、中间过零，幅度只有累计漂移的一半，
 * 即 180 * |df| * n / fs。本门限管的是后者——拟合相位误差，不是累计漂移。
 *
 * 用法：输出独立细化出的频差算出的拟合相位误差不超过该门限时，按同频共模
 * 处理（输出仍用 f_in 拟合，频率差报 0）；超过门限才认为频差真实存在，
 * 用独立 f_out 拟合输出。
 *
 * 取 3 度：20 dB SNR 下频率估计噪声引起的相位误差实测最大 1.2 度，3 度留足
 * 余量；门限对应的真实频差极小（记录 100 ms 时约 0.17 Hz），低于它的频差
 * 即使忽略，相位差误差也不超过 3 度、增益的 sinc 衰减小于 2e-4，而按独立
 * 频率拟合反而会把频率估计噪声引进相位差。
 */
#ifndef ET_FIT_PHASE_ERR_DEG
#define ET_FIT_PHASE_ERR_DEG 3.0f
#endif

/* --------------------------- 数学常数（单精度） --------------------------- */

#define ET_PI       3.14159265358979f   /* 圆周率 */
#define ET_TWO_PI   6.28318530717959f   /* 2*pi */
#define ET_RAD2DEG  57.29577951308232f  /* 弧度转度 */

/* ------------------------------ 结果帧参数 ------------------------------ */

#define ET_FRAME_LEN 60u  /* 结果帧总长度，字节 */
#define ET_FRAME_VER 1u   /* 结果帧协议版本号 */

#endif /* ET_CONFIG_H */
