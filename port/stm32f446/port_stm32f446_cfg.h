/**
 * @file    port_stm32f446_cfg.h
 * @brief   电子舌算法 STM32F446 平台适配层 —— 编译期配置
 *
 * 本文件只放宏，不包含任何头文件；所有容量/电气参数集中在这里，
 * 换板子、换采样率上限、换参考电压时只改本文件，不动 port_stm32f446.c。
 *
 * 注意：PORT_TIM2_CLK_HZ 必须与 CubeMX 时钟树一致。
 *       默认按 SYSCLK=168 MHz、APB1=42 MHz、定时器倍频 x2 得到 84 MHz。
 */

#ifndef PORT_STM32F446_CFG_H
#define PORT_STM32F446_CFG_H

/* ------------------------------------------------------------------------- */
/* 采样缓冲容量                                                               */
/* ------------------------------------------------------------------------- */

/**
 * 单次采集的最大点数（两路共用）。
 * 静态内存 = 2 路 x 2 B（uint16 原始码） + 2 路 x 4 B（float 电压）
 *          = n * 12 字节；1024 点 = 12 KB，4096 点 = 48 KB。
 *
 * 契约 port/port.h 要求 PORT_MAX_SAMPLES >= 算法层 ET_MAX_N（默认 4096），
 * 因为固件主流程的粗采固定是 64 kHz / 4096 点。本宏必须不小于
 * PORT_MAX_SAMPLES，且不超过 4096（F446 的 SRAM 与算法 FFT 工作区共同限制）。
 * 精采 1024 点复用同一组缓冲，不会额外占内存。
 */
#ifndef PORT_ADC_MAX_POINTS
#define PORT_ADC_MAX_POINTS 4096u
#endif

/* ------------------------------------------------------------------------- */
/* ADC 电气参数（12 位，单端，相对 1.65 V 中心）                              */
/* ------------------------------------------------------------------------- */

/** 模拟参考电压，V。F446 通常 VDDA=VREF+=3.3 V。 */
#ifndef PORT_ADC_VREF_V
#define PORT_ADC_VREF_V 3.3f
#endif

/** 满量程码数。12 位 ADC 用 4096 表示一个满量程跨度（1 LSB = VREF/4096）。 */
#ifndef PORT_ADC_FULL_SCALE
#define PORT_ADC_FULL_SCALE 4096.0f
#endif

/** 零信号对应的中心码。单极性 ADC 测双极性信号时，前端把信号抬到 VREF/2。 */
#ifndef PORT_ADC_MID_CODE
#define PORT_ADC_MID_CODE 2048.0f
#endif

/**
 * 12 位原始码的上下端点，削顶统计（port_adc_get_clip）按这两个码判定。
 * raw == PORT_ADC_CLIP_LO_CODE 或 raw == PORT_ADC_CLIP_HI_CODE 计一个饱和点：
 * 这两个码是量程端点，出现在这里说明前端已经把波形削平，拟合结果不可信
 * （残差反而更小，看数字发现不了）。
 */
#ifndef PORT_ADC_CLIP_LO_CODE
#define PORT_ADC_CLIP_LO_CODE 0u
#endif
/**
 * 近轨削顶门限，码值：|raw - PORT_ADC_MID_CODE| >= 本值时记一个"近轨点"。
 * 默认 1900 码：raw < 148 或 raw > 3948 才算近轨，留 148 码余量，
 * 覆盖"运放已经压到电源轨附近、但 ADC 还没采到 0/4095"的饱和。
 * 改小会误报正常大幅值信号，改大则放过轻度饱和。
 */
#ifndef PORT_ADC_CLIP_LEVEL
#define PORT_ADC_CLIP_LEVEL 1900u
#endif

/**
 * 等码平台的最小偏摆，码值：只有偏离中点超过本值的平台点才计入 flat。
 * 作用是把"信号本来就只有几个码"的静默/微小信号排除在外——它们的等码
 * 平台不是削顶造成的。默认 200 码（约满量程的 4.9%）。
 */
#ifndef PORT_ADC_CLIP_FLAT_MIN
#define PORT_ADC_CLIP_FLAT_MIN 200u
#endif

/**
 * 等码平台的判定长度：连续 3 个点同码即认为波形被削平在该码上。
 * 1 个点同码可能是量化噪声，2 个点仍可能是巧合，3 个点起才算平台。
 */
#ifndef PORT_ADC_CLIP_FLAT_RUN
#define PORT_ADC_CLIP_FLAT_RUN 3u
#endif

#ifndef PORT_ADC_CLIP_HI_CODE
#define PORT_ADC_CLIP_HI_CODE 4095u
#endif

/** 每码电压，V/LSB。 */
#define PORT_ADC_LSB_V (PORT_ADC_VREF_V / PORT_ADC_FULL_SCALE)

/**
 * 输入通道（激励）的增益与零点修正。
 * 电压 = ((code - MID) * LSB) * GAIN + OFFSET
 * 前端有分压/放大时用 GAIN 折算回真实电压；运放失调用 OFFSET 扣掉。
 */
#ifndef PORT_ADC_IN_GAIN
#define PORT_ADC_IN_GAIN 1.0f
#endif
#ifndef PORT_ADC_IN_OFFSET_V
#define PORT_ADC_IN_OFFSET_V 0.0f
#endif

/** 输出通道（响应）的增益与零点修正，含义同上。 */
#ifndef PORT_ADC_OUT_GAIN
#define PORT_ADC_OUT_GAIN 1.0f
#endif
#ifndef PORT_ADC_OUT_OFFSET_V
#define PORT_ADC_OUT_OFFSET_V 0.0f
#endif

/* ------------------------------------------------------------------------- */
/* 定时器与采样率                                                             */
/* ------------------------------------------------------------------------- */

/** TIM2 计数时钟，Hz。168 MHz 主频、APB1 42 MHz 时定时器时钟为 84 MHz。 */
#ifndef PORT_TIM2_CLK_HZ
#define PORT_TIM2_CLK_HZ 84000000.0f
#endif

/** 允许的采样率下限，Hz（对应输入 100 Hz、每周期 32 点）。 */
#ifndef PORT_FS_MIN_HZ
#define PORT_FS_MIN_HZ 3200.0f
#endif

/** 允许的采样率上限，Hz（对应输入 10 kHz、每周期 32 点）。 */
#ifndef PORT_FS_MAX_HZ
#define PORT_FS_MAX_HZ 320000.0f
#endif

/** TIM2 自动重装寄存器允许范围（16 位定时器）。 */
#define PORT_TIM2_ARR_MIN 1u
#define PORT_TIM2_ARR_MAX 65535u

/** port_init 里预置的默认采样率，Hz；真正采样前仍应调用 port_adc_set_rate。 */
#ifndef PORT_ADC_DEFAULT_FS_HZ
#define PORT_ADC_DEFAULT_FS_HZ 3200.0f
#endif

/* ------------------------------------------------------------------------- */
/* 串口                                                                       */
/* ------------------------------------------------------------------------- */

/** USART2 波特率；8 数据位、1 停止位、无校验由 port_init 固定写入。 */
#ifndef PORT_UART_BAUD
#define PORT_UART_BAUD 115200u
#endif

/** 阻塞发送的超时余量，ms。实际超时 = 余量 + len*10/波特率 的传输时间。 */
#ifndef PORT_UART_TX_MARGIN_MS
#define PORT_UART_TX_MARGIN_MS 50u
#endif

/* ------------------------------------------------------------------------- */
/* 系统节拍                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * 是否由本文件定义 SysTick_Handler。
 *   0（默认）：不定义。CubeMX 生成的 stm32f4xx_it.c 已有 SysTick_Handler，
 *              请在该函数里补一行 port_systick_tick();（否则 port_millis 永远为 0）。
 *   1：本文件定义 SysTick_Handler（内部调用 HAL_IncTick + port_systick_tick），
 *      此时必须删掉 stm32f4xx_it.c 里的同名函数，否则链接报重复定义。
 */
#ifndef PORT_SYSTICK_OWNS_HANDLER
#define PORT_SYSTICK_OWNS_HANDLER 0
#endif

#endif /* PORT_STM32F446_CFG_H */
