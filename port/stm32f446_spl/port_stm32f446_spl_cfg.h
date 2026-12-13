/**
 * @file    port_stm32f446_spl_cfg.h
 * @brief   电子舌 STM32F446 平台适配层（SPL 版）—— 编译期配置
 *
 * 本文件只放宏，不包含任何头文件；所有容量、电气参数、引脚映射与外设选择
 * 集中在这里。换板子、换采样率上限、换参考电压时只改本文件，不动
 * port_stm32f446_spl.c。
 *
 * 注意：
 *   1) PORT_TIM2_CLK_HZ 必须与工程的时钟树一致。默认按 SYSCLK=168 MHz、
 *      APB1=42 MHz、定时器倍频 x2 得到 84 MHz。
 *   2) 本文件里的 GPIO/DMA/ADC 宏引用的是 SPL 与 CMSIS 的符号（GPIO_Pin_0、
 *      DMA2_Stream0、ADC_Channel_0 等）。宏只在“使用处”展开，所以本文件可以
 *      在包含 stm32f4xx.h 之前被包含，不会报未定义。
 */

#ifndef PORT_STM32F446_SPL_CFG_H
#define PORT_STM32F446_SPL_CFG_H

/* ------------------------------------------------------------------------- */
/* 采样缓冲容量                                                               */
/* ------------------------------------------------------------------------- */

/**
 * 单次采集的最大点数（两路共用）。
 * 静态内存 = 2 路 x 2 B（uint16 原始码） + 2 路 x 4 B（float 电压）
 *          = n * 12 字节；4096 点 = 48 KiB。
 *
 * 契约 port/port.h 要求 PORT_MAX_SAMPLES 至少能装下算法层的 ET_MAX_N（默认
 * 4096），因为固件主流程的粗采固定是 64 kHz / 4096 点。本宏必须不小于
 * PORT_MAX_SAMPLES，否则 .c 里的 #error 会让编译失败。
 */
#ifndef PORT_ADC_MAX_POINTS
#define PORT_ADC_MAX_POINTS 4096u
#endif

/* ------------------------------------------------------------------------- */
/* ADC 电气参数（12 位、单端、以 1.65 V 为中心）                              */
/* ------------------------------------------------------------------------- */

/** 模拟参考电压，V。F446 通常 VDDA = VREF+ = 3.3 V。 */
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

/** 每码电压，V/LSB。 */
#define PORT_ADC_LSB_V (PORT_ADC_VREF_V / PORT_ADC_FULL_SCALE)

/**
 * 原始码 -> 电压换算宏（单位 V）。
 *
 *   V = ((code - MID) * LSB) * gain + offset
 *
 * code 是 12 位原始码（0..4095），gain 是前端分压/放大的折算系数，
 * offset 是运放失调的零点修正（V）。两路各用一组 gain/offset。
 */
#define PORT_ADC_CODE_TO_VOLT(code, gain, offset)                    \
    (((((float)(code)) - PORT_ADC_MID_CODE) * PORT_ADC_LSB_V)        \
     * (gain) + (offset))

/**
 * 12 位原始码的上下端点，削顶统计（port_adc_get_clip）按这两个码判定。
 * raw == LO 或 raw == HI 计一个饱和点：落在量程端点上说明前端已经把波形削平，
 * 拟合残差反而更小，光看数字发现不了。
 */
#ifndef PORT_ADC_CLIP_LO_CODE
#define PORT_ADC_CLIP_LO_CODE 0u
#endif
#ifndef PORT_ADC_CLIP_HI_CODE
#define PORT_ADC_CLIP_HI_CODE 4095u
#endif

/**
 * 近轨削顶门限，码值：|raw - 2048| >= 本值时记一个“近轨点”。
 * 默认 1900 码：raw <= 148 或 raw >= 3948 才算近轨，留 148 码余量，
 * 覆盖“运放已经压到电源轨附近、但 ADC 还没采到 0/4095”的饱和。
 * 改小会误报正常大幅值信号，改大则放过轻度饱和。
 */
#ifndef PORT_ADC_CLIP_LEVEL
#define PORT_ADC_CLIP_LEVEL 1900u
#endif

/**
 * 等码平台的最小偏摆，码值：只有偏离中点超过本值的平台点才计入 flat。
 * 作用是把“信号本来就只有几个码”的静默/微小信号排除在外——它们的等码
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

/** 输入通道（激励）的增益与零点修正，含义见 PORT_ADC_CODE_TO_VOLT。 */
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
/* 引脚与 ADC 通道映射                                                        */
/* ------------------------------------------------------------------------- */

/** 输入信号：PA0 / ADC1_IN0。 */
#ifndef PORT_ADC_IN_GPIO_PIN
#define PORT_ADC_IN_GPIO_PIN GPIO_Pin_0
#endif
#ifndef PORT_ADC_IN_ADC_CHANNEL
#define PORT_ADC_IN_ADC_CHANNEL ADC_Channel_0
#endif

/** 输出信号：PA1 / ADC2_IN1。 */
#ifndef PORT_ADC_OUT_GPIO_PIN
#define PORT_ADC_OUT_GPIO_PIN GPIO_Pin_1
#endif
#ifndef PORT_ADC_OUT_ADC_CHANNEL
#define PORT_ADC_OUT_ADC_CHANNEL ADC_Channel_1
#endif

/**
 * 两片 ADC 的采样时间必须相同（都按本宏配置）。
 * ADC 时钟 21 MHz、12 位转换固定 12 个 ADC 周期时：
 *   15 cycles -> 27 周期 = 1.286 us，320 kHz（3.125 us）能完成；
 *   28 cycles -> 40 周期 = 1.905 us，也能完成；
 *   56 cycles -> 68 周期 = 3.238 us，320 kHz 下会来不及。
 * 高阻信号源可以改 28 cycles，但 320 kHz 上限时不要再往上加。
 */
#ifndef PORT_ADC_SAMPLE_TIME
#define PORT_ADC_SAMPLE_TIME ADC_SampleTime_15Cycles
#endif

/** ADC 公共预分频：PCLK2 84 MHz / 4 = 21 MHz（F446 的 ADC 时钟上限 36 MHz）。 */
#ifndef PORT_ADC_PRESCALER
#define PORT_ADC_PRESCALER ADC_Prescaler_Div4
#endif

/** USART2：PA2 = TX、PA3 = RX，AF7。 */
#ifndef PORT_USART_TX_PIN
#define PORT_USART_TX_PIN GPIO_Pin_2
#endif
#ifndef PORT_USART_RX_PIN
#define PORT_USART_RX_PIN GPIO_Pin_3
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

/** TIM2 自动重装寄存器的允许范围（按 16 位上限检查，换 16 位定时器也能用）。 */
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
/* DMA 映射（本层最容易被“想当然”配错的地方）                                 */
/* ------------------------------------------------------------------------- */

/**
 * RM0390（STM32F446 参考手册）Table 28 “DMA2 request mapping”，PDF 第 204 页：
 *   ADC1 -> DMA2 Stream0 / Stream4，Channel 0；
 *   ADC2 -> DMA2 Stream2 / Stream3，Channel 1。
 * 两条 ADC 各占一条流，所以本层用 Stream0(Ch0) + Stream2(Ch1)。
 *
 * 任务书原文写的是“DMA2 Stream0/4”，但 Stream4 的 ADC 请求属于 ADC1，
 * ADC2 没有 Stream4 这条请求线；照 0/4 配，ADC2 永远搬不到数据，port_adc_wait
 * 只会超时。这里按手册写 0/2，并把整组映射做成宏，改板子只改这一段。
 *
 * 若改成别的流，必须同时改：流指针、通道号、TC/TE/DME 的中断与标志宏
 * （本版 SPL 按流编号区分：DMA_FLAG_TCIF0…7 / DMA_IT_TCIF0…7）、IRQ 编号
 * 和中断函数名。
 */
#ifndef PORT_DMA_STREAM_ADC1
#define PORT_DMA_STREAM_ADC1        DMA2_Stream0
#endif
#ifndef PORT_DMA_CHANNEL_ADC1
#define PORT_DMA_CHANNEL_ADC1       DMA_Channel_0
#endif
#define PORT_DMA_TC_FLAG_ADC1       DMA_FLAG_TCIF0
#define PORT_DMA_TE_FLAG_ADC1       DMA_FLAG_TEIF0
#define PORT_DMA_DME_FLAG_ADC1      DMA_FLAG_DMEIF0
#define PORT_DMA_TC_IT_ADC1         DMA_IT_TCIF0
#define PORT_DMA_TE_IT_ADC1         DMA_IT_TEIF0
#define PORT_DMA_DME_IT_ADC1        DMA_IT_DMEIF0
#ifndef PORT_DMA_IRQ_ADC1
#define PORT_DMA_IRQ_ADC1           DMA2_Stream0_IRQn
#endif
#ifndef PORT_DMA_IRQHANDLER_ADC1
#define PORT_DMA_IRQHANDLER_ADC1    DMA2_Stream0_IRQHandler
#endif

#ifndef PORT_DMA_STREAM_ADC2
#define PORT_DMA_STREAM_ADC2        DMA2_Stream2
#endif
#ifndef PORT_DMA_CHANNEL_ADC2
#define PORT_DMA_CHANNEL_ADC2       DMA_Channel_1
#endif
#define PORT_DMA_TC_FLAG_ADC2       DMA_FLAG_TCIF2
#define PORT_DMA_TE_FLAG_ADC2       DMA_FLAG_TEIF2
#define PORT_DMA_DME_FLAG_ADC2      DMA_FLAG_DMEIF2
#define PORT_DMA_TC_IT_ADC2         DMA_IT_TCIF2
#define PORT_DMA_TE_IT_ADC2         DMA_IT_TEIF2
#define PORT_DMA_DME_IT_ADC2        DMA_IT_DMEIF2
#ifndef PORT_DMA_IRQ_ADC2
#define PORT_DMA_IRQ_ADC2           DMA2_Stream2_IRQn
#endif
#ifndef PORT_DMA_IRQHANDLER_ADC2
#define PORT_DMA_IRQHANDLER_ADC2    DMA2_Stream2_IRQHandler
#endif

/** 两条 DMA 流的中断抢占/子优先级（NVIC 至少要有 3 位抢占优先级）。 */
#ifndef PORT_DMA_IRQ_PREEMPT_PRIO
#define PORT_DMA_IRQ_PREEMPT_PRIO 5u
#endif
#ifndef PORT_DMA_IRQ_SUB_PRIO
#define PORT_DMA_IRQ_SUB_PRIO 0u
#endif

/* ------------------------------------------------------------------------- */
/* 中断与节拍                                                                 */
/* ------------------------------------------------------------------------- */

/**
 * 是否由本文件定义 DMA2_Stream0/1 两个中断函数（默认 1）。
 *   1：本文件定义 PORT_DMA_IRQHANDLER_ADC1 / ADC2，工程里不要再写同名函数；
 *   0：本文件只提供 port_dma_isr_adc1() / port_dma_isr_adc2()，请在
 *      stm32f4xx_it.c 的对应中断里调用它们。
 */
#ifndef PORT_SPL_OWNS_DMA_IRQ
#define PORT_SPL_OWNS_DMA_IRQ 1
#endif

/**
 * 是否由本文件定义 SysTick_Handler（默认 1）。
 *   1：本文件定义 SysTick_Handler，内部只调 port_systick_tick()；
 *   0：请在自己的 SysTick_Handler 里加一行 port_systick_tick()。
 * port_init 会把 SysTick 配成 1 kHz（HCLK 不分频），否则需要自己保证
 * port_systick_tick() 每秒被调用 1000 次。
 */
#ifndef PORT_SYSTICK_OWNS_HANDLER
#define PORT_SYSTICK_OWNS_HANDLER 1
#endif

/**
 * 是否接管 USART2（PA2/PA3）。
 *   1（默认）：port_init 配置 GPIO 复用、USART2 8N1 115200 并使能；
 *   0：工程里已有 USART2 初始化，本层只做发送（不改引脚与波特率）。
 */
#ifndef PORT_SPL_OWNS_USART2
#define PORT_SPL_OWNS_USART2 1
#endif

#endif /* PORT_STM32F446_SPL_CFG_H */
