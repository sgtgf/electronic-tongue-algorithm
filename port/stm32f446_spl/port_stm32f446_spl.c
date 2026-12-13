/**
 * @file    port_stm32f446_spl.c
 * @brief   电子舌平台适配层 —— STM32F446 + ST 标准外设库（SPL）实现
 *
 * 采集链路（默认接线）：
 *   TIM2（计数时钟 84 MHz，PSC=0，TRGO=更新事件）
 *     |-- ADC1 规则通道 IN0（PA0） -- DMA2 Stream0 Channel0 --> s_raw_in[]
 *     |-- ADC2 规则通道 IN1（PA1） -- DMA2 Stream2 Channel1 --> s_raw_out[]
 *
 *   两片 ADC 配成“双 ADC 规则组同步”（ADC->CCR.MULTI = 0b00110）：
 *   每个 TIM2 更新事件同时启动两片各一次转换，两条 DMA 流各搬 n 个半字。
 *
 * 与 HAL 版的区别：
 *   - 不依赖 CubeMX 句柄（hadc1/htim2/...）：时钟、GPIO、ADC、DMA、TIM2、
 *     USART2、SysTick 全部由 port_init 用 SPL 配置；
 *   - 不用 HAL 回调：DMA 传输完成中断由本文件的 DMA2_Streamx_IRQHandler 处理，
 *     同时保留 NDTR/TC 标志轮询，NVIC 没开也能等到采集完成；
 *   - port_init 每次调用都会读回寄存器做自检（时钟门控、多重模式、外部触发、
 *     DMA 配置），任何一项不符返回 PORT_ERR_IO，不带病运行。
 *
 * 约束：
 *   - C99，全 float 运算，静态分配、无 malloc；
 *   - 只依赖 SPL（stm32f4xx_xxx.h + misc.h）与 CMSIS，不包含任何
 *     stm32f4xx_hal*.h；
 *   - 所有缓冲都是 file-static；DMA 目标必须在 SRAM，不能放 CCM。
 */

#include "port_stm32f446_spl_cfg.h"
#include "port.h"

#include "stm32f4xx.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_adc.h"
#include "stm32f4xx_dma.h"
#include "stm32f4xx_tim.h"
#include "stm32f4xx_usart.h"
#include "misc.h"

/* 容量必须落在协议允许的范围内；越界直接编译失败，避免运行时越界。 */
#if (PORT_ADC_MAX_POINTS < 1u) || (PORT_ADC_MAX_POINTS > 4096u)
#error "PORT_ADC_MAX_POINTS 必须在 1..4096 之间"
#endif

/* 契约要求 port_adc_start 支持到 PORT_MAX_SAMPLES；缓冲不够就编译失败。 */
#if (PORT_ADC_MAX_POINTS < PORT_MAX_SAMPLES)
#error "PORT_ADC_MAX_POINTS 必须 >= 契约的 PORT_MAX_SAMPLES"
#endif

/**
 * ADC->CCR.MULTI 的“双 ADC 规则组同步”编码（RM0390：MULTI[4:0] = 0b00110）。
 * 本层只接受这一种：两片 ADC 由同一个 TIM2 更新事件同时启动，每个触发点
 * 产生一对“同一时刻”的样本。
 */
#define PORT_SPL_MULTI_DUAL_REG_SIM 0x00000006u

/*
 * 编译期断言：SPL 的 ADC_DualMode_RegSimult 必须等于手册编码 0b00110。
 * SPL 用 ADC_CommonInit() 把这个宏写进 CCR.MULTI；如果宏值不对，运行期
 * 自检会拿同一个错值去比对一个正确的寄存器值，必须在这里先拦住。
 * 写法是 C99 可用的“负数组长度”断言：条件为假时编译报错。
 */
typedef char port_spl_assert_dual_mode
    [(ADC_DualMode_RegSimult == PORT_SPL_MULTI_DUAL_REG_SIM) ? 1 : -1];

/* ------------------------------------------------------------------------- */
/* 静态缓冲与状态                                                             */
/* ------------------------------------------------------------------------- */

/* DMA 目标：12 位 ADC 结果，半字。必须放在 DMA 可访问的 SRAM。 */
static uint16_t s_raw_in[PORT_ADC_MAX_POINTS];
static uint16_t s_raw_out[PORT_ADC_MAX_POINTS];

/* 交给算法的电压序列：port_adc_wait 里由原始码换算得到。 */
static float s_volt_in[PORT_ADC_MAX_POINTS];
static float s_volt_out[PORT_ADC_MAX_POINTS];

/* DMA 传输完成标志：中断里置 1，port_adc_wait 只读。 */
static volatile uint8_t s_done_in;
static volatile uint8_t s_done_out;

/* DMA/ADC 错误标志：中断里置 1，port_adc_wait 检查后返回 PORT_ERR_IO。 */
static volatile uint8_t s_dma_error;

/* 本层是否正处于一次采集中（数据尚未被 wait 取走）。 */
static volatile uint8_t s_busy;

/* 是否已经成功初始化过：port_init 只在第一次调用时配置外设并清毫秒基准。 */
static uint8_t s_inited;

/* 本次采集的点数。 */
static uint32_t s_n;

/* 最近一次交付采集的削顶统计（两路合计），口径见 port/port.h。 */
static uint32_t s_clip_lo;    /* raw == 0 的点数 */
static uint32_t s_clip_hi;    /* raw == 4095 的点数 */
static uint32_t s_clip_near;  /* |raw - 2048| >= PORT_ADC_CLIP_LEVEL 的点数 */
static uint32_t s_clip_flat;  /* 等码平台上的点数 */
static uint32_t s_clip_max_run; /* 两路中最长一段等码平台的点数 */

/* SysTick 毫秒计数（port_systick_tick 里递增）。 */
static volatile uint32_t s_ms;

/* 供 stm32f4xx_it.c 的 SysTick_Handler 调用（见 cfg 的开关）。 */
void port_systick_tick(void);

/* ------------------------------------------------------------------------- */
/* 内部工具                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * @brief 停掉触发源与两路 ADC/DMA 请求，清忙标志。
 *
 * 顺序很重要：先停 TIM2，保证不会再有触发到来；再关 ADC 的 DMA 请求；
 * 最后关两条 DMA 流。DMA 流只有在 EN=0 时才允许改配置/清标志。
 */
static void port_stop_hw(void)
{
    TIM_Cmd(TIM2, DISABLE);
    ADC_DMACmd(ADC1, DISABLE);
    ADC_DMACmd(ADC2, DISABLE);
    DMA_Cmd(PORT_DMA_STREAM_ADC1, DISABLE);
    DMA_Cmd(PORT_DMA_STREAM_ADC2, DISABLE);
    s_busy = 0u;
}

/**
 * @brief 清掉本次采集相关的软件状态（不动毫秒计数与已初始化的外设）。
 */
static void port_state_reset(void)
{
    s_done_in   = 0u;
    s_done_out  = 0u;
    s_dma_error = 0u;
    s_busy      = 0u;
    s_n         = 0u;
    s_clip_lo   = 0u;
    s_clip_hi   = 0u;
    s_clip_near = 0u;
    s_clip_flat = 0u;
    s_clip_max_run = 0u;
}

/**
 * @brief 某码值偏离 12 位中点的幅度（码），|raw - 2048|
 */
static uint32_t port_dev_from_mid(uint16_t code)
{
    return (code >= (uint16_t)PORT_ADC_MID_CODE)
               ? ((uint32_t)code - (uint32_t)PORT_ADC_MID_CODE)
               : ((uint32_t)PORT_ADC_MID_CODE - (uint32_t)code);
}

/**
 * @brief 统计一路缓冲里“等码平台”上的点数
 *
 * 判定：一段连续相同码值的长度 >= PORT_ADC_CLIP_FLAT_RUN，且该码值偏离
 * 中点 >= PORT_ADC_CLIP_FLAT_MIN。满足条件时整段点数都计入。
 *
 * 物理含义：硬限幅把正弦顶部削平后，顶部会连续多个采样点停在同一码上；
 * 干净信号（即使叠加噪声）三点同码的概率极低。加“偏离中点”这一条是为了
 * 排除信号本身只有几个码的静默段——那种等码不是削顶。
 *
 * @param  buf     [in]  原始码缓冲
 * @param  n       [in]  点数
 * @param  max_run [out] 本路最长一段合格平台的点数（可为空，不需要就不传）
 * @return 落在合格平台上的点数
 */
static uint32_t port_flat_points(const uint16_t *buf, uint32_t n, uint32_t *max_run)
{
    uint32_t i = 0u;
    uint32_t cnt = 0u;

    while (i < n) {
        uint32_t start = i;
        uint32_t run;

        while (((i + 1u) < n) && (buf[i + 1u] == buf[start])) {
            i++;
        }
        run = i - start + 1u;
        if ((run >= (uint32_t)PORT_ADC_CLIP_FLAT_RUN) &&
            (port_dev_from_mid(buf[start]) >= (uint32_t)PORT_ADC_CLIP_FLAT_MIN)) {
            cnt += run;
            if ((max_run != 0) && (run > *max_run)) {
                *max_run = run;
            }
        }
        i++;
    }
    return cnt;
}

/**
 * @brief 由目标采样率计算 TIM2 的 ARR，并回填实际采样率。
 *
 * TIM2 计数时钟 84 MHz，PSC 固定为 0：
 *   divider = round(84e6 / fs)
 *   ARR     = divider - 1
 *   actual  = 84e6 / divider
 *
 * 取整会带来最多半个计数周期的误差：320 kHz 时 84e6/320e3 = 262.5，
 * 只能取 263（ARR=262）或 262（ARR=261），实际 319391.6 Hz 或 320610.7 Hz，
 * 偏差约 0.19%。调用者必须把回填的 actual 填进 et_config_t.fs。
 *
 * @param fs        目标采样率，Hz
 * @param arr       输出：ARR 值
 * @param actual_hz 输出：实际采样率，Hz
 * @return PORT_OK 或 PORT_ERR_PARAM
 */
static uint8_t port_tim2_arr_from_fs(float fs, uint32_t *arr, float *actual_hz)
{
    float    divider_f;
    uint32_t divider;

    /* 两个比较同时排除 NaN：NaN 与任何数比较都为假，会落进 !(...) 分支。 */
    if (!(fs >= PORT_FS_MIN_HZ) || !(fs <= PORT_FS_MAX_HZ)) {
        return PORT_ERR_PARAM;
    }

    divider_f = PORT_TIM2_CLK_HZ / fs;
    divider   = (uint32_t)(divider_f + 0.5f); /* 四舍五入，使频率误差最小 */

    if (divider < 2u) {
        return PORT_ERR_PARAM;                /* ARR 至少为 1 */
    }
    if ((divider - 1u) > PORT_TIM2_ARR_MAX) {
        return PORT_ERR_PARAM;                /* 超出 16 位定时器范围 */
    }

    *arr       = divider - 1u;
    *actual_hz = PORT_TIM2_CLK_HZ / (float)divider;
    return PORT_OK;
}

/**
 * @brief 检查一条 DMA 流是否按本层要求配置（不要求 EN 已置位）。
 *
 * @param s       DMA 流寄存器基址
 * @param channel 期望的通道号宏（DMA_Channel_x，已左移到 CHSEL 位）
 * @param par     期望的外设地址（&ADCx->DR）
 * @param mem     期望的内存地址（原始码缓冲）
 * @return 1 合格，0 不合格
 */
static uint8_t port_dma_config_ok(DMA_Stream_TypeDef *s, uint32_t channel,
                                  uint32_t par, const uint16_t *mem)
{
    uint32_t cr = s->CR;

    if ((cr & DMA_SxCR_CHSEL) != channel) {
        return 0u;
    }
    if ((cr & DMA_SxCR_DIR) != DMA_DIR_PeripheralToMemory) {
        return 0u;
    }
    if ((cr & DMA_SxCR_PINC) != 0u) {
        return 0u;
    }
    if ((cr & DMA_SxCR_MINC) == 0u) {
        return 0u;
    }
    if ((cr & DMA_SxCR_PSIZE) != DMA_PeripheralDataSize_HalfWord) {
        return 0u;
    }
    if ((cr & DMA_SxCR_MSIZE) != DMA_MemoryDataSize_HalfWord) {
        return 0u;
    }
    if ((cr & DMA_SxCR_CIRC) != 0u) {
        return 0u;
    }
    if (s->PAR != par) {
        return 0u;
    }
    if (s->M0AR != (uint32_t)(uintptr_t)mem) {
        return 0u;
    }
    return 1u;
}

/**
 * @brief 读回寄存器，逐项核对本层的采集配置。
 *
 * 这些检查不是形式主义：配错了系统照样出数，只是数字全错（两路不再同刻
 * 采样、DMA 搬错实例、多重模式不对），而拟合残差往往看起来更漂亮。
 *
 * @return PORT_OK 全部符合；PORT_ERR_IO 任一项不符
 */
static uint8_t port_hw_verify(void)
{
    /* ADC1/ADC2 的 APB2 时钟必须真的打开（写 RCC 后读回确认）。 */
    if ((RCC->APB2ENR & (RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC2EN)) !=
        (RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC2EN)) {
        return PORT_ERR_IO;
    }
    /* TIM2 / USART2 / GPIOA / DMA2 的时钟也必须打开。 */
    if ((RCC->APB1ENR & (RCC_APB1ENR_TIM2EN | RCC_APB1ENR_USART2EN)) !=
        (RCC_APB1ENR_TIM2EN | RCC_APB1ENR_USART2EN)) {
        return PORT_ERR_IO;
    }
    if ((RCC->AHB1ENR & (RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA2EN)) !=
        (RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA2EN)) {
        return PORT_ERR_IO;
    }

    /* 多重模式必须恰好是“双 ADC 规则组同步”（0b00110）。 */
    if ((ADC->CCR & ADC_CCR_MULTI) != PORT_SPL_MULTI_DUAL_REG_SIM) {
        return PORT_ERR_IO;
    }
    /* 不许开 DMA 模式 2：那会把两片结果打包进 ADC_CDR，两条独立流搬不到数。 */
    if ((ADC->CCR & ADC_CCR_DMA) != 0u) {
        return PORT_ERR_IO;
    }
    /* ADC 预分频 = PCLK2/4 = 21 MHz。 */
    if ((ADC->CCR & ADC_CCR_ADCPRE) != PORT_ADC_PRESCALER) {
        return PORT_ERR_IO;
    }

    /* 两片都必须由 TIM2_TRGO 的上升沿触发：EXTSEL 选源，EXTEN 决定沿与使能。 */
    if ((ADC1->CR2 & ADC_CR2_EXTSEL) != ADC_ExternalTrigConv_T2_TRGO) {
        return PORT_ERR_IO;
    }
    if ((ADC2->CR2 & ADC_CR2_EXTSEL) != ADC_ExternalTrigConv_T2_TRGO) {
        return PORT_ERR_IO;
    }
    if ((ADC1->CR2 & ADC_CR2_EXTEN) != ADC_ExternalTrigConvEdge_Rising) {
        return PORT_ERR_IO;
    }
    if ((ADC2->CR2 & ADC_CR2_EXTEN) != ADC_ExternalTrigConvEdge_Rising) {
        return PORT_ERR_IO;
    }

    /* 分辨率必须 12 位：电压换算按 12 位写死。 */
    if (((ADC1->CR1 & ADC_CR1_RES) != 0u) || ((ADC2->CR1 & ADC_CR1_RES) != 0u)) {
        return PORT_ERR_IO;
    }

    /* 规则组第一个（也是唯一一个）通道必须与引脚映射一致。 */
    if ((ADC1->SQR3 & ADC_SQR3_SQ1) != (uint32_t)PORT_ADC_IN_ADC_CHANNEL) {
        return PORT_ERR_IO;
    }
    if ((ADC2->SQR3 & ADC_SQR3_SQ1) != (uint32_t)PORT_ADC_OUT_ADC_CHANNEL) {
        return PORT_ERR_IO;
    }

    /* 两条 DMA 流的外设地址、内存地址、方向、宽度、自增、通道号。 */
    if (port_dma_config_ok(PORT_DMA_STREAM_ADC1, PORT_DMA_CHANNEL_ADC1,
                           (uint32_t)(uintptr_t)(&ADC1->DR), s_raw_in) == 0u) {
        return PORT_ERR_IO;
    }
    if (port_dma_config_ok(PORT_DMA_STREAM_ADC2, PORT_DMA_CHANNEL_ADC2,
                           (uint32_t)(uintptr_t)(&ADC2->DR), s_raw_out) == 0u) {
        return PORT_ERR_IO;
    }

    return PORT_OK;
}

/**
 * @brief 检查两条 DMA 流有没有报传输错误（TE / DME）。
 */
static uint8_t port_dma_error_seen(void)
{
    if (s_dma_error != 0u) {
        return 1u;
    }
    if (DMA_GetFlagStatus(PORT_DMA_STREAM_ADC1, PORT_DMA_TE_FLAG_ADC1) != RESET) {
        return 1u;
    }
    if (DMA_GetFlagStatus(PORT_DMA_STREAM_ADC1, PORT_DMA_DME_FLAG_ADC1) != RESET) {
        return 1u;
    }
    if (DMA_GetFlagStatus(PORT_DMA_STREAM_ADC2, PORT_DMA_TE_FLAG_ADC2) != RESET) {
        return 1u;
    }
    if (DMA_GetFlagStatus(PORT_DMA_STREAM_ADC2, PORT_DMA_DME_FLAG_ADC2) != RESET) {
        return 1u;
    }
    return 0u;
}

/**
 * @brief 判断一条 DMA 流是否已经搬完。
 *
 * 三种判据任意一条成立即可：
 *   1) 中断服务程序已置完成标志；
 *   2) TC 标志已置位（NVIC 没开时 SPL 也能读到）；
 *   3) NDTR 已归零（任务书允许的轮询口径）。
 */
static uint8_t port_dma_done(DMA_Stream_TypeDef *s, uint32_t tc_flag,
                             volatile uint8_t *done)
{
    if (*done != 0u) {
        return 1u;
    }
    if (DMA_GetFlagStatus(s, tc_flag) != RESET) {
        *done = 1u;
        return 1u;
    }
    if (DMA_GetCurrDataCounter(s) == 0u) {
        *done = 1u;
        return 1u;
    }
    return 0u;
}

/**
 * @brief 清一条 DMA 流的 TC/TE/DME 标志（流必须已关闭）。
 */
static void port_dma_clear_flags(DMA_Stream_TypeDef *s, uint32_t tc, uint32_t te, uint32_t dme)
{
    DMA_ClearFlag(s, tc);
    DMA_ClearFlag(s, te);
    DMA_ClearFlag(s, dme);
}

/* ------------------------------------------------------------------------- */
/* 契约实现                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * @brief 初始化平台层：时钟、GPIO、ADC、DMA、TIM2、USART2、SysTick。
 *
 * 调用时机：上电后、任何其它 port_* 之前。可重复调用：外设只在第一次成功
 * 初始化时配置，之后每次调用只丢弃未取走的采集、清状态，并复查一遍寄存器。
 * 毫秒计数只在第一次成功初始化时清零，之后保持单调递增。
 *
 * 本函数不做 ADC 校准（SPL 没有对应的 F4 校准封装）；如需要，请在调用本函数
 * 之前按所用库/手册自行完成。
 *
 * @return PORT_OK 成功；PORT_ERR_IO 任一外设配置读回不符
 */
uint8_t port_init(void)
{
    GPIO_InitTypeDef        gpio;
    ADC_CommonInitTypeDef   adc_common;
    ADC_InitTypeDef         adc;
    DMA_InitTypeDef         dma;
    TIM_TimeBaseInitTypeDef tim;
    NVIC_InitTypeDef        nvic;
    uint32_t                arr;
    float                   actual;

    /* 重复调用：丢弃在采数据、清状态，然后只做读回自检，不重配外设。 */
    if (s_inited != 0u) {
        port_stop_hw();
        port_state_reset();
        return port_hw_verify();
    }

    /* ---- 1. 时钟 ---------------------------------------------------------- */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_DMA2, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1 | RCC_APB2Periph_ADC2, ENABLE);

    /* 读回校验：ADC1/ADC2 时钟没开起来，后面的 ADC 配置全部无效。 */
    if ((RCC->APB2ENR & (RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC2EN)) !=
        (RCC_APB2ENR_ADC1EN | RCC_APB2ENR_ADC2EN)) {
        return PORT_ERR_IO;
    }

    /* ---- 2. 先停掉可能正在跑的链路，清软件状态 ---------------------------- */
    port_stop_hw();
    port_state_reset();

    /* ---- 3. GPIO ---------------------------------------------------------- */
    /* PA0/PA1 模拟输入：输入阻抗高的信号源要外加运放缓冲。 */
    gpio.GPIO_Pin   = PORT_ADC_IN_GPIO_PIN | PORT_ADC_OUT_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AN;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);

#if (PORT_SPL_OWNS_USART2 == 1)
    /* PA2/PA3 复用为 USART2（AF7）。 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);
    gpio.GPIO_Pin   = PORT_USART_TX_PIN | PORT_USART_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);
#endif

    /* ---- 4. ADC 公共配置：双规则组同步、DMA 模式 2 关闭 ------------------- */
    ADC_DeInit();  /* 复位 ADC1/2/3 与公共寄存器，保证从干净状态开始 */

    adc_common.ADC_Mode             = ADC_DualMode_RegSimult;
    adc_common.ADC_Prescaler        = PORT_ADC_PRESCALER;
    adc_common.ADC_DMAAccessMode    = ADC_DMAAccessMode_Disabled;
    adc_common.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInit(&adc_common);

    /* ---- 5. 两片 ADC：12 位、单次、TIM2_TRGO 上升沿、右对齐、1 个通道 ------ */
    adc.ADC_Resolution           = ADC_Resolution_12b;
    adc.ADC_ScanConvMode         = DISABLE;
    adc.ADC_ContinuousConvMode   = DISABLE;
    adc.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_Rising;
    adc.ADC_ExternalTrigConv     = ADC_ExternalTrigConv_T2_TRGO;
    adc.ADC_DataAlign            = ADC_DataAlign_Right;
    adc.ADC_NbrOfConversion      = 1u;
    ADC_Init(ADC1, &adc);
    ADC_Init(ADC2, &adc);

    ADC_RegularChannelConfig(ADC1, PORT_ADC_IN_ADC_CHANNEL, 1u, PORT_ADC_SAMPLE_TIME);
    ADC_RegularChannelConfig(ADC2, PORT_ADC_OUT_ADC_CHANNEL, 1u, PORT_ADC_SAMPLE_TIME);

    /* 从机（ADC2）先使能，再使能主机（ADC1）。 */
    ADC_Cmd(ADC2, ENABLE);
    ADC_Cmd(ADC1, ENABLE);

    /* ---- 6. 两条 DMA 流 --------------------------------------------------- */
    DMA_DeInit(PORT_DMA_STREAM_ADC1);
    dma.DMA_Channel            = PORT_DMA_CHANNEL_ADC1;
    dma.DMA_PeripheralBaseAddr = (uint32_t)(uintptr_t)(&ADC1->DR);
    dma.DMA_Memory0BaseAddr    = (uint32_t)(uintptr_t)s_raw_in;
    dma.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize         = 1u;   /* 每次 port_adc_start 会重写 NDTR */
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_HalfFull;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(PORT_DMA_STREAM_ADC1, &dma);

    DMA_DeInit(PORT_DMA_STREAM_ADC2);
    dma.DMA_Channel            = PORT_DMA_CHANNEL_ADC2;
    dma.DMA_PeripheralBaseAddr = (uint32_t)(uintptr_t)(&ADC2->DR);
    dma.DMA_Memory0BaseAddr    = (uint32_t)(uintptr_t)s_raw_out;
    DMA_Init(PORT_DMA_STREAM_ADC2, &dma);

    /* 传输完成 + 传输错误中断。 */
    DMA_ITConfig(PORT_DMA_STREAM_ADC1, (uint32_t)(DMA_IT_TC | DMA_IT_TE | DMA_IT_DME), ENABLE);
    DMA_ITConfig(PORT_DMA_STREAM_ADC2, (uint32_t)(DMA_IT_TC | DMA_IT_TE | DMA_IT_DME), ENABLE);

    /* ---- 7. NVIC：两条 DMA 流 ---------------------------------------------- */
    nvic.NVIC_IRQChannel                   = (uint8_t)PORT_DMA_IRQ_ADC1;
    nvic.NVIC_IRQChannelPreemptionPriority = (uint8_t)PORT_DMA_IRQ_PREEMPT_PRIO;
    nvic.NVIC_IRQChannelSubPriority        = (uint8_t)PORT_DMA_IRQ_SUB_PRIO;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = (uint8_t)PORT_DMA_IRQ_ADC2;
    NVIC_Init(&nvic);

    /* ---- 8. TIM2：PSC=0，TRGO=更新事件，ARR 按默认采样率 ------------------- */
    if (port_tim2_arr_from_fs(PORT_ADC_DEFAULT_FS_HZ, &arr, &actual) != PORT_OK) {
        return PORT_ERR_IO;
    }
    tim.TIM_Prescaler         = 0u;
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_Period            = arr;
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0u;
    TIM_TimeBaseInit(TIM2, &tim);
    /* MMS=010：更新事件作为 TRGO，供 ADC 外部触发使用。 */
    TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);
    TIM_SetCounter(TIM2, 0u);

    /* ---- 9. USART2：115200 8N1 -------------------------------------------- */
#if (PORT_SPL_OWNS_USART2 == 1)
    {
        USART_InitTypeDef usart;

        usart.USART_BaudRate            = PORT_UART_BAUD;
        usart.USART_WordLength          = USART_WordLength_8b;
        usart.USART_StopBits            = USART_StopBits_1;
        usart.USART_Parity              = USART_Parity_No;
        usart.USART_Mode                = (uint16_t)(USART_Mode_Rx | USART_Mode_Tx);
        usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
        USART_Init(USART2, &usart);
        USART_Cmd(USART2, ENABLE);
    }
#endif

    /* ---- 10. SysTick：1 kHz，给 port_millis / 超时用 ------------------------ */
    if (SysTick_Config(SystemCoreClock / 1000u) != 0u) {
        return PORT_ERR_IO;
    }

    /* ---- 11. 读回自检 ------------------------------------------------------ */
    if (port_hw_verify() != PORT_OK) {
        return PORT_ERR_IO;
    }

    s_ms     = 0u;
    s_inited = 1u;
    return PORT_OK;
}

/**
 * @brief 设置采样率（重写 TIM2 的 PSC/ARR），并回填实际值。
 *
 * TIM2 计数时钟 84 MHz、PSC=0：
 *   ARR = round(84e6 / fs) - 1
 *   实际 fs = 84e6 / (ARR + 1)
 *
 * 只能在 port_adc_start 之前调用；采样数据尚未被 wait 取走时返回 PORT_ERR_BUSY。
 *
 * @param target_hz [in]  目标采样率，Hz
 * @param actual_hz [out] 实际采样率，Hz
 * @return PORT_OK / PORT_ERR_PARAM / PORT_ERR_BUSY / PORT_ERR_IO
 */
uint8_t port_adc_set_rate(float target_hz, float *actual_hz)
{
    uint32_t arr;
    float    actual;

    if (actual_hz == 0) {
        return PORT_ERR_PARAM;
    }
    if (s_inited == 0u) {
        return PORT_ERR_IO;
    }
    if (s_busy != 0u) {
        return PORT_ERR_BUSY;
    }
    if (port_tim2_arr_from_fs(target_hz, &arr, &actual) != PORT_OK) {
        return PORT_ERR_PARAM;
    }

    /* 计数器停住再改 PSC/ARR；PSC 固定 0。 */
    TIM_Cmd(TIM2, DISABLE);
    TIM_PrescalerConfig(TIM2, 0u, TIM_PSCReloadMode_Immediate);
    TIM_SetAutoreload(TIM2, arr);      /* 即 TIM2->ARR = arr */
    TIM_SetCounter(TIM2, 0u);
    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);  /* 立即装载 PSC/ARR */
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);

    *actual_hz = actual;
    return PORT_OK;
}

/**
 * @brief 启动一次 n 点双通道同步采集（非阻塞）。
 *
 * 启动顺序按契约固定为：先备好两条 DMA 流（NDTR、标志），再打开 DMA，
 * 再打开两片 ADC 的 DMA 请求，最后启动 TIM2。这样第一个触发到来时
 * DMA 已经就绪，不会丢第一个样本。
 *
 * @param n [in] 采样点数，1..PORT_MAX_SAMPLES
 * @return PORT_OK / PORT_ERR_PARAM / PORT_ERR_BUSY / PORT_ERR_IO
 */
uint8_t port_adc_start(uint32_t n)
{
    if ((n == 0u) || (n > (uint32_t)PORT_MAX_SAMPLES)) {
        return PORT_ERR_PARAM;
    }
    if (s_inited == 0u) {
        return PORT_ERR_IO;
    }
    if (s_busy != 0u) {
        return PORT_ERR_BUSY;
    }

    /* 停掉上一轮残留；DMA 必须在 EN=0 时改计数与清标志。 */
    port_stop_hw();
    port_state_reset();
    s_n = n;

    /* 清 DMA 计数（NDTR）与全部相关标志。n <= 4096，16 位 NDTR 足够。 */
    DMA_SetCurrDataCounter(PORT_DMA_STREAM_ADC1, (uint16_t)n);
    DMA_SetCurrDataCounter(PORT_DMA_STREAM_ADC2, (uint16_t)n);
    port_dma_clear_flags(PORT_DMA_STREAM_ADC1, PORT_DMA_TC_FLAG_ADC1,
                         PORT_DMA_TE_FLAG_ADC1, PORT_DMA_DME_FLAG_ADC1);
    port_dma_clear_flags(PORT_DMA_STREAM_ADC2, PORT_DMA_TC_FLAG_ADC2,
                         PORT_DMA_TE_FLAG_ADC2, PORT_DMA_DME_FLAG_ADC2);
    /* 清 ADC 的溢出标志，避免上一轮的 OVR 被误判成本轮错误。 */
    ADC_ClearFlag(ADC1, ADC_FLAG_OVR);
    ADC_ClearFlag(ADC2, ADC_FLAG_OVR);

    /* 顺序：DMA -> ADC DMA 请求 -> 定时器。 */
    DMA_Cmd(PORT_DMA_STREAM_ADC1, ENABLE);
    DMA_Cmd(PORT_DMA_STREAM_ADC2, ENABLE);
    ADC_DMACmd(ADC1, ENABLE);
    ADC_DMACmd(ADC2, ENABLE);
    TIM_SetCounter(TIM2, 0u);
    TIM_Cmd(TIM2, ENABLE);

    s_busy = 1u;
    return PORT_OK;
}

/**
 * @brief 等待本次采集完成，换算电压并交出两路缓冲指针。
 *
 * timeout_ms 按毫秒计，0 表示只查一次、不等待。
 * 还没调用过 port_adc_start（或数据已取走）时返回 PORT_ERR_BUSY。
 * 超时返回 PORT_ERR_TIMEOUT，DMA/ADC 错误返回 PORT_ERR_IO；两种情况都会
 * 停掉 TIM2/ADC/DMA，下一次 start 可以正常重新开始。超时/出错时不修改
 * in/out/n 指向的内容。
 *
 * 返回的 in/out 指向本层静态缓冲，下一次 port_adc_start 会被复用；
 * 调用者必须在下次启动前把数据用完或拷走。
 *
 * @param timeout_ms [in]  等待超时，毫秒
 * @param in         [out] 输入通道（激励）电压序列
 * @param out        [out] 输出通道（响应）电压序列
 * @param n          [out] 本次实际点数
 * @return PORT_OK / PORT_ERR_PARAM / PORT_ERR_BUSY / PORT_ERR_TIMEOUT / PORT_ERR_IO
 */
uint8_t port_adc_wait(uint32_t timeout_ms, const float **in,
                      const float **out, uint32_t *n)
{
    uint32_t t0;
    uint32_t i;
    uint32_t lo = 0u;
    uint32_t hi = 0u;
    uint32_t near_n = 0u;
    uint32_t flat_n;
    uint32_t run_in = 0u;
    uint32_t run_out = 0u;

    if ((in == 0) || (out == 0) || (n == 0)) {
        return PORT_ERR_PARAM;
    }
    if (s_inited == 0u) {
        return PORT_ERR_IO;
    }
    if (s_busy == 0u) {
        return PORT_ERR_BUSY;
    }

    t0 = port_millis();
    for (;;) {
        (void)port_dma_done(PORT_DMA_STREAM_ADC1, PORT_DMA_TC_FLAG_ADC1, &s_done_in);
        (void)port_dma_done(PORT_DMA_STREAM_ADC2, PORT_DMA_TC_FLAG_ADC2, &s_done_out);

        if ((s_done_in != 0u) && (s_done_out != 0u)) {
            break;
        }

        /* 传输错误或 ADC 溢出：本次数据不可用。 */
        if ((port_dma_error_seen() != 0u) ||
            ((ADC1->SR & ADC_SR_OVR) != 0u) ||
            ((ADC2->SR & ADC_SR_OVR) != 0u)) {
            port_stop_hw();
            return PORT_ERR_IO;
        }

        /* 无符号减法，millis 回绕时仍然正确；timeout_ms=0 时立即超时。 */
        if ((uint32_t)(port_millis() - t0) >= timeout_ms) {
            port_stop_hw();
            return PORT_ERR_TIMEOUT;
        }
    }

    /* 冻结数据：先停触发源，再关 ADC DMA 请求与两条流。 */
    port_stop_hw();

    /* 削顶统计（两路合计）：
         1) 端点码：raw==0 / raw==4095；
         2) 近轨点：|raw-2048| >= PORT_ADC_CLIP_LEVEL；
         3) 等码平台：连续同码且偏离中点，硬限幅把波形顶部削平。 */
    for (i = 0u; i < s_n; i++) {
        uint16_t ci = s_raw_in[i];
        uint16_t co = s_raw_out[i];

        if (ci == (uint16_t)PORT_ADC_CLIP_LO_CODE) {
            lo++;
        } else if (ci == (uint16_t)PORT_ADC_CLIP_HI_CODE) {
            hi++;
        } else {
            /* 正常码，不计数 */
        }
        if (co == (uint16_t)PORT_ADC_CLIP_LO_CODE) {
            lo++;
        } else if (co == (uint16_t)PORT_ADC_CLIP_HI_CODE) {
            hi++;
        } else {
            /* 正常码，不计数 */
        }

        if (port_dev_from_mid(ci) >= (uint32_t)PORT_ADC_CLIP_LEVEL) {
            near_n++;
        }
        if (port_dev_from_mid(co) >= (uint32_t)PORT_ADC_CLIP_LEVEL) {
            near_n++;
        }
    }
    flat_n = port_flat_points(s_raw_in, s_n, &run_in) +
             port_flat_points(s_raw_out, s_n, &run_out);

    s_clip_lo      = lo;
    s_clip_hi      = hi;
    s_clip_near    = near_n;
    s_clip_flat    = flat_n;
    s_clip_max_run = (run_in > run_out) ? run_in : run_out;

    /* 12 位原始码 -> 电压：以 2048 为中心，满量程 4096 码对应 VREF。 */
    for (i = 0u; i < s_n; i++) {
        s_volt_in[i]  = PORT_ADC_CODE_TO_VOLT(s_raw_in[i],
                                              PORT_ADC_IN_GAIN, PORT_ADC_IN_OFFSET_V);
        s_volt_out[i] = PORT_ADC_CODE_TO_VOLT(s_raw_out[i],
                                              PORT_ADC_OUT_GAIN, PORT_ADC_OUT_OFFSET_V);
    }

    *in  = s_volt_in;
    *out = s_volt_out;
    *n   = s_n;
    return PORT_OK;
}

/**
 * @brief 读最近一次交付采集的削顶点数（两路合计）
 *
 * 口径见 port/port.h：lo 是 raw==0 的点数，hi 是 raw==4095 的点数，都是两路
 * 之和，对应最近一次 port_adc_wait 成功返回的那次采集。port_adc_start 会清零，
 * 超时/出错没有交付数据的采集不更新。
 *
 * @param lo [out] raw==0 的点数，不可为空
 * @param hi [out] raw==4095 的点数，不可为空
 * @return PORT_OK / PORT_ERR_PARAM
 */
uint8_t port_adc_get_clip(uint32_t *lo, uint32_t *hi)
{
    if ((lo == 0) || (hi == 0)) {
        return PORT_ERR_PARAM;
    }
    *lo = s_clip_lo;
    *hi = s_clip_hi;
    return PORT_OK;
}

/**
 * @brief 读最近一次交付采集的近轨点数与等码平台点数（两路合计）
 *
 * 口径见 port/port.h：near = |raw-2048| >= PORT_ADC_CLIP_LEVEL 的点数；
 * flat = 长度 >= PORT_ADC_CLIP_FLAT_RUN、偏离中点 >= PORT_ADC_CLIP_FLAT_MIN
 * 的等码平台上的点数；max_run = 两路中最长一段合格平台的点数。三者同口径，
 * 都对应最近一次成功交付的采集。
 *
 * @param near    [out] 近轨点数，不可为空
 * @param flat    [out] 等码平台点数，不可为空
 * @param max_run [out] 最长一段平台的点数，不可为空
 * @return PORT_OK / PORT_ERR_PARAM
 */
uint8_t port_adc_get_clip_extra(uint32_t *near, uint32_t *flat, uint32_t *max_run)
{
    if ((near == 0) || (flat == 0) || (max_run == 0)) {
        return PORT_ERR_PARAM;
    }
    *near    = s_clip_near;
    *flat    = s_clip_flat;
    *max_run = s_clip_max_run;
    return PORT_OK;
}

/**
 * @brief 阻塞发送一帧（USART2，115200 8N1，轮询 TXE/TC）。
 *
 * 超时按“固定余量 + len 字节的线速时间”计算：60 字节帧约 5.2 ms 传输，
 * 余量 50 ms，保证不会因为调度抖动误判超时。
 *
 * @param buf [in] 待发送数据首地址
 * @param len [in] 字节数
 * @return PORT_OK / PORT_ERR_PARAM / PORT_ERR_IO
 */
uint8_t port_send_frame(const uint8_t *buf, uint16_t len)
{
    uint32_t timeout_ms;
    uint32_t t0;
    uint16_t i;

    if ((buf == 0) || (len == 0u)) {
        return PORT_ERR_PARAM;
    }
    if (s_inited == 0u) {
        return PORT_ERR_IO;
    }

    /* 8N1 每字节 10 bit：传输时间(ms) = len*10*1000/baud。 */
    timeout_ms = (uint32_t)PORT_UART_TX_MARGIN_MS +
                 ((uint32_t)len * 10u * 1000u) / (uint32_t)PORT_UART_BAUD;
    t0 = port_millis();

    for (i = 0u; i < len; i++) {
        /* 等发送数据寄存器空。 */
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET) {
            if ((uint32_t)(port_millis() - t0) >= timeout_ms) {
                return PORT_ERR_IO;
            }
        }
        USART_SendData(USART2, (uint16_t)buf[i]);
    }

    /* 等最后一个字节真正移出移位寄存器（TC），保证整帧发完才返回。 */
    while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET) {
        if ((uint32_t)(port_millis() - t0) >= timeout_ms) {
            return PORT_ERR_IO;
        }
    }

    return PORT_OK;
}

/**
 * @brief 毫秒计数，来自 SysTick（1 kHz）。
 *
 * 需要在 SysTick_Handler 里调用 port_systick_tick()；cfg 里默认由本文件
 * 接管 SysTick_Handler，若工程里已有同名函数，把 PORT_SYSTICK_OWNS_HANDLER
 * 设为 0 并自己补一行调用。
 *
 * @return 毫秒计数
 */
uint32_t port_millis(void)
{
    return s_ms;
}

/**
 * @brief SysTick 中断里调用：毫秒计数加一。
 */
void port_systick_tick(void)
{
    s_ms++;
}

/* ------------------------------------------------------------------------- */
/* 中断服务程序                                                               */
/* ------------------------------------------------------------------------- */

#if (PORT_SYSTICK_OWNS_HANDLER == 1)
/**
 * @brief 1 kHz SysTick 中断：只负责毫秒计数。
 */
void SysTick_Handler(void)
{
    port_systick_tick();
}
#endif

#if (PORT_SPL_OWNS_DMA_IRQ == 1)
#define PORT_DMA_ISR_ADC1  PORT_DMA_IRQHANDLER_ADC1
#define PORT_DMA_ISR_ADC2  PORT_DMA_IRQHANDLER_ADC2
#else
#define PORT_DMA_ISR_ADC1  port_dma_isr_adc1
#define PORT_DMA_ISR_ADC2  port_dma_isr_adc2
#endif

/**
 * @brief ADC1 通道 DMA（Stream0）中断：置完成/错误标志。
 */
void PORT_DMA_ISR_ADC1(void)
{
    if (DMA_GetITStatus(PORT_DMA_STREAM_ADC1, PORT_DMA_TC_IT_ADC1) != RESET) {
        DMA_ClearITPendingBit(PORT_DMA_STREAM_ADC1, PORT_DMA_TC_IT_ADC1);
        s_done_in = 1u;
    }
    if (DMA_GetITStatus(PORT_DMA_STREAM_ADC1, PORT_DMA_TE_IT_ADC1) != RESET) {
        DMA_ClearITPendingBit(PORT_DMA_STREAM_ADC1, PORT_DMA_TE_IT_ADC1);
        s_dma_error = 1u;
    }
    if (DMA_GetITStatus(PORT_DMA_STREAM_ADC1, PORT_DMA_DME_IT_ADC1) != RESET) {
        DMA_ClearITPendingBit(PORT_DMA_STREAM_ADC1, PORT_DMA_DME_IT_ADC1);
        s_dma_error = 1u;
    }
}

/**
 * @brief ADC2 通道 DMA（Stream2）中断：置完成/错误标志。
 */
void PORT_DMA_ISR_ADC2(void)
{
    if (DMA_GetITStatus(PORT_DMA_STREAM_ADC2, PORT_DMA_TC_IT_ADC2) != RESET) {
        DMA_ClearITPendingBit(PORT_DMA_STREAM_ADC2, PORT_DMA_TC_IT_ADC2);
        s_done_out = 1u;
    }
    if (DMA_GetITStatus(PORT_DMA_STREAM_ADC2, PORT_DMA_TE_IT_ADC2) != RESET) {
        DMA_ClearITPendingBit(PORT_DMA_STREAM_ADC2, PORT_DMA_TE_IT_ADC2);
        s_dma_error = 1u;
    }
    if (DMA_GetITStatus(PORT_DMA_STREAM_ADC2, PORT_DMA_DME_IT_ADC2) != RESET) {
        DMA_ClearITPendingBit(PORT_DMA_STREAM_ADC2, PORT_DMA_DME_IT_ADC2);
        s_dma_error = 1u;
    }
}
