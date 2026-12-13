/**
 * @file    board_spl.c
 * @brief   电子舌板级初始化（STM32F446RE + SPL V1.8.0，不用 HAL）
 *
 * 硬件连接：
 *   PA0  -> ADC1_IN0   激励信号
 *   PA1  -> ADC2_IN1   响应信号
 *   PA2  -> USART2_TX（AF7，115200 8N1）
 *   PA3  -> USART2_RX（AF7）
 *   PA5  -> LD2 状态灯（高电平亮）
 *
 * 采集链路：
 *   TIM2(84 MHz, PSC=0, ARR=26249) --TRGO(更新事件)--> ADC1/ADC2 规则组同步转换
 *   ADC1(PA0) --DMA2_Stream0_Channel0--> s_adc1_raw[]
 *   ADC2(PA1) --DMA2_Stream2_Channel1--> s_adc2_raw[]
 *   双 ADC 规则同步 + DMA 模式 2：每个同步转换对由主机(ADC1)与从机(ADC2)各发
 *   一次 DMA 请求。流映射固定：ADC1 走 Stream0/Channel0，ADC2 走 Stream2/Channel1
 *   （F446 的 DMA 请求表里 ADC2 只映射到 Stream2/Stream3 的 Channel1；
 *    Stream4/Channel0 是 ADC1 的第二条请求线，接不了 ADC2）。
 *   一轮 n 点采完后 DMA2_Stream0 产生传输完成中断，ISR 停 TIM2 并置完成标志。
 *
 * 采样率：fs = 84 MHz / (PSC + 1) / (ARR + 1)。默认 ARR=26249 -> 3200 Hz。
 */
#include "main.h"
#include "board_spl.h"

/* --------------------------- 私有数据 ------------------------------ */
/* 双路原始码缓冲：静态分配，不用 malloc。两路共 16 KB。 */
static uint16_t s_adc1_raw[BOARD_ADC_MAX_SAMPLES];
static uint16_t s_adc2_raw[BOARD_ADC_MAX_SAMPLES];
static uint32_t s_adc_n = 0u;

volatile uint8_t  g_board_adc_done = 0u;
volatile uint8_t  g_board_adc2_done = 0u;
volatile uint8_t  g_board_adc_error = 0u;
volatile uint32_t g_board_adc_irq_count = 0u;

/* --------------------------- 私有函数 ------------------------------ */
static void board_clock_init(void);
static void board_gpio_init(void);
static void board_dma_init(void);
static void board_adc_init(void);
static void board_tim_init(void);
static void board_usart_init(void);
static void board_nvic_init(void);
static void board_systick_init(void);

/**
 * @brief  打开本工程用到的外设时钟。
 *   AHB1：GPIOA、DMA2
 *   APB1：TIM2、USART2
 *   APB2：ADC1、ADC2
 */
static void board_clock_init(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_DMA2, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1 | RCC_APB2Periph_ADC2, ENABLE);
}

/**
 * @brief  GPIO：PA0/PA1 模拟输入，PA2/PA3 复用推挽（USART2），PA5 推挽输出（LD2）。
 */
static void board_gpio_init(void)
{
    GPIO_InitTypeDef gpio;

    /* PA0 / PA1：模拟输入，不加上下拉 */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode = GPIO_Mode_AN;
    gpio.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);

    /* PA2 / PA3：USART2 的 TX/RX，AF7 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_2 | GPIO_Pin_3;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    /* PA5：LD2 状态灯 */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = LED_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(LED_GPIO_PORT, &gpio);
    board_led_off();
}

/**
 * @brief  配置单个 DMA 流：外设->内存，半字，内存递增，循环关闭，高优先级。
 * @param  channel ADC1 用 Channel 0，ADC2 用 Channel 1（由 F446 的 DMA 请求表决定）
 */
static void board_dma_stream_config(DMA_Stream_TypeDef *stream, uint32_t channel, uint32_t periph_addr, uint16_t *mem_addr)
{
    DMA_InitTypeDef dma;

    DMA_StructInit(&dma);
    dma.DMA_Channel            = channel;
    dma.DMA_PeripheralBaseAddr = periph_addr;
    dma.DMA_Memory0BaseAddr    = (uint32_t)mem_addr;
    dma.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize         = (uint32_t)BOARD_ADC_MAX_SAMPLES;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Normal;         /* 循环关闭：一轮一次 */
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Disable;    /* 直接模式，半字对半字 */
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_HalfFull;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;

    DMA_DeInit(stream);
    DMA_Init(stream, &dma);
}

/**
 * @brief  两路 ADC 数据流：Stream0(Ch0) 收 ADC1，Stream2(Ch1) 收 ADC2；只开完成与错误中断。
 */
static void board_dma_init(void)
{
    board_dma_stream_config(DMA2_Stream0, DMA_Channel_0, (uint32_t)(&(ADC1->DR)), s_adc1_raw);
    board_dma_stream_config(DMA2_Stream2, DMA_Channel_1, (uint32_t)(&(ADC2->DR)), s_adc2_raw);

    DMA_ITConfig(DMA2_Stream0, DMA_IT_TC | DMA_IT_TE, ENABLE);
    DMA_ITConfig(DMA2_Stream2, DMA_IT_TC | DMA_IT_TE, ENABLE);

    DMA_Cmd(DMA2_Stream0, DISABLE);
    DMA_Cmd(DMA2_Stream2, DISABLE);
}

/**
 * @brief  ADC1/ADC2 双规则同步：12 位、单通道、非连续、TIM2_TRGO 上升沿触发。
 *   ADC 时钟 = APB2 84 MHz / 4 = 21 MHz（不超过 36 MHz）。
 *   ADC1 采通道 0（PA0），ADC2 采通道 1（PA1），采样时间都是 15 个 ADC 周期。
 */
static void board_adc_init(void)
{
    ADC_CommonInitTypeDef common;
    ADC_InitTypeDef adc;

    /* 双 ADC 规则同步 + DMA 模式 2（每个转换对两次 DMA 请求）+ 5 周期采样延迟 */
    common.ADC_Mode             = ADC_DualMode_RegSimult;
    common.ADC_Prescaler        = ADC_Prescaler_Div4;
    common.ADC_DMAAccessMode    = ADC_DMAAccessMode_2;
    common.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInit(&common);

    adc.ADC_Resolution           = ADC_Resolution_12b;
    adc.ADC_ScanConvMode         = DISABLE;                 /* 单通道，不用扫描 */
    adc.ADC_ContinuousConvMode   = DISABLE;                 /* 一次触发一次转换 */
    adc.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_Rising;
    adc.ADC_ExternalTrigConv     = ADC_ExternalTrigConv_T2_TRGO;
    adc.ADC_DataAlign            = ADC_DataAlign_Right;
    adc.ADC_NbrOfConversion      = 1u;

    ADC_Init(ADC1, &adc);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1u, ADC_SampleTime_15Cycles);

    ADC_Init(ADC2, &adc);
    ADC_RegularChannelConfig(ADC2, ADC_Channel_1, 1u, ADC_SampleTime_15Cycles);

    ADC_DMACmd(ADC1, ENABLE);
    ADC_DMACmd(ADC2, ENABLE);

    /* 从机先开、主机后开（双 ADC 模式的推荐顺序） */
    ADC_Cmd(ADC2, ENABLE);
    ADC_Cmd(ADC1, ENABLE);
}

/**
 * @brief  TIM2：PSC=0，ARR=26249 -> 84 MHz / 26250 = 3200 Hz；TRGO 取更新事件。
 *   初始化时先不启动，等 board_adc_start() 再开。
 */
static void board_tim_init(void)
{
    TIM_TimeBaseInitTypeDef tim;

    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler         = 0u;
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_Period            = BOARD_TIM2_ARR_DEFAULT;
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0u;
    TIM_TimeBaseInit(TIM2, &tim);

    TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);
    TIM_Cmd(TIM2, DISABLE);
}

/**
 * @brief  USART2：PA2/PA3，115200 8N1，无流控，收发都开。
 */
static void board_usart_init(void)
{
    USART_InitTypeDef usart;

    USART_StructInit(&usart);
    usart.USART_BaudRate            = 115200u;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART2, &usart);
    USART_Cmd(USART2, ENABLE);
}

/**
 * @brief  NVIC：两个 DMA 流都用抢占优先级 1、子优先级 0，同优先级不互相抢占。
 */
static void board_nvic_init(void)
{
    NVIC_InitTypeDef nvic;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    nvic.NVIC_IRQChannel                   = DMA2_Stream0_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1u;
    nvic.NVIC_IRQChannelSubPriority        = 0u;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = DMA2_Stream2_IRQn;
    NVIC_Init(&nvic);
}

/**
 * @brief  SysTick 1 ms 中断，供 delay_ms() 与 port_systick_tick() 使用。
 */
static void board_systick_init(void)
{
    if (SysTick_Config(SystemCoreClock / 1000u) != 0u)
    {
        Error_Handler();
    }
}

/* --------------------------- 对外函数 ----------------------------- */
/**
 * @brief  板级初始化总入口：main() 的第一句。
 */
void board_init(void)
{
    /* 时钟已由启动文件的 SystemInit() 建立；这里按寄存器校准 SystemCoreClock，
       这样 HSE 起不来退到 HSI 时，SysTick 与采样率换算仍然正确。 */
    SystemCoreClockUpdate();

    board_clock_init();
    board_gpio_init();
    board_dma_init();
    board_adc_init();
    board_tim_init();
    board_usart_init();
    board_nvic_init();
    board_systick_init();
}

/**
 * @brief  启动一轮 n 点双路采集。
 * @param  n 每路点数，1..BOARD_ADC_MAX_SAMPLES
 * @return 0 成功；1 参数非法
 */
uint8_t board_adc_start(uint32_t n)
{
    if ((n == 0u) || (n > BOARD_ADC_MAX_SAMPLES))
    {
        return 1u;
    }

    board_adc_stop();

    g_board_adc_done      = 0u;
    g_board_adc2_done     = 0u;
    g_board_adc_error     = 0u;
    g_board_adc_irq_count = 0u;
    s_adc_n               = n;

    /* 清掉上一轮可能残留的 ADC 溢出标志（写 0 清除，写 1 无效） */
    ADC1->SR &= ~ADC_SR_OVR;
    ADC2->SR &= ~ADC_SR_OVR;

    DMA_ClearFlag(DMA2_Stream0, DMA_FLAG_TCIF0 | DMA_FLAG_TEIF0 | DMA_FLAG_DMEIF0 | DMA_FLAG_FEIF0);
    DMA_ClearFlag(DMA2_Stream2, DMA_FLAG_TCIF2 | DMA_FLAG_TEIF2 | DMA_FLAG_DMEIF2 | DMA_FLAG_FEIF2);

    DMA_SetCurrDataCounter(DMA2_Stream0, (uint16_t)n);
    DMA_SetCurrDataCounter(DMA2_Stream2, (uint16_t)n);

    DMA_Cmd(DMA2_Stream0, ENABLE);
    DMA_Cmd(DMA2_Stream2, ENABLE);

    TIM_SetCounter(TIM2, 0u);
    TIM_Cmd(TIM2, ENABLE);                  /* 最后开触发源，保证两路 DMA 已就绪 */

    return 0u;
}

/**
 * @brief  停止采集：先停触发源，再关两路 DMA。
 */
void board_adc_stop(void)
{
    TIM_Cmd(TIM2, DISABLE);
    DMA_Cmd(DMA2_Stream0, DISABLE);
    DMA_Cmd(DMA2_Stream2, DISABLE);
}

/** @brief 本轮点数；未启动过返回 0。 */
uint32_t board_adc_count(void)
{
    return s_adc_n;
}

/** @brief ADC1（PA0，激励）原始码缓冲首地址。 */
const uint16_t *board_adc1_raw(void)
{
    return s_adc1_raw;
}

/** @brief ADC2（PA1，响应）原始码缓冲首地址。 */
const uint16_t *board_adc2_raw(void)
{
    return s_adc2_raw;
}

/**
 * @brief  改 TIM2 的自动重装值（周期 = arr + 1）。
 *   fs = 84 MHz / (arr + 1)。写之前先停 TIM2，避免计数器越界时产生半个周期。
 */
void board_tim2_set_arr(uint32_t arr)
{
    TIM_Cmd(TIM2, DISABLE);
    TIM_SetAutoreload(TIM2, arr);
    TIM_SetCounter(TIM2, 0u);
}

/** @brief 读 TIM2 当前 ARR。 */
uint32_t board_tim2_get_arr(void)
{
    return TIM2->ARR;
}

void board_led_on(void)
{
    LED_ON();
}

void board_led_off(void)
{
    LED_OFF();
}

void board_led_toggle(void)
{
    LED_TOGGLE();
}