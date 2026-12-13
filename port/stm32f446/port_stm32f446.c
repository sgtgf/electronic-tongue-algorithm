/**
 * @file    port_stm32f446.c
 * @brief   电子舌正弦拟合算法 —— STM32F446 平台适配层实现
 *
 * 采集链路（默认接线）：
 *   TIM2(84 MHz) --TRGO(更新事件)--> ADC1 / ADC2 规则组同步转换
 *   ADC1_IN0(PA0) --DMA2_Stream0_Channel0--> s_raw_in[]   输入信号（激励）
 *   ADC2_IN1(PA1) --DMA2_Stream2_Channel1--> s_raw_out[]  输出信号（响应）
 *   两路各采满 n 点后，HAL_ADC_ConvCpltCallback 分别置位；port_adc_wait 轮询到
 *   两路都完成后停 TIM2/ADC，把 uint16 原始码换算成电压交给算法。
 *
 * 设计约束：
 *   - 静态分配，无 malloc；本文件所有缓冲都是 file-static 数组。
 *   - 只实现 port/port.h 的契约，不包含 alg/ 任何头文件。
 *   - port_init 只放行"双 ADC 规则组同步 + 两片都由 TIM2_TRGO 触发 + 两片
 *     采样时间相同"这一种配置，其它多重模式一律返回 PORT_ERR_IO，不带病运行。
 *   - port_adc_wait 统计三类削顶点：12 位端点码（raw==0 / raw==4095）、
 *     近轨点（|raw-2048| >= PORT_ADC_CLIP_LEVEL）、等码平台点（连续同码且
 *     偏离中点超过 PORT_ADC_CLIP_FLAT_MIN），供上层判削顶。
 *   - 依赖 CubeMX 生成的全局句柄 hadc1 / hadc2 / htim2 / huart2；
 *     时钟树、ADC 多重模式、DMA、NVIC 的配置见同目录 README.md。
 */

#include <stdint.h>

/* 先包含 cfg 头：它可以用 #ifndef 覆盖 port.h 里的默认值（采样率范围等），
   反过来先包含 port.h 会把覆盖挡掉。 */
#include "port_stm32f446_cfg.h"
#include "port.h"
#include "stm32f4xx_hal.h"

/* 容量必须落在协议允许的范围内；越界直接编译失败，避免运行时越界。 */
#if (PORT_ADC_MAX_POINTS < 1u) || (PORT_ADC_MAX_POINTS > 4096u)
#error "PORT_ADC_MAX_POINTS 必须在 1..4096 之间"
#endif

/* 契约要求 port_adc_start 支持到 PORT_MAX_SAMPLES；缓冲不够就编译失败。 */
#if (PORT_ADC_MAX_POINTS < PORT_MAX_SAMPLES)
#error "PORT_ADC_MAX_POINTS 必须 >= 契约的 PORT_MAX_SAMPLES"
#endif

/* CubeMX 生成的全局句柄（定义在 adc.c / tim.c / usart.c 中）。 */
extern ADC_HandleTypeDef  hadc1;
extern ADC_HandleTypeDef  hadc2;
extern TIM_HandleTypeDef  htim2;
extern UART_HandleTypeDef huart2;

/**
 * ADC_CCR.MULTI 的"双 ADC 规则组同步"编码（RM0390，MULTI[4:0] = 0b00110）。
 * 本层只接受这一种：两片 ADC 由同一个 TIM2 更新事件同时启动，每个触发点
 * 产生一对"同一时刻"的样本。F4 的 MULTI 表里没有三重模式编码。
 */
#define PORT_MULTI_DUAL_REG_SIM 0x00000006u

/* ------------------------------------------------------------------------- */
/* 静态缓冲与状态                                                             */
/* ------------------------------------------------------------------------- */

/* DMA 目标：12 位 ADC 结果，半字。必须放在 DMA 可访问的 SRAM，不能放 CCM。 */
static uint16_t s_raw_in[PORT_ADC_MAX_POINTS];
static uint16_t s_raw_out[PORT_ADC_MAX_POINTS];

/* 交给算法的电压序列：port_adc_wait 里由原始码换算得到。 */
static float s_volt_in[PORT_ADC_MAX_POINTS];
static float s_volt_out[PORT_ADC_MAX_POINTS];

/* 两路 DMA 传输完成标志：只在中断回调里置 1，主循环只读。 */
static volatile uint8_t s_done_in;
static volatile uint8_t s_done_out;

/* DMA/ADC 错误标志：回调里置 1，port_adc_wait 检查后返回 PORT_ERR_IO。 */
static volatile uint8_t s_adc_error;

/* 本层是否正处于一次采集中。 */
static volatile uint8_t s_busy;

/* 最近一次交付采集的削顶统计（两路合计）。
   只在 port_adc_wait 里写、在主循环里读，不需要 volatile。 */
static uint32_t s_clip_lo;    /* raw==0 的点数 */
static uint32_t s_clip_hi;    /* raw==4095 的点数 */
static uint32_t s_clip_near;  /* |raw-2048| >= PORT_ADC_CLIP_LEVEL 的点数 */
static uint32_t s_clip_flat;  /* 等码平台上的点数 */
static uint32_t s_clip_run;   /* 最长一段等码平台的点数 */

/* 是否已经成功初始化过：port_init 可重复调用，毫秒基准只在第一次清零。 */
static uint8_t s_inited;

/* 本次采集的点数。 */
static uint32_t s_n;

/* SysTick 毫秒计数（port_systick_tick 里递增）。 */
static volatile uint32_t s_ms;

/* 供 stm32f4xx_it.c 的 SysTick_Handler 调用，见 README 的接入步骤。 */
void port_systick_tick(void);

/* ------------------------------------------------------------------------- */
/* 内部工具                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * @brief 把 HAL 返回值翻译成本层错误码。
 */
static uint8_t port_from_hal(HAL_StatusTypeDef st)
{
    switch (st) {
    case HAL_OK:
        return PORT_OK;
    case HAL_BUSY:
        return PORT_ERR_BUSY;
    case HAL_TIMEOUT:
        return PORT_ERR_TIMEOUT;
    default:
        return PORT_ERR_IO;
    }
}

/** port_adc_smp_code 的"通道号非法"返回值（合法时间码只有 0..7） */
#define PORT_ADC_SMP_INVALID 0xFFu

/**
 * @brief 取某片 ADC 第一个规则转换通道的采样时间码（SMPR1/SMPR2 的 3 位字段）
 *
 * RM0390（STM32F446）的寄存器映射与常见误记相反：
 *   - SMPR2 管通道 0..9，每通道 3 位，通道 c 位于第 c*3 位起；
 *   - SMPR1 管通道 10..18，每通道 3 位，通道 c 位于第 (c-10)*3 位起。
 * 反着读的后果不是崩溃，而是"比较了两片完全不相干的字段"：真实配置
 * IN0=84 周期、IN1=28 周期时读到的两个数可能都是 0，校验静默放行。
 *
 * 这里只取 SQR3.SQ1，因为本层每片 ADC 只转换 1 个通道（Number of Conversion = 1），
 * 第一个规则转换就是唯一那个通道。
 *
 * 为什么用寄存器而不是 HAL 句柄：F4 的 ADC_InitTypeDef 里没有 SamplingTime
 * 字段（采样时间是按通道通过 HAL_ADC_ConfigChannel 配到 SMPRx 里的），
 * 句柄里查不到，只能查硬件寄存器。
 *
 * @param  adc [in] ADC 实例寄存器基址
 * @return 采样时间码 0..7（0=3 周期、1=15、2=28、3=56、4=84、5=112、6=144、7=480）；
 *         通道号 > 18 时返回 PORT_ADC_SMP_INVALID（0xFF），调用者必须按错误处理。
 */
static uint32_t port_adc_smp_code(const ADC_TypeDef *adc)
{
    uint32_t ch = adc->SQR3 & ADC_SQR3_SQ1;
    uint32_t sh;

    if (ch > 18u) {
        /* F4 的规则通道只有 0..18。旧实现直接算 (ch-10)*3，ch=31 时右移 63 位，
           uint32_t 右移超过 31 位是未定义行为，必须在这里拦住。 */
        return PORT_ADC_SMP_INVALID;
    }
    if (ch <= 9u) {
        sh = ch * 3u;                       /* SMPR2：通道 0..9 */
        return (adc->SMPR2 >> sh) & 0x7u;
    }
    sh = (ch - 10u) * 3u;                   /* SMPR1：通道 10..18 */
    return (adc->SMPR1 >> sh) & 0x7u;
}

/**
 * @brief 某码值偏离 12 位中点的幅度（码），|raw - 2048|
 */
static uint32_t port_adc_dev_from_mid(uint32_t code)
{
    return (code >= (uint32_t)PORT_ADC_MID_CODE)
               ? (code - (uint32_t)PORT_ADC_MID_CODE)
               : ((uint32_t)PORT_ADC_MID_CODE - code);
}

/**
 * @brief 统计一路缓冲里"等码平台"上的点数
 *
 * 判定：一段连续相同码值的长度 >= PORT_ADC_CLIP_FLAT_RUN，且该码值偏离
 * 中点 >= PORT_ADC_CLIP_FLAT_MIN。满足条件时整段点数都计入。
 *
 * 物理含义：硬限幅把正弦顶部削平后，顶部会连续多个采样点停在同一码上；
 * 干净信号（即使叠加噪声）三点同码的概率极低。加"偏离中点"这一条是为了
 * 排除信号本身只有几个码的静默段——那种等码不是削顶。
 *
 * @param  buf     [in]  原始码缓冲
 * @param  n       [in]  点数
 * @param  max_run [out] 最长一段合格平台的点数（无平台时写 0），不可为空
 * @return 落在合格平台上的点数
 */
static uint32_t port_adc_flat_points(const uint16_t *buf, uint32_t n, uint32_t *max_run)
{
    uint32_t i = 0u;
    uint32_t cnt = 0u;
    uint32_t longest = 0u;

    while (i < n) {
        uint32_t start = i;
        uint32_t run;

        while (((i + 1u) < n) && (buf[i + 1u] == buf[start])) {
            i++;
        }
        run = i - start + 1u;
        if ((run >= PORT_ADC_CLIP_FLAT_RUN) &&
            (port_adc_dev_from_mid((uint32_t)buf[start]) >= (uint32_t)PORT_ADC_CLIP_FLAT_MIN)) {
            cnt += run;
            if (run > longest) {
                longest = run;
            }
        }
        i++;
    }
    *max_run = longest;
    return cnt;
}

/**
 * @brief 由目标采样率计算 TIM2 的 ARR，并回填实际采样率。
 *
 * TIM2 计数时钟 84 MHz，PSC 固定为 0：
 *   divider = round(84e6 / fs)，ARR = divider - 1，actual = 84e6 / divider。
 *
 * 取整会带来最多半个计数周期的误差：320 kHz 时 84e6/320e3 = 262.5，
 * 只能取 263（ARR=262）或 262（ARR=261），实际 319391.6 Hz 或 320610.7 Hz，
 * 偏差约 0.19%。调用者必须把回填的 actual 填进 et_config_t.fs。
 *
 * @param fs        目标采样率，Hz
 * @param arr       输出：ARR 值（0..65535 之外的组合会被拒绝）
 * @param actual_hz 输出：实际采样率，Hz
 * @return PORT_OK 或 PORT_ERR_PARAM
 */
static uint8_t tim2_arr_from_fs(float fs, uint32_t *arr, float *actual_hz)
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
 * @brief 停止触发源与两路 ADC/DMA，清忙标志。
 *
 * 顺序很重要：先停 TIM2，保证不会再有触发到来；再停 ADC/DMA。
 * 各 HAL 调用的返回值在停止路径上不重要，统一忽略。
 */
static void port_adc_stop_hw(void)
{
    (void)HAL_TIM_Base_Stop(&htim2);
    (void)HAL_ADC_Stop_DMA(&hadc1);
    (void)HAL_ADC_Stop_DMA(&hadc2);
    s_busy = 0u;
}

/* ------------------------------------------------------------------------- */
/* 契约实现                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * @brief 初始化平台层：检查句柄/多重模式，配置 USART2 与 TIM2 的 TRGO。
 *
 * 调用时机：HAL_Init()、SystemClock_Config()、CubeMX 的 MX_ADCx_Init() /
 * MX_TIM2_Init() / MX_USART2_UART_Init() 全部完成之后调用。
 * 契约允许重复调用：固件主流程每轮都会调一次。外设只在第一次调用时初始化；
 * 之后每次调用只丢弃未取走的采集并清状态，不改采样率、不重置串口，
 * 毫秒计数也只在第一次成功初始化时清零，之后保持单调递增。
 *
 * 本函数不做 ADC 校准。校准请在 CubeMX 初始化之后自行调用：
 *   HAL_ADCEx_Calibration_Start(&hadc1);
 *   HAL_ADCEx_Calibration_Start(&hadc2);
 * 两片都校准，否则两路增益/偏置不一致会直接反映到幅值比和相位差上。
 */
uint8_t port_init(void)
{
    uint32_t arr;
    float    actual;

    /* 句柄必须由 CubeMX 初始化过，否则后面的寄存器操作全是空指针。 */
    if ((hadc1.Instance == 0) || (hadc2.Instance == 0) ||
        (htim2.Instance == 0) || (huart2.Instance == 0)) {
        return PORT_ERR_IO;
    }

    /* 两路必须各自绑定 DMA 流，否则 HAL_ADC_Start_DMA 会解引用空句柄。 */
    if ((hadc1.DMA_Handle == 0) || (hadc2.DMA_Handle == 0)) {
        return PORT_ERR_IO;
    }

    /* 契约要求：重复调用 port_init 时丢弃正在进行的采集。 */
    port_adc_stop_hw();

    /* 多重模式只接受"双 ADC 规则组同步"（MULTI = 0b00110）：
       - 0b00000 独立模式：两路各自触发，相位差与增益没有意义；
       - 0b00001/0b00010 组合模式、0b00101 注入组同步、0b00111 交错（interleaved）：
         数据流不是"同一时刻一对样本"，本层两条 DMA 流并排搬运会整体错位；
       - 0b00011/0b00100 及其它取值在 RM0390 的 MULTI[4:0] 表里是保留值。
       注意：0b00111 在 F4 上是"dual interleaved"，不是三重；F4 的 MULTI
       根本没有三重编码（ADC3 是独立的第三片，不参与多重模式）。 */
    if ((ADC->CCR & ADC_CCR_MULTI) != PORT_MULTI_DUAL_REG_SIM) {
        return PORT_ERR_IO;
    }

    /* 不允许 DMA 模式 2：CCR 的 DMA 位非 0 表示两片结果打包进公共寄存器
       ADC_CDR、只用一个 DMA 流搬 32 位字，与本层"每片 ADC 一条流"冲突。 */
    if ((ADC->CCR & ADC_CCR_DMA) != 0u) {
        return PORT_ERR_IO;
    }

    /* 两片的外部触发都必须是 TIM2_TRGO：
       只要有一片被改成软件触发或别的定时器，两片就不再由同一个更新事件启动，
       "同步采样"名存实亡，而拟合结果看上去照常正常。 */
    if ((hadc1.Init.ExternalTrigConv != ADC_EXTERNALTRIGCONV_T2_TRGO) ||
        (hadc2.Init.ExternalTrigConv != ADC_EXTERNALTRIGCONV_T2_TRGO)) {
        return PORT_ERR_IO;
    }

    /* 光有触发源还不够：EXTSEL 只选"谁触发"，EXTEN 才决定"哪个沿触发、
       是否真的使能外部触发"。EXTEN = 00 时 ADC 处于"禁止外部触发"，
       即使 EXTSEL 写着 T2_TRGO 也永远不会启动，port_adc_wait 会一路超时；
       而配置表看上去完全正确。所以两片都必须显式校验 EXTEN = 上升沿。 */
    if ((hadc1.Init.ExternalTrigConvEdge != ADC_EXTERNALTRIGCONVEDGE_RISING) ||
        (hadc2.Init.ExternalTrigConvEdge != ADC_EXTERNALTRIGCONVEDGE_RISING)) {
        return PORT_ERR_IO;
    }

    /* 两片的采样时间必须相同：
       采样时间不同，两路"采样保持电容被接通的时刻"就不同，幅值比与相位差会
       带上一个随输入频率长大的系统误差，而残差看不出来。
       F4 的 HAL 没有 ADC_InitTypeDef.SamplingTime（采样时间按通道配在
       ADC_SMPR1/SMPR2 里），所以这里直接比硬件寄存器：取每片第一个规则通道
       （SQR3.SQ1）的采样时间码，要求两者相等。 */
    {
        uint32_t smp1 = port_adc_smp_code(hadc1.Instance);
        uint32_t smp2 = port_adc_smp_code(hadc2.Instance);

        /* 通道号 > 18（寄存器里是非法值）时两个读取都返回 0xFF，按错误处理。 */
        if ((smp1 == PORT_ADC_SMP_INVALID) || (smp2 == PORT_ADC_SMP_INVALID) ||
            (smp1 != smp2)) {
            return PORT_ERR_IO;
        }
    }

    /* 电压换算公式按 12 位写死；分辨率被改成 10/8/6 位时直接报错。 */
    if (((hadc1.Instance->CR1 & ADC_CR1_RES) != 0u) ||
        ((hadc2.Instance->CR1 & ADC_CR1_RES) != 0u)) {
        return PORT_ERR_IO;
    }

    /* 重复调用：外设已经初始化过，只丢弃在采数据、清状态，直接返回。
       这样不会把 port_adc_set_rate 上一次设定的采样率重置成默认值。 */
    if (s_inited != 0u) {
        s_done_in   = 0u;
        s_done_out  = 0u;
        s_adc_error = 0u;
        s_busy      = 0u;
        s_n         = 0u;
        s_clip_lo   = 0u;
        s_clip_hi   = 0u;
        s_clip_near = 0u;
        s_clip_flat = 0u;
        s_clip_run  = 0u;
        return PORT_OK;
    }

    /* USART2 固定 115200 8N1，无硬件流控，16 倍过采样。 */
    huart2.Init.BaudRate     = PORT_UART_BAUD;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        return PORT_ERR_IO;
    }

    /* TIM2：PSC=0，TRGO 选择更新事件，ARR 先按默认采样率预置。
       真正的采样率由 port_adc_set_rate 改写。 */
    if (tim2_arr_from_fs(PORT_ADC_DEFAULT_FS_HZ, &arr, &actual) != PORT_OK) {
        return PORT_ERR_IO;
    }
    __HAL_TIM_DISABLE(&htim2);
    __HAL_TIM_SET_PRESCALER(&htim2, 0u);
    __HAL_TIM_SET_AUTORELOAD(&htim2, arr);
    __HAL_TIM_SET_COUNTER(&htim2, 0u);
    /* MMS=010：更新事件作为 TRGO，供 ADC 外部触发使用。 */
    MODIFY_REG(htim2.Instance->CR2, TIM_CR2_MMS,
               (uint32_t)(0x2u << TIM_CR2_MMS_Pos));
    htim2.Instance->EGR = TIM_EGR_UG;                 /* 立即装载 PSC/ARR */
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);    /* 清掉 UG 产生的更新标志 */

    s_done_in   = 0u;
    s_done_out  = 0u;
    s_adc_error = 0u;
    s_busy      = 0u;
    s_n         = 0u;
    s_clip_lo   = 0u;
    s_clip_hi   = 0u;
    s_clip_near = 0u;
    s_clip_flat = 0u;
    s_clip_run  = 0u;

    /* 第一次成功初始化：毫秒基准从 0 开始，之后重复调用不再清零。 */
    s_ms     = 0u;
    s_inited = 1u;

    return PORT_OK;
}

/**
 * @brief 设置采样率（重写 TIM2 的 PSC/ARR），并回填实际值。
 *
 * 只能在 port_adc_start 之前调用；采样进行中返回 PORT_ERR_BUSY。
 * 实际 fs = 84e6 / (ARR+1)，与目标值的偏差见 tim2_arr_from_fs 的说明。
 */
uint8_t port_adc_set_rate(float target_hz, float *actual_hz)
{
    uint32_t arr;
    float    actual;
    uint8_t  rc;

    if (actual_hz == 0) {
        return PORT_ERR_PARAM;
    }
    if (s_busy != 0u) {
        return PORT_ERR_BUSY;
    }

    rc = tim2_arr_from_fs(target_hz, &arr, &actual);
    if (rc != PORT_OK) {
        return rc;
    }

    /* 先确保计数器停住；HAL 状态不是 BUSY 时这句返回错误，但没有副作用。 */
    (void)HAL_TIM_Base_Stop(&htim2);

    __HAL_TIM_DISABLE(&htim2);
    __HAL_TIM_SET_PRESCALER(&htim2, 0u);
    __HAL_TIM_SET_AUTORELOAD(&htim2, arr);
    __HAL_TIM_SET_COUNTER(&htim2, 0u);
    htim2.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);

    *actual_hz = actual;
    return PORT_OK;
}

/**
 * @brief 启动一次 n 点双通道同步采集（非阻塞）。
 *
 * 两片 ADC 各自挂一条 DMA 流；TIM2 启动后每个更新事件同时触发两片 ADC，
 * 两路各搬 n 个半字。采集完成由中断置标志，port_adc_wait 负责收尾。
 */
uint8_t port_adc_start(uint32_t n)
{
    uint8_t rc;

    /* 契约：n 必须 1..PORT_MAX_SAMPLES，越界不得写缓冲。 */
    if ((n == 0u) || (n > (uint32_t)PORT_MAX_SAMPLES)) {
        return PORT_ERR_PARAM;
    }
    if (s_busy != 0u) {
        return PORT_ERR_BUSY;
    }

    /* 清掉上一轮可能残留的转换/搬运。 */
    (void)HAL_TIM_Base_Stop(&htim2);
    (void)HAL_ADC_Stop_DMA(&hadc1);
    (void)HAL_ADC_Stop_DMA(&hadc2);

    s_n         = n;
    s_done_in   = 0u;
    s_done_out  = 0u;
    s_adc_error = 0u;
    s_clip_lo   = 0u;   /* 每次启动都清零：计数只对"这一次"有意义 */
    s_clip_hi   = 0u;
    s_clip_near = 0u;
    s_clip_flat = 0u;
    s_clip_run  = 0u;

    /* 先启动从机 ADC2，再启动主机 ADC1；此时 TIM2 还没跑，不会有触发。
       HAL_ADC_Start_DMA 在多重模式下不会写 SWSTART，转换完全由 TIM2 TRGO 决定。 */
    rc = port_from_hal(HAL_ADC_Start_DMA(&hadc2, (uint32_t *)(void *)s_raw_out, n));
    if (rc != PORT_OK) {
        port_adc_stop_hw();
        return rc;
    }

    rc = port_from_hal(HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(void *)s_raw_in, n));
    if (rc != PORT_OK) {
        port_adc_stop_hw();
        return rc;
    }

    rc = port_from_hal(HAL_TIM_Base_Start(&htim2));
    if (rc != PORT_OK) {
        port_adc_stop_hw();
        return rc;
    }

    s_busy = 1u;
    return PORT_OK;
}

/**
 * @brief 等待本次采集完成，换算电压并交出两路缓冲指针。
 *
 * timeout_ms 按毫秒计，0 表示只查一次、不等待。
 * 还没调用过 port_adc_start 时返回 PORT_ERR_BUSY。
 * 超时返回 PORT_ERR_TIMEOUT，DMA/ADC 错误返回 PORT_ERR_IO，两种情况都会
 * 停掉 TIM2/ADC/DMA，下一次 start 可以正常重新开始。
 *
 * 返回的 in/out 指向本层静态缓冲，下一次 port_adc_start 会被复用；
 * 调用者必须在下次启动前把数据用完或拷走。
 */
uint8_t port_adc_wait(uint32_t timeout_ms, const float **in,
                      const float **out, uint32_t *n)
{
    uint32_t t0;
    uint32_t i;
    uint32_t lo = 0u;     /* 本次采集 raw==0 的点数（两路合计） */
    uint32_t hi = 0u;     /* 本次采集 raw==4095 的点数（两路合计） */
    uint32_t near_n = 0u; /* 本次采集近轨点数（两路合计） */
    uint32_t flat_n = 0u; /* 本次采集等码平台点数（两路合计） */
    uint32_t run_in = 0u; /* 输入通道最长平台 */
    uint32_t run_out = 0u;/* 输出通道最长平台 */

    if ((in == 0) || (out == 0) || (n == 0)) {
        return PORT_ERR_PARAM;
    }
    /* 契约：还没调用过 port_adc_start 时返回 BUSY，不是 PARAM。 */
    if (s_busy == 0u) {
        return PORT_ERR_BUSY;
    }

    t0 = port_millis();
    while ((s_done_in == 0u) || (s_done_out == 0u)) {
        if (s_adc_error != 0u) {
            port_adc_stop_hw();
            return PORT_ERR_IO;
        }
        /* 无符号减法，millis 回绕时仍然正确。 */
        if ((uint32_t)(port_millis() - t0) >= timeout_ms) {
            port_adc_stop_hw();
            return PORT_ERR_TIMEOUT;
        }
    }

    /* 冻结数据：先停触发源，再停 ADC/DMA。 */
    port_adc_stop_hw();

    /* 统计削顶点，三类各数一遍，两路合计：
         ① 端点码：raw==0 / raw==4095，撞到 ADC 量程；
         ② 近轨点：|raw-2048| >= PORT_ADC_CLIP_LEVEL，前端已经压到满量程附近；
         ③ 等码平台：连续同码且偏离中点，硬限幅把波形顶部削平。
       放在这里而不是 DMA 完成回调里，一是避免在中断里扫 4096 点，
       二是此时两路都已搬完、数据不会再变，计数与换算用的是同一份快照。 */
    for (i = 0u; i < s_n; i++) {
        if (s_raw_in[i] == PORT_ADC_CLIP_LO_CODE) {
            lo++;
        } else if (s_raw_in[i] == PORT_ADC_CLIP_HI_CODE) {
            hi++;
        } else {
            /* 正常码，不计数 */
        }
        if (s_raw_out[i] == PORT_ADC_CLIP_LO_CODE) {
            lo++;
        } else if (s_raw_out[i] == PORT_ADC_CLIP_HI_CODE) {
            hi++;
        } else {
            /* 正常码，不计数 */
        }

        if (port_adc_dev_from_mid((uint32_t)s_raw_in[i]) >= (uint32_t)PORT_ADC_CLIP_LEVEL) {
            near_n++;
        }
        if (port_adc_dev_from_mid((uint32_t)s_raw_out[i]) >= (uint32_t)PORT_ADC_CLIP_LEVEL) {
            near_n++;
        }
    }
    flat_n  = port_adc_flat_points(s_raw_in, s_n, &run_in);
    flat_n += port_adc_flat_points(s_raw_out, s_n, &run_out);

    s_clip_lo   = lo;
    s_clip_hi   = hi;
    s_clip_near = near_n;
    s_clip_flat = flat_n;
    s_clip_run  = (run_in > run_out) ? run_in : run_out;

    /* 12 位原始码 -> 电压：以 2048 为中心，满量程 4096 码对应 VREF。 */
    for (i = 0u; i < s_n; i++) {
        s_volt_in[i] = (((float)s_raw_in[i] - PORT_ADC_MID_CODE) * PORT_ADC_LSB_V)
                       * PORT_ADC_IN_GAIN + PORT_ADC_IN_OFFSET_V;
        s_volt_out[i] = (((float)s_raw_out[i] - PORT_ADC_MID_CODE) * PORT_ADC_LSB_V)
                        * PORT_ADC_OUT_GAIN + PORT_ADC_OUT_OFFSET_V;
    }

    *in  = s_volt_in;
    *out = s_volt_out;
    *n   = s_n;
    return PORT_OK;
}

/**
 * @brief 读最近一次交付采集的削顶点数（两路合计）
 *
 * 口径见 port/port.h 里 port_adc_get_clip 的说明：lo 是 raw==0 的点数，
 * hi 是 raw==4095 的点数，都取两路之和，对应最近一次 port_adc_wait 成功
 * 返回的那次采集。port_adc_start 会清零，超时/出错没有交付数据的采集不更新。
 *
 * @param  lo [out] raw==0 的点数，不可为空
 * @param  hi [out] raw==4095 的点数，不可为空
 *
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
 * 口径见 port/port.h 里 port_adc_get_clip_extra 的说明：
 *   - near    = |raw-2048| >= PORT_ADC_CLIP_LEVEL 的点数；
 *   - flat    = 长度 >= PORT_ADC_CLIP_FLAT_RUN、偏离中点 >= PORT_ADC_CLIP_FLAT_MIN
 *               的等码平台上的点数；
 *   - max_run = 两路中最长一段这种平台的点数（上层按"平台是否达到周期的
 *               10%"区分真削顶与量化平台）。
 * 两者都是两路之和，对应最近一次 port_adc_wait 成功返回的那次采集。
 *
 * @param  near    [out] 近轨点数，不可为空
 * @param  flat    [out] 等码平台点数，不可为空
 * @param  max_run [out] 最长一段平台的点数，不可为空
 *
 * @return PORT_OK / PORT_ERR_PARAM
 */
uint8_t port_adc_get_clip_extra(uint32_t *near, uint32_t *flat, uint32_t *max_run)
{
    if ((near == 0) || (flat == 0) || (max_run == 0)) {
        return PORT_ERR_PARAM;
    }
    *near    = s_clip_near;
    *flat    = s_clip_flat;
    *max_run = s_clip_run;
    return PORT_OK;
}

/**
 * @brief 阻塞发送一帧（USART2，115200 8N1）。
 *
 * 超时按“固定余量 + len 字节的线速时间”计算，60 字节帧约 5.2 ms 传输，
 * 余量 50 ms，保证不会因为调度抖动误判超时。
 *
 * 改成 DMA 发送的改法（不改接口）：
 *   1) CubeMX 里给 USART2_TX 加 DMA1_Stream6_Channel4（F446 的 USART2_TX 请求），
 *      方向 Memory->Peripheral，字节，内存自增，Normal；
 *   2) 本函数改为把 buf 拷进一份 file-static 发送缓冲 s_tx_buf[]，再调用
 *      HAL_UART_Transmit_DMA(&huart2, s_tx_buf, len)。HAL 的 DMA 发送不拷贝数据，
 *      buf 必须在发送完成前一直有效，所以不能直接把调用者的栈缓冲传进去；
 *   3) 忙时返回 PORT_ERR_IO（契约只允许 OK/PARAM/IO），或在
 *      HAL_UART_TxCpltCallback 里清忙标志后由调用者重试；
 *   4) DMA 只把 CPU 让出来，115200 下 60 字节仍然要 5.2 ms 线速时间。
 */
uint8_t port_send_frame(const uint8_t *buf, uint16_t len)
{
    uint32_t timeout_ms;
    HAL_StatusTypeDef st;

    /* 契约：指针为空或 len 为 0 都算参数非法。 */
    if ((buf == 0) || (len == 0u)) {
        return PORT_ERR_PARAM;
    }

    /* 8N1 每字节 10 bit：传输时间(ms) = len*10*1000/baud。 */
    timeout_ms = PORT_UART_TX_MARGIN_MS +
                 ((uint32_t)len * 10u * 1000u) / PORT_UART_BAUD;

    /* HAL 的发送接口没有 const 修饰，这里显式去 const；HAL 只读这块内存。 */
    st = HAL_UART_Transmit(&huart2, (uint8_t *)(void *)buf, len, timeout_ms);

    /* 契约只定义了 OK / PARAM / IO，发送失败一律归到 PORT_ERR_IO。 */
    return (st == HAL_OK) ? PORT_OK : PORT_ERR_IO;
}

/**
 * @brief 毫秒计数，来自 SysTick。
 *
 * 需要把 port_systick_tick() 挂进 SysTick_Handler（默认每 1 ms 一次），
 * 否则本函数恒为 0，port_adc_wait 会立刻超时。接入方法见 README。
 */
uint32_t port_millis(void)
{
    return s_ms;
}

/**
 * @brief SysTick 中断里调用：毫秒计数加一。
 *
 * 该函数本身不注册中断；由 stm32f4xx_it.c 的 SysTick_Handler 调用，
 * 或在 PORT_SYSTICK_OWNS_HANDLER=1 时由本文件定义的 Handler 调用。
 */
void port_systick_tick(void)
{
    s_ms++;
}

#if (PORT_SYSTICK_OWNS_HANDLER == 1)
/**
 * @brief 由本层接管 SysTick_Handler（仅在宏为 1 时编译）。
 *
 * 同时调用 HAL_IncTick()，保证 HAL_UART_Transmit 等超时机制正常工作。
 * 若 CubeMX 的 stm32f4xx_it.c 里已有同名函数，必须删掉那一个，否则重复定义。
 */
void SysTick_Handler(void)
{
    HAL_IncTick();
    port_systick_tick();
}
#endif

/* ------------------------------------------------------------------------- */
/* HAL 回调                                                                   */
/* ------------------------------------------------------------------------- */

/**
 * @brief DMA 搬运完成回调（两片 ADC 各自调用一次）。
 *
 * 只置标志，不做数据搬运/换算，避免在中断里做浮点循环。
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        s_done_in = 1u;
    } else if (hadc->Instance == ADC2) {
        s_done_out = 1u;
    } else {
        /* 其它 ADC 不归本层管，忽略。 */
    }
}

/**
 * @brief ADC/DMA 错误回调：置错误标志，由 port_adc_wait 返回 PORT_ERR_IO。
 */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    s_adc_error = 1u;
}
