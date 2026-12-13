/**
 * @file    system_stm32f4xx.c
 * @brief   STM32F446 系统与时钟初始化（按参考手册自写，不复制 ST 模板）
 *
 * 启动文件 Reset_Handler 先调 SystemInit()，再进 __main()。
 *
 * 时钟树：
 *   HSE 8 MHz -> /M(8) = 1 MHz 参考 -> xN(336) = 336 MHz VCO
 *             -> /P(2) = 168 MHz SYSCLK
 *             -> /Q(7) = 48 MHz（USB/SDIO 用，本工程暂不用）
 *   AHB /1 = 168 MHz，APB1 /4 = 42 MHz，APB2 /2 = 84 MHz
 *   TIM2 在 APB1 上，定时器时钟 = 2 x 42 = 84 MHz
 *
 * 注意：本文件在 __main 的散加载之前运行，.data/.bss 还没初始化，
 * 所以这里只碰寄存器和局部变量，不改任何带初值的全局量。
 * SystemCoreClock 由 board_init() 里的 SystemCoreClockUpdate() 在散加载之后校准，
 * 这样 HSE 起不来退到 HSI 时，SysTick 也不会算错。
 */
#include "stm32f4xx.h"

/* ------------------------------ 参数 ------------------------------ */
#define PLL_M_VALUE             8u          /* 8 MHz / 8 = 1 MHz */
#define PLL_N_VALUE             336u        /* 1 MHz x 336 = 336 MHz */
#define PLL_P_VALUE             2u          /* 336 / 2 = 168 MHz */
#define PLL_Q_VALUE             7u          /* 336 / 7 = 48 MHz */

#define PLLM_SHIFT              0u
#define PLLN_SHIFT              6u
#define PLLP_SHIFT              16u
#define PLLQ_SHIFT              24u

#define CORE_HSE_TIMEOUT     0x00050000u
#define CORE_PLL_TIMEOUT     0x00050000u
#define CORE_SWS_TIMEOUT             0x00050000u

#define VECT_TAB_OFFSET         0x00000000u

/* ---------------------------- 全局量 ------------------------------ */
/* 复位后的目标值；实际值由 SystemCoreClockUpdate() 在 board_init 里校准。 */
uint32_t SystemCoreClock = 168000000u;

const uint8_t AHBPrescTable[16] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 1u, 2u, 3u, 4u, 6u, 7u, 8u, 9u};
const uint8_t APBPrescTable[8]  = {0u, 0u, 0u, 0u, 1u, 2u, 3u, 4u};

static void SetSysClock(void);

/* --------------------------- 对外函数 ----------------------------- */
/**
 * @brief  系统初始化：FPU、向量表、时钟树。由启动文件在 __main 之前调用。
 */
void SystemInit(void)
{
    /* 1) 使能 FPU：CP10/CP11 全访问，之后才能执行单精度指令 */
    SCB->CPACR |= ((3uL << (10u * 2u)) | (3uL << (11u * 2u)));

    /* 2) 向量表基址：默认 Flash 起始；做 IAP 时改 VECT_TAB_OFFSET */
    SCB->VTOR = FLASH_BASE | VECT_TAB_OFFSET;

    /* 3) 时钟树 */
    SetSysClock();

    /* 4) 保证上面的寄存器写对后续取指/数据访问可见 */
    __DSB();
    __ISB();
}

/**
 * @brief  按当前 RCC 寄存器重算 SystemCoreClock（SYSCLK，不含 AHB 分频）。
 *
 * 公式：SYSCLK = (PLL 输入 / M) x N / P；PLL 输入由 PLLSRC 选 HSE 或 HSI。
 * 若当前不是 PLL 输出，则直接取 HSE/HSI 频率。
 */
void SystemCoreClockUpdate(void)
{
    uint32_t tmp;
    uint32_t pllm;
    uint32_t plln;
    uint32_t pllp;

    tmp = RCC->CFGR & RCC_CFGR_SWS;

    switch (tmp)
    {
    case RCC_CFGR_SWS_HSE:
        SystemCoreClock = HSE_VALUE;
        break;

    case RCC_CFGR_SWS_HSI:
        SystemCoreClock = HSI_VALUE;
        break;

    case RCC_CFGR_SWS_PLL:
        pllm = RCC->PLLCFGR & RCC_PLLCFGR_PLLM;
        if (pllm == 0u)
        {
            pllm = 1u;                      /* 防除零；正常配置不会为 0 */
        }
        if ((RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) == RCC_PLLCFGR_PLLSRC_HSE)
        {
            tmp = HSE_VALUE / pllm;
        }
        else
        {
            tmp = HSI_VALUE / pllm;
        }
        plln = (RCC->PLLCFGR & RCC_PLLCFGR_PLLN) >> PLLN_SHIFT;
        pllp = (((RCC->PLLCFGR & RCC_PLLCFGR_PLLP) >> PLLP_SHIFT) + 1u) * 2u;
        SystemCoreClock = (tmp * plln) / pllp;
        break;

    default:
        SystemCoreClock = HSI_VALUE;
        break;
    }

    /* AHB 分频 */
    tmp = (RCC->CFGR & RCC_CFGR_HPRE) >> 4;
    SystemCoreClock >>= AHBPrescTable[tmp & 0x0Fu];

    /* APB1 分频（APB2 分频不影响 SystemCoreClock，只影响外设时钟） */
    tmp = (RCC->CFGR & RCC_CFGR_PPRE1) >> 10;
    SystemCoreClock >>= APBPrescTable[tmp & 0x07u];
}

/**
 * @brief  建立 168 MHz 时钟；HSE 或 PLL 起不来时保持 HSI 16 MHz 直通。
 *
 * 失败不在这里死等：SystemCoreClockUpdate() 会按实际寄存器算出频率，
 * 系统仍能以 16 MHz 运行（采样率会变，port 层用实际值算即可）。
 */
static void SetSysClock(void)
{
    uint32_t timeout;

    /* 1) 开 HSE 并等就绪 */
    RCC->CR |= RCC_CR_HSEON;
    timeout = 0u;
    while (((RCC->CR & RCC_CR_HSERDY) == 0u) && (timeout < CORE_HSE_TIMEOUT))
    {
        timeout++;
    }
    if ((RCC->CR & RCC_CR_HSERDY) == 0u)
    {
        RCC->CR &= ~RCC_CR_HSEON;           /* 关掉，别让 PLL 参考悬空 */
        return;                             /* 继续跑 HSI 16 MHz */
    }

    /* 2) 先把总线分频设好：AHB /1，APB1 /4，APB2 /2（此时还在 HSI 16 MHz） */
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    RCC->CFGR |= (RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2);

    /* 3) PLL：M=8，N=336，P=2，Q=7，参考源 HSE */
    RCC->PLLCFGR = (PLL_M_VALUE << PLLM_SHIFT)
                 | (PLL_N_VALUE << PLLN_SHIFT)
                 | (((PLL_P_VALUE / 2u) - 1u) << PLLP_SHIFT)
                 | RCC_PLLCFGR_PLLSRC_HSE
                 | (PLL_Q_VALUE << PLLQ_SHIFT);

    /* 4) 开 PLL 并等锁定 */
    RCC->CR |= RCC_CR_PLLON;
    timeout = 0u;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0u) && (timeout < CORE_PLL_TIMEOUT))
    {
        timeout++;
    }
    if ((RCC->CR & RCC_CR_PLLRDY) == 0u)
    {
        RCC->CR &= ~RCC_CR_PLLON;
        return;                             /* 继续跑 HSI 16 MHz */
    }

    /* 5) 168 MHz 需要 5 个等待周期（2.7~3.6 V：150 MHz < HCLK <= 180 MHz） */
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    /* 6) 切 SYSCLK 到 PLL，确认切换成功 */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    timeout = 0u;
    while (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) && (timeout < CORE_SWS_TIMEOUT))
    {
        timeout++;
    }
    if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
    {
        RCC->CFGR &= ~RCC_CFGR_SW;          /* 退回 HSI */
        FLASH->ACR = FLASH_ACR_LATENCY_0WS;
    }
}
