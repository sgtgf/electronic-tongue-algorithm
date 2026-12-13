/**
 * @file    main.c
 * @brief   电子舌固件入口（STM32F446RE + SPL）
 *
 * 启动顺序：
 *   启动文件 Reset_Handler -> SystemInit()（时钟/FPU/向量表）
 *   -> __main（散加载，初始化 .data/.bss）-> main()
 *   -> board_init()（外设全套初始化 + SysTick 1 ms）
 *   -> port_init()（平台层自检与启动，只做校验）
 *   -> while (1) { et_fw_run(); delay_ms(10); }
 *
 * 本文件不定义其它入口，也不碰算法层；et_fw_run() 的签名见 app/app_fw_main.h。
 */
#include "main.h"
#include "board_spl.h"
#include "delay.h"
#include "port.h"
#include "app_fw_main.h"

int main(void)
{
    board_init();

    if (port_init() != PORT_OK)
    {
        Error_Handler();
    }

    while (1)
    {
        (void)et_fw_run();          /* 跑一轮：采集 -> 拟合 -> 上报 */
        delay_ms(10u);
    }
}

/**
 * @brief  致命错误处理：关中断，LD2 快闪，不返回。
 *
 * 不用 delay_ms()：SysTick 可能还没起来（例如 SysTick_Config 失败）。
 */
void Error_Handler(void)
{
    volatile uint32_t i;

    __disable_irq();

    while (1)
    {
        LED_TOGGLE();
        for (i = 0u; i < 400000u; i++)
        {
        }
    }
}
