/**
 * @file    stm32f4xx_it.c
 * @brief   中断服务函数（SysTick、两路 ADC DMA、HardFault）
 *
 * SysTick 每 1 ms 一次：
 *   1) g_board_ms_tick 加一（Core 层的毫秒时基，delay_ms/board_millis 用）
 *   2) 调 port_systick_tick()（平台层的毫秒计数钩子，port_millis 用）
 * 这里给 port_systick_tick() 一个弱定义：平台层给出强定义时会自动覆盖，
 * 平台层还没接上时也不会链接失败。
 *
 * DMA 流映射（F446 的 DMA 请求表）：
 *   ADC1 -> DMA2_Stream0，Channel 0
 *   ADC2 -> DMA2_Stream2，Channel 1（ADC2 只映射到 Stream2/Stream3 的 Channel1；
 *           Stream4/Channel0 是 ADC1 的第二条请求线，接不了 ADC2）
 */
#include "main.h"
#include "stm32f4xx_it.h"
#include "board_spl.h"
#include "delay.h"

/* 开机以来的毫秒数（1 ms 中断累加，49.7 天回绕一次） */
volatile uint32_t g_board_ms_tick = 0u;

/* 平台层钩子：弱定义兜底，见文件头说明 */
BOARD_WEAK void port_systick_tick(void)
{
}

/**
 * @brief  SysTick 中断：1 ms 时基。
 */
void SysTick_Handler(void)
{
    g_board_ms_tick++;
    port_systick_tick();
}

/**
 * @brief  DMA2 Stream0（ADC1）中断：传输完成时停 TIM2 并置"本轮采完"标志。
 *
 * 只停触发源，不在这里关 ADC2 的流：最后一个同步转换对可能还在路上，
 * 关早了会丢 ADC2 的最后一个点；ADC2 的流采满后自己完成并置标志。
 */
void DMA2_Stream0_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA2_Stream0, DMA_IT_TCIF0) != RESET)
    {
        DMA_ClearITPendingBit(DMA2_Stream0, DMA_IT_TCIF0);
        TIM_Cmd(TIM2, DISABLE);
        g_board_adc_done = 1u;
        g_board_adc_irq_count++;
    }

    if (DMA_GetITStatus(DMA2_Stream0, DMA_IT_TEIF0) != RESET)
    {
        DMA_ClearITPendingBit(DMA2_Stream0, DMA_IT_TEIF0);
        g_board_adc_error = 1u;
    }
}

/**
 * @brief  DMA2 Stream2（ADC2）中断：置 ADC2 完成标志；出错时置错误标志。
 */
void DMA2_Stream2_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA2_Stream2, DMA_IT_TCIF2) != RESET)
    {
        DMA_ClearITPendingBit(DMA2_Stream2, DMA_IT_TCIF2);
        g_board_adc2_done = 1u;
    }

    if (DMA_GetITStatus(DMA2_Stream2, DMA_IT_TEIF2) != RESET)
    {
        DMA_ClearITPendingBit(DMA2_Stream2, DMA_IT_TEIF2);
        g_board_adc_error = 1u;
    }
}

/**
 * @brief  硬件错误：停机。调试时在此下断点，看 LR/PSP/MSP 与 SCB->CFSR/HFSR。
 */
void HardFault_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}
