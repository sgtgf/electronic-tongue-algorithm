/**
 * @file    delay.c
 * @brief   毫秒延时与毫秒计数（基于 SysTick 中断里的 g_board_ms_tick）
 */
#include "delay.h"
#include "main.h"

uint32_t board_millis(void)
{
    return g_board_ms_tick;
}

/**
 * @brief  阻塞延时 ms 毫秒。
 *
 * 用无符号减法做差，g_board_ms_tick 回绕时仍然正确。
 * 中断被长时间关闭时本函数会一直等下去——这是设计前提（SysTick 必须活着）。
 */
void delay_ms(uint32_t ms)
{
    uint32_t start = g_board_ms_tick;

    while ((uint32_t)(g_board_ms_tick - start) < ms)
    {
        __NOP();
    }
}
