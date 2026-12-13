/**
 * @file    delay.h
 * @brief   毫秒延时（基于 SysTick 1 ms 计数，不依赖 HAL_Delay）
 *
 * 前提：board_init() 里已经用 SysTick_Config() 起了 1 ms 中断。
 * 在 board_init() 之前调用会死等。
 */
#ifndef __DELAY_H
#define __DELAY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 1 ms 中断里累加的毫秒数（定义在 stm32f4xx_it.c） */
extern volatile uint32_t g_board_ms_tick;

/** @brief 开机以来的毫秒数（回绕安全，49.7 天一圈）。 */
uint32_t board_millis(void);

/** @brief 阻塞延时 ms 毫秒（ms=0 立即返回）。 */
void delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* __DELAY_H */
