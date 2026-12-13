/**
 * @file    main.h
 * @brief   电子舌固件 Core 层公共定义（STM32F446RE，Nucleo-F446RE）
 *
 * 本工程用 ST 标准外设库（SPL）V1.8.0，不用 HAL：
 *   - 外设初始化：Core/Src/board_spl.c
 *   - 中断入口：  Core/Src/stm32f4xx_it.c
 *   - 毫秒延时：  Core/Src/delay.c
 *
 * 时钟事实（SystemInit 建立）：
 *   HSE 8 MHz -> PLL(M=8, N=336, P=2, Q=7) -> SYSCLK 168 MHz
 *   AHB = 168 MHz，APB1 = 42 MHz，APB2 = 84 MHz
 *   TIM2 挂在 APB1：APB1 分频不为 1 时定时器时钟翻倍 -> 84 MHz
 */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include <stdint.h>

/* ------------------------------ 板卡事实 ------------------------------ */
#define BOARD_MCU_NAME          "STM32F446RE"
#define BOARD_BOARD_NAME        "Nucleo-F446RE"

#define BOARD_HSE_HZ            8000000u
#define BOARD_SYSCLK_HZ         168000000u
#define BOARD_AHB_HZ            168000000u
#define BOARD_APB1_HZ           42000000u
#define BOARD_APB2_HZ           84000000u
#define BOARD_TIM2_CLK_HZ       84000000u

/* --------------------------- 状态灯 LD2 ------------------------------- */
/* Nucleo-F446RE 的 LD2 接 PA5，高电平点亮。 */
#define LED_GPIO_PORT           GPIOA
#define LED_GPIO_PIN            GPIO_Pin_5
#define LED_ON()                GPIO_SetBits(LED_GPIO_PORT, LED_GPIO_PIN)
#define LED_OFF()               GPIO_ResetBits(LED_GPIO_PORT, LED_GPIO_PIN)
#define LED_TOGGLE()            GPIO_ToggleBits(LED_GPIO_PORT, LED_GPIO_PIN)

/* --------------------------- 弱符号宏 -------------------------------- */
/* ARMCC(5) 认 __weak；armclang/GCC 走 __attribute__((weak))。 */
#if defined(__CC_ARM)
  #define BOARD_WEAK            __weak
#elif defined(__GNUC__)
  #define BOARD_WEAK            __attribute__((weak))
#else
  #define BOARD_WEAK
#endif

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
