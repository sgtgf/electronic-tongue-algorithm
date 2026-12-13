/**
 * @file    stm32f4xx_conf.h
 * @brief   SPL 模块裁剪配置：只包含本工程用到的外设驱动
 *
 * 用法：工程宏里定义 USE_STDPERIPH_DRIVER，SPL 的 stm32f4xx.h 会在末尾
 * 包含本文件，本文件再把具体外设头拉进来。
 * 本文件不包含任何 stm32f4xx_hal*.h（本工程不用 HAL）。
 */
#ifndef __STM32F4xx_CONF_H
#define __STM32F4xx_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

/* 调试期可打开断言；发布时保持注释 */
/* #define USE_FULL_ASSERT    1 */

#ifdef USE_FULL_ASSERT
  void assert_failed(uint8_t *file, uint32_t line);
  #define assert_param(expr) ((expr) ? (void)0 : assert_failed((uint8_t *)__FILE__, __LINE__))
#else
  #define assert_param(expr) ((void)0)
#endif

/* ---- 本工程实际使用的外设模块 ---- */
#include "stm32f4xx_adc.h"
#include "stm32f4xx_dma.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_tim.h"
#include "stm32f4xx_usart.h"
#include "misc.h"

#ifdef __cplusplus
}
#endif

#endif /* __STM32F4xx_CONF_H */
