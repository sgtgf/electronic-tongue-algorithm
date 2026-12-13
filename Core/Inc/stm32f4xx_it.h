/**
 * @file    stm32f4xx_it.h
 * @brief   中断服务函数声明（Cortex-M4 内核异常 + 本工程用到的外设中断）
 *
 * 这里只声明本工程真的实现了的中断；其余外设中断由启动文件里的
 * 弱定义统一兜底，不会链接失败。
 */
#ifndef __STM32F4xx_IT_H
#define __STM32F4xx_IT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Cortex-M4 内核异常 */
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void SVC_Handler(void);
void DebugMon_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);

/* 本工程外设中断 */
void DMA2_Stream0_IRQHandler(void);   /* ADC1 数据流：一轮采完 */
void DMA2_Stream2_IRQHandler(void);   /* ADC2 数据流：一轮采完 */

#ifdef __cplusplus
}
#endif

#endif /* __STM32F4xx_IT_H */
