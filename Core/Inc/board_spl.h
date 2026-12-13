/**
 * @file    board_spl.h
 * @brief   板级初始化与 ADC 采集接口（SPL 没有句柄，全部用外设基址）
 *
 * 分工：
 *   board_init()      上电初始化（时钟、GPIO、DMA、ADC、TIM2、USART2、NVIC、SysTick）
 *   board_adc_start() 启动一轮 n 点双路采集
 *   board_adc_stop()  停触发源与两路 DMA
 *   完成标志 g_board_adc_done 由 DMA2_Stream0_IRQHandler 置位
 *
 * 采样率公式：fs = 84 MHz / (PSC + 1) / (ARR + 1)，PSC 固定 0。
 * 默认 ARR = 26249 -> fs = 84e6 / 26250 = 3200 Hz（对应 port.h 的 PORT_FS_MIN_HZ）。
 */
#ifndef __BOARD_SPL_H
#define __BOARD_SPL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 双路原始码缓冲长度上限（每路 uint16_t，共 2 x 4096 x 2 B = 16 KB） */
#define BOARD_ADC_MAX_SAMPLES   4096u
#define BOARD_TIM2_ARR_DEFAULT  26249u

/* --------------------------- 初始化 -------------------------------- */
void board_init(void);

/* ----------------------- 采集中间状态（中断改写） ------------------- */
extern volatile uint8_t  g_board_adc_done;      /* 1 = ADC1 这一轮采完 */
extern volatile uint8_t  g_board_adc2_done;     /* 1 = ADC2 这一轮采完 */
extern volatile uint8_t  g_board_adc_error;     /* 1 = DMA 传输出错 */
extern volatile uint32_t g_board_adc_irq_count; /* DMA2_Stream0 完成中断次数 */

/* --------------------------- 采集控制 ------------------------------ */
/* 返回 0 成功；1 参数非法（n 为 0 或超过 BOARD_ADC_MAX_SAMPLES） */
uint8_t  board_adc_start(uint32_t n);
void     board_adc_stop(void);
uint32_t board_adc_count(void);                  /* 本轮点数为 n，未启动为 0 */
const uint16_t *board_adc1_raw(void);            /* ADC1(PA0) 原始码，长度 n */
const uint16_t *board_adc2_raw(void);            /* ADC2(PA1) 原始码，长度 n */

/* --------------------------- 采样率 -------------------------------- */
/* 写 TIM2 的 ARR（周期 = ARR + 1），写之前会自动停 TIM2 */
void     board_tim2_set_arr(uint32_t arr);
uint32_t board_tim2_get_arr(void);

/* ----------------------------- 状态灯 ------------------------------ */
void board_led_on(void);
void board_led_off(void);
void board_led_toggle(void);

#ifdef __cplusplus
}
#endif

#endif /* __BOARD_SPL_H */
