/**
 * @file    app_fw_main.h
 * @brief   电子舌固件主流程对外接口：主流程返回码 + et_fw_run()
 *
 * 本头文件只依赖 <stdint.h>：不引用厂商头文件，也不依赖 port/ 与 alg/。
 * 上层（CubeMX 生成的 main.c、RTOS 任务、串口命令解析）只要包含它就能：
 *   1) 用 ET_FW_ERR_* 判断"这一轮断在哪一段"；
 *   2) 调 et_fw_run() 跑一轮（或按 ET_FW_LOOP 循环跑）。
 *
 * 编译开关：
 *   ET_FW_LOOP   = 0（默认）：et_fw_run() 跑一轮就返回，返回码 = 主流程错误码；
 *                = 1：et_fw_run() 无限循环，某轮出错才带着错误码返回。
 *   ET_FW_NO_MAIN：不定义 int main(void)。与 CubeMX/Keil 工程的 main 链接时
 *                必须定义，否则两个 main 重复定义。
 */

#ifndef APP_FW_MAIN_H
#define APP_FW_MAIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------ 主流程返回码 ------------------------------ */

/** 一轮流程成功 */
#define ET_FW_OK             0u

/* 失败时既写入结果帧的 status 字节（偏移 3），也作为 et_fw_run() 的返回值。 */

#define ET_FW_ERR_INIT       1u  /**< port_init 失败 */
#define ET_FW_ERR_RATE       2u  /**< port_adc_set_rate 失败或未回填实际采样率 */
#define ET_FW_ERR_START      3u  /**< port_adc_start 失败 */
#define ET_FW_ERR_WAIT       4u  /**< port_adc_wait 失败或点数不符 */
#define ET_FW_ERR_EST        5u  /**< et_estimate_freq 失败 */
#define ET_FW_ERR_REFINE     6u  /**< et_refine_freq 失败 */
#define ET_FW_ERR_RANGE      7u  /**< 估出的频率超出 100 Hz~10 kHz（含 0.1% 边界余量） */
#define ET_FW_ERR_PROCESS    8u  /**< et_process 失败 */
#define ET_FW_ERR_PACK       9u  /**< et_pack_frame 失败 */
#define ET_FW_ERR_SEND       10u /**< port_send_frame 失败 */
#define ET_FW_ERR_CLIP       11u /**< 前端削顶：端点码/近轨点/等码平台任一类超过 n/100 */

#ifndef ET_FW_LOOP
#define ET_FW_LOOP 0
#endif

/**
 * @brief  跑固件主流程
 *
 * ET_FW_LOOP = 0：执行一轮 粗采 -> 估频 -> 细化 -> 精采 -> 拟合 -> 打包 -> 发送，
 *                 返回该轮的错误码（ET_FW_OK 表示成功）。
 * ET_FW_LOOP = 1：反复执行上面的单轮流程，某一轮返回非 0 错误码时带着它退出。
 *
 * 失败的那一轮已经先发过一帧 status = 错误码的空结果帧，返回值与帧里的
 * status 是同一个值。本函数不可重入（内部有帧序号状态），也不可在中断里调用。
 *
 * @return ET_FW_OK(0) 成功；其余见上面的 ET_FW_ERR_* 定义。
 */
int et_fw_run(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_FW_MAIN_H */
