/**
 * @file    port_csv.h
 * @brief   PC 仿真移植层：两列 CSV 读入、结果 CSV 写出
 *
 * 本层只用于 PC 仿真与验证，允许使用 stdio.h 等标准库；
 * 算法层 alg/ 不依赖本层，移植到单片机时只需替换本层。
 */

#ifndef PORT_CSV_H
#define PORT_CSV_H

#include <stdint.h>

#include "et_types.h"

/* ------------------------------ 返回码 ------------------------------ */

#define PORT_CSV_OK          0   /**< 成功 */
#define PORT_CSV_ERR_ARG    (-1) /**< 参数非法（空指针、容量为 0 等） */
#define PORT_CSV_ERR_OPEN   (-2) /**< 文件打开失败 */
#define PORT_CSV_ERR_FORMAT (-3) /**< 数据行格式错误（首个非数据行允许作表头） */
#define PORT_CSV_ERR_CAP    (-4) /**< 数据行数超过缓冲区容量 */
#define PORT_CSV_ERR_EMPTY  (-5) /**< 文件为空或没有有效数据行 */

/**
 * @brief  读取两列 CSV：第 1 列输入信号，第 2 列输出信号
 *
 * 格式约定：
 *   - 每行两个浮点数，用逗号、分号、制表符或空格分隔；
 *   - 空行、以 '#' 或 ';' 开头的注释行自动跳过；
 *   - 第一个非空非注释行若解析不出两个数，则视为表头跳过（如 "in,out"）；
 *   - 支持 UTF-8 BOM；每行最长 512 字节。
 *
 * @param  path     [in]  CSV 文件路径
 * @param  buf_in   [out] 输入信号缓冲区，容量 cap，信号单位
 * @param  buf_out  [out] 输出信号缓冲区，容量 cap，信号单位
 * @param  cap      [in]  每个缓冲区的最大元素个数（一般传 ET_MAX_N）
 * @param  out_n    [out] 实际读到的采样点数
 *
 * @return PORT_CSV_OK(0) 成功；
 *         PORT_CSV_ERR_ARG(-1) 参数非法；
 *         PORT_CSV_ERR_OPEN(-2) 打开文件失败；
 *         PORT_CSV_ERR_FORMAT(-3) 数据行格式错误；
 *         PORT_CSV_ERR_CAP(-4) 数据行数超过容量；
 *         PORT_CSV_ERR_EMPTY(-5) 没有有效数据行。
 */
int port_csv_read_2col(const char *path, float *buf_in, float *buf_out,
                       uint32_t cap, uint32_t *out_n);

/**
 * @brief  把本次配置与处理结果写成一行 CSV（首行为表头，覆盖写）
 *
 * @param  path [in] 输出 CSV 文件路径
 * @param  cfg  [in] 本次处理配置
 * @param  res  [in] 处理结果
 * @param  seq  [in] 结果帧序号（与 et_pack_frame 使用的序号一致）
 *
 * @return PORT_CSV_OK(0) 成功；
 *         PORT_CSV_ERR_ARG(-1) 参数非法；
 *         PORT_CSV_ERR_OPEN(-2) 打开或写入失败。
 */
int port_csv_write_result(const char *path, const et_config_t *cfg,
                          const et_result_t *res, uint16_t seq);

#endif /* PORT_CSV_H */
