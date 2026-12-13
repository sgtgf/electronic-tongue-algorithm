/**
 * @file    port.h
 * @brief   电子舌固件平台移植契约（算法与硬件之间唯一的接口）
 *
 * 设计原则：
 *   - alg/ 只依赖标准 C（stdint.h / math.h / string.h），不引用本文件；
 *   - app/app_fw_main.c 只通过本文件的 6 个必备函数（+1 个可选削顶统计）访问硬件；
 *   - 换 MCU 时只重写本文件的实现（如 port/stm32f446/port_stm32.c），
 *     alg/ 与 app/app_fw_main.c 一行不改。
 *
 * 一次完整"采集 -> 处理 -> 上报"的调用顺序（严格按此顺序，不得打乱）：
 *
 *   1) port_init()                                 上电初始化一次
 *   2) port_adc_set_rate(target_hz, &actual_hz)    设定本次采样率并回填实际值
 *   3) port_adc_start(n)                           启动 n 点双通道同步采集
 *   4) port_adc_wait(timeout_ms, &in, &out, &n)    阻塞等待采集完成
 *   5) 算法处理（et_estimate_freq / et_refine_freq / et_process 等）
 *   6) port_send_frame(buf, len)                   上报 60 字节结果帧
 *
 *   2)~4) 构成一次"采集事务"，每轮至少执行一次。固件主流程先做粗采
 *   （目标 64000 Hz、4096 点）估频，再做精采（目标 32*f0、1024 点）拟合，
 *   所以一轮里 2)~4) 会连续执行两遍，第二遍必须先调 set_rate 再 start。
 *
 * 缓冲所有权与有效期：
 *   - 采样缓冲由移植层自己静态分配并维护，本契约不要求调用者提供缓冲；
 *   - port_adc_wait 通过 in/out 返回指向移植层内部缓冲的只读指针；
 *     调用者只读，不得释放、不得改写、不得保存到下一次采集之后；
 *   - 指针有效期到"下一次 port_adc_start"或"下一次 port_init"为止，
 *     超过这个时点再解引用属于未定义行为（数据可能已被新采集覆盖）；
 *   - 两个通道长度相同，都是本次 port_adc_start 的 n；若硬件实际少采，
 *     必须在 *n 里如实回填，算法按回填值计算。
 *
 * 不可重入：
 *   本层全部函数共用同一套静态缓冲与状态机，不支持中断/多任务并发调用，
 *   只能在一个上下文（主循环）里顺序调用；不要在 ISR 里调用。
 *
 * 时间单位：
 *   timeout_ms 与 port_millis 的单位都是毫秒。port_millis 为自 port_init 起
 *   单调递增的毫秒计数（允许回绕，回绕周期 >= 49 天）。
 *
 * actual_hz 回填语义：
 *   采样率由定时器时钟分频得到，实际值 = 定时器时钟 / 分频系数；
 *   分频系数只能取整数，所以 actual_hz 一般不等于 target_hz
 *   （例：84 MHz 定时器时钟、目标 64000 Hz 时分频 1313，实得 63975.63 Hz，
 *    偏 -0.038%）。时钟口径统一按 F446 的 168 MHz 时钟树：APB1 = 42 MHz，
 *   定时器倍频 x2，TIM2 计数时钟 84 MHz。
 *   后续所有涉及频率的计算（et_estimate_freq 的 fs、et_process 的 cfg.fs）
 *   必须使用回填的 actual_hz，不得使用 target_hz，否则相位误差随点数线性增长。
 *   若移植层无法回填（不知道真实值），必须返回 PORT_ERR_PARAM 而不是假装返回目标值。
 */

#ifndef PORT_H
#define PORT_H

#include <stdint.h>

/* ------------------------------ 返回码 ------------------------------ */

#define PORT_OK          0u /**< 成功 */
#define PORT_ERR_PARAM   1u /**< 参数非法（空指针、频率 <= 0、点数越界、超过硬件能力等） */
#define PORT_ERR_BUSY    2u /**< 状态冲突（上一次采集尚未取走数据就再次 start/set_rate） */
#define PORT_ERR_TIMEOUT 3u /**< 等待超时（timeout_ms 内没有采完） */
#define PORT_ERR_IO      4u /**< 器件/总线错误（ADC、DMA、串口等外设报错） */

/* ------------------------------ 容量上限 ------------------------------ */

/**
 * 单次采集允许的最大采样点数。
 * port_adc_start 收到 n > PORT_MAX_SAMPLES 时必须返回 PORT_ERR_PARAM，
 * 不得越界写自己的缓冲。该值必须 >= 算法层 ET_MAX_N（默认 4096），
 * 否则粗采的 4096 点无法一次采完。
 */
#ifndef PORT_MAX_SAMPLES
#define PORT_MAX_SAMPLES 4096u
#endif

/* ------------------------------ 采样率范围 ------------------------------ */

/**
 * 平台支持的采样率范围，Hz。
 *
 * 契约：port_adc_set_rate 的目标值必须落在 [PORT_FS_MIN_HZ, PORT_FS_MAX_HZ]
 * 内，越界返回 PORT_ERR_PARAM。默认值对应"每周期 32 点、激励 100 Hz~10 kHz"：
 * 100 Hz 时精采目标 32*100 = 3200 Hz 正好压在下边界上，所以上层在按
 * 32*f_in 算精采采样率后必须把目标钳进这个区间，不能指望边界值刚好命中。
 *
 * 移植层可以在自己的 cfg 头里先定义同名宏覆盖（本文件用 #ifndef 保护），
 * 覆盖时必须保证上下层看到的是同一个数。
 */
#ifndef PORT_FS_MIN_HZ
#define PORT_FS_MIN_HZ 3200.0f
#endif
#ifndef PORT_FS_MAX_HZ
#define PORT_FS_MAX_HZ 320000.0f
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  平台初始化：时钟、ADC、DMA、定时器、串口等外设一次性初始化
 *
 * 调用时机：上电后、任何其他 port_* 之前。可重复调用（幂等），但在有采集
 * 正在进行时调用会丢弃该次采集数据。
 *
 * @return PORT_OK 成功；PORT_ERR_IO 外设初始化失败。
 */
uint8_t port_init(void);

/**
 * @brief  设定采样率（通过定时器分频），并回填实际采样率
 *
 * 调用时机：每次 port_adc_start 之前调用一次；不调用则沿用上一次的采样率。
 * 有采集尚未被 port_adc_wait 取走数据时返回 PORT_ERR_BUSY。
 *
 * @param  target_hz [in]  目标采样率，Hz，必须 > 0
 * @param  actual_hz [out] 实际采样率，Hz，必须非空；由定时器时钟与整数分频决定，
 *                         可能不等于 target_hz（见文件头说明）
 *
 * @return PORT_OK 成功；PORT_ERR_PARAM 参数非法或目标频率超出定时器能力；
 *         PORT_ERR_BUSY 上一次采集尚未取走。
 */
uint8_t port_adc_set_rate(float target_hz, float *actual_hz);

/**
 * @brief  启动一次 n 点双通道同步采集（DMA 搬运，函数立即返回）
 *
 * 采样率由最近一次 port_adc_set_rate 决定。n 必须 1..PORT_MAX_SAMPLES。
 * 采完之前调用 port_adc_wait 会按 timeout_ms 等待。
 *
 * @param  n [in] 采样点数
 *
 * @return PORT_OK 成功；PORT_ERR_PARAM 点数非法；PORT_ERR_BUSY 上一次采集尚未取走。
 */
uint8_t port_adc_start(uint32_t n);

/**
 * @brief  等待最近一次采集完成，并交出两个通道的只读指针
 *
 * 语义：
 *   - 采集已完成时立即返回，不阻塞；
 *   - 未完成时最多等待 timeout_ms 毫秒；timeout_ms 为 0 表示不等待；
 *   - 超时返回 PORT_ERR_TIMEOUT，此时不修改 in/out/n 指向的内容。
 *
 * @param  timeout_ms [in]  等待超时，毫秒
 * @param  in         [out] 输入通道缓冲首地址（移植层内部缓冲，只读，不可释放）
 * @param  out        [out] 输出通道缓冲首地址（同上）
 * @param  n          [out] 本次实际采样点数（一般等于 port_adc_start 的 n）
 *
 * @return PORT_OK 成功；PORT_ERR_PARAM 任一指针为空；
 *         PORT_ERR_BUSY 还没有调用过 port_adc_start；
 *         PORT_ERR_TIMEOUT 等待超时；PORT_ERR_IO 采集过程中外设报错。
 */
uint8_t port_adc_wait(uint32_t timeout_ms, const float **in, const float **out, uint32_t *n);

/**
 * @brief  发送一帧结果数据（串口/USB/无线，由移植层决定）
 *
 * 契约：要么整帧发完再返回 PORT_OK，要么返回错误码，不做部分发送的语义。
 * 阻塞式实现，调用期间不得触发新的采集。
 *
 * @param  buf [in] 待发送数据首地址
 * @param  len [in] 字节数（固件主流程发 60 字节结果帧）
 *
 * @return PORT_OK 成功；PORT_ERR_PARAM 指针为空或 len 为 0；PORT_ERR_IO 发送失败。
 */
uint8_t port_send_frame(const uint8_t *buf, uint16_t len);

/**
 * @brief  读取毫秒计时（自 port_init 起单调递增，可回绕）
 *
 * 用途：测量采集耗时、做超时判断、给结果帧打时间戳。
 *
 * @return 毫秒计数
 */
uint32_t port_millis(void);

/* ------------------------- 可选扩展：前端削顶统计 ------------------------- */

/**
 * 削顶统计接口的存在标记。
 * 值为 1 表示本移植层实现了 port_adc_get_clip()；调用者可以用
 * #if PORT_HAS_CLIP 判断后再决定是否查询。该扩展与上面 6 个必备函数
 * 相互独立，不改变它们的语义、返回码与调用顺序。
 */
#define PORT_HAS_CLIP 1

/**
 * @brief  读取最近一次采集的削顶点数（原始码 raw==0 与 raw==4095 的点数）
 *
 * 为什么需要这个接口：
 *   12 位 ADC 的 0 与 4095 是量程端点。前端一旦饱和，波形被"削平"，
 *   最小二乘拟合照样能给出很小的残差（res_pp 反而更小），看上去像一次
 *   干净测量，实际幅值、相位、THD 全部失真。所以必须由平台层把端点码的
 *   点数如实统计出来，让上层能判定"这次数据不可信"。
 *
 * 统计口径：
 *   - lo = 两个通道（in + out）里 raw==0 的点数之和；
 *   - hi = 两个通道（in + out）里 raw==4095 的点数之和；
 *   - 统计对象是"最近一次成功交付的采集"（port_adc_wait 返回 PORT_OK 的那次），
 *     点数基于该次采集的实际点数 n；port_adc_start 会把计数清零，超时/出错
 *     而没有交付数据的采集不更新这组计数；
 *   - 计数类型是 uint32，最多 2*PORT_MAX_SAMPLES，不会溢出。
 *
 * 调用时机：port_adc_wait 返回 PORT_OK 之后、下一次 port_adc_start 之前。
 *   其它时刻读到的是上一次交付采集的陈旧值。
 *
 * @param  lo [out] raw==0 的点数（两路合计），不可为空
 * @param  hi [out] raw==4095 的点数（两路合计），不可为空
 *
 * @return PORT_OK 成功；PORT_ERR_PARAM 任一指针为空。
 *
 * 典型用法（app/app_fw_main.c）：
 *   if (port_adc_get_clip(&lo, &hi) == PORT_OK && (lo + hi) > n / 100u) {
 *       // 饱和点超过 1%，判定本次测量不可信
 *   }
 */
uint8_t port_adc_get_clip(uint32_t *lo, uint32_t *hi);

/* ------------------- 可选扩展：近轨点数与等码平台点数 ------------------- */

/**
 * 近轨/平台削顶统计接口的存在标记。
 * 值为 1 表示本移植层实现了 port_adc_get_clip_extra()。该扩展与
 * port_adc_get_clip() 相互独立，不改变后者的语义与调用顺序。
 */
#define PORT_HAS_CLIP_EXTRA 1

/**
 * @brief  读取最近一次采集的近轨点数与等码平台点数（两路合计）
 *
 * 为什么需要第二组判据：只看 raw==0 / raw==4095 只能发现"撞到 ADC 端点"的
 * 饱和。模拟前端在到达端点之前就限幅时（例如运放输出被钳在 ±300 码，
 * 真幅值 500 码只量到 359 码），波形顶部被削平，raw 永远落不到 0/4095，
 * 端点判据全 0；而最小二乘拟合的 res_pp 反而更小，看上去像一次干净测量。
 * 所以补两组计数：
 *
 *   - near：|raw - 2048| >= 限幅门限的点数（默认 1900 码，即离端点不到
 *           148 码），覆盖"已经压到满量程附近"的饱和；
 *   - flat / max_run：等码平台。flat 是落在合格平台上的点数，max_run 是
 *           最长一段平台的点数。判定"合格"要求：连续同码长度 >= 3，且该码值
 *           偏离中点超过最小偏摆。
 *
 * 为什么不能只看 flat 点数：低频率 + 高采样率时（100 Hz、粗采 64 kHz，
 * 640 点/周期），干净正弦在峰顶本身就会连续出现 6~8 个同码点（量化造成的
 * 平台），flat 点数能到 2% 以上，直接按"超过 n/100"判会误报。真正被前端
 * 削平的平台长度与周期成正比（限幅到幅值的 60% 时约占周期的 29.5%），
 * 量化平台只与 LSB/幅值有关、与周期无关。所以判据交给知道 fs 与 f 的上层：
 * 只有在 max_run >= 该工况周期的 10%（且不低于 3 点）时才算削顶。
 *
 * 两个计数与 port_adc_get_clip 同口径：统计对象是最近一次成功交付的采集
 * （port_adc_wait 返回 PORT_OK 的那次），port_adc_start 清零，超时/出错而
 * 没有交付数据的采集不更新。
 *
 * @param  near    [out] 近轨点数（两路合计），不可为空
 * @param  flat    [out] 等码平台点数（两路合计），不可为空
 * @param  max_run [out] 两路中最长一段等码平台的点数，不可为空
 *
 * @return PORT_OK 成功；PORT_ERR_PARAM 任一指针为空。
 */
uint8_t port_adc_get_clip_extra(uint32_t *near, uint32_t *flat, uint32_t *max_run);

#ifdef __cplusplus
}
#endif

#endif /* PORT_H */
