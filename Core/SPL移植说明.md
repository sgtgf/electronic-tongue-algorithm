# Core 层与 SPL 移植说明（README）

> 适用：电子舌固件 · STM32F446RE（Nucleo-F446RE）· Keil MDK · ST 标准外设库（SPL）· 不用 HAL

---

## 0. 结论速览

1. **这套库支持 F446。** SPL 驱动头标注 **V1.8.0 / 04-November-2016**；CMSIS 器件包 Release_Notes 写明 **V1.4.0 / 04-August-2014** 起
   *support of STM32F446xx devices*，并加入 `startup_stm32f446xx.s`（EWARM / MDK-ARM / TrueSTUDIO）以及 QSPI、SPDIFRX、FMPI2C、CEC 的中断向量。
2. 本机已有可用的同款库（参考工程 `code_modify_OK_20250816`）：`uvprojx` 里 `<Device>STM32F446RETx</Device>`，
   宏 `USE_STDPERIPH_DRIVER,STM32F446xx`，库目录 `Libraries/STM32F4xx_StdPeriph_Driver`（40 个 .c），
   器件头 `Libraries/CMSIS/Device/ST/STM32F4xx/Include/stm32f4xx.h`，启动文件 `.../Source/Templates/arm/startup_stm32f446xx.s`。
3. 因此本工程**不需要 CubeF4、不需要 HAL、也不需要单独的 `stm32f446xx.h`**：F446 的寄存器定义与 IRQn 枚举就在那份
   合并式 `stm32f4xx.h` 的 `#if defined(STM32F446xx)` 分支里（实测文件 940,127 字节）。
4. Core 层全部按 SPL V1.8.0 的 API 写：`RCC_APB2PeriphClockCmd`、`GPIO_Init`、`ADC_CommonInit`、`ADC_Init`、
   `ADC_RegularChannelConfig`、`ADC_DMACmd`、`ADC_Cmd`、`DMA_Init`、`DMA_Cmd`、`TIM_TimeBaseInit`、
   `TIM_SelectOutputTrigger`、`TIM_Cmd`、`USART_Init`、`USART_Cmd`、`NVIC_Init`、`SysTick_Config`。
   源码里没有一处 `stm32f4xx_hal*.h`。

---

## 1. 交付文件清单

| 文件 | 字节 | 作用 |
|---|---:|---|
| `Core/Inc/main.h` | 1975 | 板级宏（时钟、LD2）、`BOARD_WEAK`、`Error_Handler` 声明 |
| `Core/Inc/stm32f4xx_conf.h` | 1048 | SPL 模块裁剪：adc/dma/gpio/rcc/tim/usart/misc |
| `Core/Inc/stm32f4xx_it.h` | 888 | 中断服务函数声明 |
| `Core/Inc/board_spl.h` | 2310 | `board_init`、采集控制、完成标志、缓冲访问 |
| `Core/Inc/delay.h` | 693 | 毫秒计数与延时声明 |
| `Core/Src/main.c` | 1220 | 入口：board_init → port_init → while(1){ et_fw_run(); delay_ms(10); } |
| `Core/Src/system_stm32f4xx.c` | 6427 | SystemInit / SetSysClock / SystemCoreClockUpdate（自写，不复制 ST 模板） |
| `Core/Src/stm32f4xx_it.c` | 2561 | SysTick、DMA2_Stream0、DMA2_Stream2、HardFault |
| `Core/Src/board_spl.c` | 11851 | 全套外设初始化 + 采集控制 |
| `Core/Src/delay.c` | 598 | 基于 SysTick 的毫秒延时 |
| `Core/Startup/startup_stm32f446xx.s` | 19183 | 自写 Keil armasm 启动文件，113 项向量 |
| `Core/SPL移植说明.md` | 本文件 | 移植说明 |

静态分配：两路原始码缓冲 `uint16_t s_adc1_raw[4096]` + `s_adc2_raw[4096]` = 16 KB，无 `malloc`。

---

## 2. 库的来源与目录（按参考工程实测）

```
Libraries/
├── CMSIS/
│   ├── Include/core_cm4.h                                  CMSIS 内核头
│   └── Device/ST/STM32F4xx/
│       ├── Include/stm32f4xx.h                             合并式器件头（含 F446 分支，940,127 B）
│       ├── Include/system_stm32f4xx.h                      声明 SystemInit / SystemCoreClockUpdate / SystemCoreClock
│       ├── Release_Notes.html                              “support of STM32F446xx devices”（V1.4.0 / 2014-08-04）
│       └── Source/Templates/arm/startup_stm32f446xx.s      官方启动文件（113 项向量）
└── STM32F4xx_StdPeriph_Driver/
    ├── inc/  (38 个头)
    └── src/  (40 个 .c，SPL V1.8.0 / 04-November-2016)
```

> 说明：这份 `stm32f4xx.h` 是**合并式**头文件，F446 的 `IRQn_Type`、RCC/ADC/DMA/TIM/USART 寄存器结构体都在里面，
> 所以工程里**不要再放** `stm32f446xx.h`；如果拿到的是拆分式库（每个系列一个 `stm32f4xx_xxx.h`），
> 只要 `stm32f4xx.h` 里有 `#elif defined(STM32F446xx)` 分支指向 `stm32f446xx.h`，效果相同。

---

## 3. 要加进 Keil 工程的源文件

**SPL 驱动（7 个，够用即可，不必 40 个全加）：**

```
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_rcc.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_gpio.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_adc.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_dma.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_tim.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_usart.c
Libraries/STM32F4xx_StdPeriph_Driver/src/misc.c
```

**Core 层（5 个 .c + 1 个 .s）：**

```
Core/Src/main.c
Core/Src/system_stm32f4xx.c
Core/Src/stm32f4xx_it.c
Core/Src/board_spl.c
Core/Src/delay.c
Core/Startup/startup_stm32f446xx.s
```

**不要加：** 库里自带的 `system_stm32f4xx.c`（与我们的同名实现会重复定义 `SystemInit`）；
官方的 `startup_stm32f446xx.s` 与本文件**二选一**（两个都加会重复定义 `__Vectors`/`Reset_Handler`）。

---

## 4. Keil 工程设置

| 项 | 值 |
|---|---|
| Device | `STM32F446RETx`（Keil DFP 里选 STM32F446RE） |
| C/C++ → Define | `STM32F446xx`, `USE_STDPERIPH_DRIVER`, `HSE_VALUE=8000000` |
| C 标准 | **C99**（`--c99` 或勾选 C99 Mode） |
| Include Paths | `Core/Inc`、`Libraries/CMSIS/Device/ST/STM32F4xx/Include`、`Libraries/CMSIS/Include`、`Libraries/STM32F4xx_StdPeriph_Driver/inc`、`app`、`port`、`port/stm32f446_spl`、`alg` |
| Startup | `Core/Startup/startup_stm32f446xx.s` |
| FPU | Single Precision（`__FPU_PRESENT` 由器件头给出，`SystemInit` 里开 CP10/CP11） |
| 优化 | `-O1` / `-O2` 均可；本层无浮点运算 |
| MicroLIB | 可选（启动文件同时支持 MicroLIB 与两区内存模型） |

---

## 5. 时钟树与关键数字

```
HSE 8 MHz ──/M=8──> 1 MHz ──×N=336──> 336 MHz VCO ──/P=2──> SYSCLK 168 MHz
                                                   └─/Q=7──> 48 MHz（USB/SDIO，本工程未用）
AHB  /1 = 168 MHz
APB1 /4 =  42 MHz   （TIM2 计数时钟 = 2 × 42 = 84 MHz）
APB2 /2 =  84 MHz   （ADC 时钟 = 84 / 4 = 21 MHz，上限 36 MHz）
Flash 等待周期：5 WS（168 MHz，2.7~3.6 V）
```

- PLL 寄存器值：`PLLM=8, PLLN=336, PLLP=2, PLLQ=7, PLLSRC=HSE`。
- `SystemCoreClock` 初值 168000000；`board_init()` 第一句调用 `SystemCoreClockUpdate()` 按寄存器校准
  （HSE 起不来时系统退回 HSI 16 MHz，SysTick 与采样率换算仍然正确）。
- 采样率：`fs = 84 MHz / (PSC + 1) / (ARR + 1)`，PSC 固定 0，默认 `ARR = 26249` → **3200 Hz**（= `PORT_FS_MIN_HZ`）。

---

## 6. 引脚与外设

| 引脚 | 功能 | 配置 |
|---|---|---|
| PA0 | ADC1_IN0（激励） | 模拟输入，无上下拉 |
| PA1 | ADC2_IN1（响应） | 模拟输入，无上下拉 |
| PA2 | USART2_TX | AF7，推挽，上拉，50 MHz |
| PA3 | USART2_RX | AF7，推挽，上拉，50 MHz |
| PA5 | LD2 状态灯 | 推挽输出，高电平亮 |

- USART2：115200、8 数据位、1 停止位、无校验、无流控、收发都开。
- ADC：12 位、右对齐、单通道、非连续、外部触发 `T2_TRGO` 上升沿、采样时间 15 个 ADC 周期；
  双 ADC 规则同步（`ADC_DualMode_RegSimult`）+ `ADC_DMAAccessMode_2` + `ADC_TwoSamplingDelay_5Cycles`。

---

## 7. 采集链路与 DMA 映射（与任务书的一处偏离，必须知道）

```
TIM2(84 MHz, PSC=0, ARR=26249) --TRGO(更新)--> ADC1/ADC2 规则组同步转换
ADC1(PA0) --DMA2_Stream0_Channel0--> s_adc1_raw[]     （ADC1->DR）
ADC2(PA1) --DMA2_Stream2_Channel1--> s_adc2_raw[]     （ADC2->DR）
```

**为什么 ADC2 不是任务书写的 `Stream4/Channel0`：** F446 的 DMA 请求表里，ADC2 只映射到
`DMA2_Stream2/Stream3` 的 **Channel 1**；`Stream4/Channel0` 是 **ADC1** 的第二条请求线，接不了 ADC2。
按 `Stream4/Channel0` 配，ADC2 永远等不到 DMA 请求，第二路采不到数。
参考工程里旧 HAL 版平台层的注释（`port/stm32f446/port_stm32f446.c` 第 7-8 行）与新 SPL 平台层的
`port_stm32f446_spl_cfg.h`（`PORT_DMA_STREAM_ADC2 = DMA2_Stream2`、`PORT_DMA_CHANNEL_ADC2 = DMA_Channel_1`）
用的也都是 `Stream2/Channel1`。

**若要改回 Stream4/Channel0：** 需要同时改 `board_spl.c`（`board_dma_init`、`board_adc_start`、`board_adc_stop`、NVIC）
与 `stm32f4xx_it.c`（`DMA2_Stream2_IRQHandler` → `DMA2_Stream4_IRQHandler`，IT 标志 2 → 4）。硬件上仍然不会产生 ADC2 请求。

一轮采完：`DMA2_Stream0` 传输完成中断里停 TIM2、置 `g_board_adc_done = 1`；`DMA2_Stream2` 完成时置 `g_board_adc2_done = 1`。
只停触发源、不在 Stream0 的 ISR 里关 Stream2，避免丢掉最后一个同步转换对。

---

## 8. `board_spl.h` 接口（给 port 层用）

| 函数 / 变量 | 说明 |
|---|---|
| `void board_init(void)` | 上电初始化：时钟校准、GPIO、DMA、ADC、TIM2、USART2、NVIC、SysTick(1 ms) |
| `uint8_t board_adc_start(uint32_t n)` | 启动一轮 n 点双路采集；0 成功，1 参数非法（n=0 或 >4096） |
| `void board_adc_stop(void)` | 停 TIM2 与两路 DMA |
| `uint32_t board_adc_count(void)` | 本轮点数 |
| `const uint16_t *board_adc1_raw(void)` | ADC1（激励）原始码，长度 n |
| `const uint16_t *board_adc2_raw(void)` | ADC2（响应）原始码，长度 n |
| `void board_tim2_set_arr(uint32_t arr)` | 改采样率（写 ARR，先停 TIM2） |
| `uint32_t board_tim2_get_arr(void)` | 读 ARR |
| `volatile uint8_t g_board_adc_done` | ADC1 本轮完成（ISR 置 1） |
| `volatile uint8_t g_board_adc2_done` | ADC2 本轮完成 |
| `volatile uint8_t g_board_adc_error` | DMA 传输出错 |
| `volatile uint32_t g_board_adc_irq_count` | Stream0 完成中断次数 |
| `board_led_on/off/toggle()` | LD2 |

毫秒时基：`delay.h` 的 `g_board_ms_tick`（SysTick 里加一）与 `board_millis()`。
`SysTick_Handler` 里还调 `port_systick_tick()`；该函数在本层是**弱定义**，平台层给强定义即自动覆盖。

---

## 9. 与 HAL 版 Core 的差异

| 项目 | HAL 版 | 本 SPL 版 |
|---|---|---|
| 初始化入口 | `HAL_Init()` + `SystemClock_Config()` | `SystemInit()`（启动文件调）+ `board_init()` |
| 中断分组 | `HAL_Init()` 设 4 位抢占 | `NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2)` |
| 外设句柄 | `ADC_HandleTypeDef` / `DMA_HandleTypeDef` / `UART_HandleTypeDef` | 无句柄，直接传外设基址 `ADC1`/`DMA2_Stream0`/`TIM2`/`USART2` |
| 时基 | `HAL_InitTick()` / `HAL_Delay()` | `SysTick_Config()` + `delay_ms()` |
| 启动采集 | `HAL_ADC_Start_DMA()` | `ADC_DMACmd` + `DMA_SetCurrDataCounter` + `DMA_Cmd` + `TIM_Cmd` |
| 完成通知 | `HAL_ADC_ConvCpltCallback()` | `DMA2_Stream0_IRQHandler` 里置标志 |
| 错误处理 | `HAL_ADC_ErrorCallback()` | `DMA_IT_TE` 中断里置 `g_board_adc_error` |
| 时钟配置 | CubeMX 生成的 `SystemClock_Config()` | 自写 `SetSysClock()`（HSE 8M → PLL 168M） |
| 代码体积 | HAL 驱动 + 句柄 | 只链 7 个 SPL 驱动 .c |

---

## 10. 与 `port/stm32f446_spl` 的接线（重要）

平台层 `port_stm32f446_spl_cfg.h` 有三个"本层接管"开关，**默认都是 1**：

```c
#define PORT_SPL_OWNS_DMA_IRQ        1
#define PORT_SYSTICK_OWNS_HANDLER    1
#define PORT_SPL_OWNS_USART2         1
```

用本 Core 层时，这三个必须改成 **0**（工程宏里 `-DPORT_...=0` 或直接改 cfg），否则：

- `PORT_SYSTICK_OWNS_HANDLER=1` → 平台层也定义 `SysTick_Handler`，与本层 `stm32f4xx_it.c` **重复定义**，链接失败；
- `PORT_SPL_OWNS_DMA_IRQ=1` → 平台层也定义 `DMA2_Stream0_IRQHandler` / `DMA2_Stream2_IRQHandler`，同样重复定义；
- `PORT_SPL_OWNS_USART2=1` → USART2 被初始化两次（不报错，但第二遍会覆盖第一遍，属于隐患）。

反过来：如果决定让 port 层全包外设，则要删掉本层的 `board_init()` 里的同名初始化与 `stm32f4xx_it.c` 的中断，
**并且注意** `delay_ms()` 依赖 `g_board_ms_tick`——port 层的 `SysTick_Handler` 不会加这个计数，主循环的
`delay_ms(10)` 会一直等下去，必须改成基于 `port_millis()` 的延时或让 port 的 Handler 回调本层计数。

---

## 11. 验证记录（如实）

**编译检查（本机，无 Keil）：**

```
gcc 16.1.0 (MinGW-W64 x86_64-ucrt-posix-seh, Brecht Sanders r2)
gcc -std=c99 -fsyntax-only -Wall -Wextra -DSTM32F446xx -DUSE_STDPERIPH_DRIVER \
    -ICore/Inc \
    -I<参考工程>/Libraries/CMSIS/Device/ST/STM32F4xx/Include \
    -I<参考工程>/Libraries/CMSIS/Include \
    -I<参考工程>/Libraries/STM32F4xx_StdPeriph_Driver/inc \
    -Iapp -Iport \
    Core/Src/main.c Core/Src/board_spl.c Core/Src/system_stm32f4xx.c \
    Core/Src/stm32f4xx_it.c Core/Src/delay.c
```

结果：**退出码 0，0 error，8 warning**：5 条来自 CMSIS 的 `core_cmFunc.h`（`unused parameter 'fpscr'`，
是 `-Wextra` 对 `__set_FPSCR` 的提示）；3 条来自 `board_spl.c` 的 `(uint32_t)` 指针转整数
（主机是 x86_64、指针 8 字节；目标板 ARM32 指针 4 字节，Keil 下没有这三条）。本工程源码没有逻辑类警告。

同一批源码另用自建最小 SPL 桩头（`%TEMP%\et_core_stub_9f3`）也编译过一遍，退出码 0。

**启动文件：**

- 向量表 **113 项** = 16 个 Cortex-M4 系统异常 + 97 个外设中断（IRQ0..IRQ96）。
- 与参考工程官方 `startup_stm32f446xx.s` **逐项比对：0 处差异**（含保留位 61/62/79/80/82/83/85/86/88/89/90 填 0）。
- 86 个具名中断全部有 `[WEAK]` 导出，无重名、无漏定义。

**没有做的事：** 没有用 Keil / ARMCC 编译，没有下载到板子，没有示波器/串口实测波形与采样率。
上面的"通过"只等于"语法与头文件接口对得上"，不等于"能跑"。

---

## 12. 遗留与风险

1. **未上板**：DMA 双请求、ADC 同步、TIM2 触发都只在纸面与编译层面成立，实测第一件事是看 `g_board_adc_done` 是否按 n 点置 1、`s_adc1_raw` 是否有变化。
2. **port 层冲突**：见第 10 节，三个开关必须二选一，否则链接不过或延时死等。
3. **HSE 起不来**：`SetSysClock()` 会退回 HSI 16 MHz 并直接返回，系统仍能跑，但采样率与串口波特率都会偏 10.5 倍；
   `SystemCoreClockUpdate()` 会把 `SystemCoreClock` 校正成 16 MHz，SysTick 仍准，但 TIM2 的实际时钟变了，port 层换算采样率时要按实际值。
4. **ADC 最高采样率**：ADC 时钟 21 MHz、12 位 + 15 周期采样约 27 个 ADC 周期 ≈ 1.29 µs，单通道上限约 770 kHz；
   `port.h` 的上限 320 kHz 有余量。ARR 越小，DMA 请求越密，注意 `PORT_FS_MAX_HZ` 与中断开销。
5. **浮点**：Core 层不做浮点运算；以后若加，统一用 `float`（FPU 单精度），不要引入 `double`。
6. **Keil 的 C99**：源码按 C99 写（`//` 注释、块内声明），工程必须开 `--c99`，否则 ARMCC5 会按 C90 报错。
