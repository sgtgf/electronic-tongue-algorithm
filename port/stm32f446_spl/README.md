# STM32F446 平台适配层（标准外设库 SPL 版，port/stm32f446_spl）

本目录把平台契约 `port/port.h` 落到 **STM32F446 + ST 标准外设库（SPL）**：
**TIM2 触发 + ADC1/ADC2 规则组同步 + DMA2 双流搬运 + USART2 发帧**。
不依赖 HAL、不依赖 CubeMX 句柄；算法层 `alg/` 与主流程 `app/app_fw_main.c` 一行不改。

与 `port/stm32f446/`（HAL 版）**二选一**编译：两个 .c 实现同一组契约函数，
同时加入工程会报重复定义。本目录不修改 HAL 版。

## 文件清单

| 文件 | 作用 |
|---|---|
| `port_stm32f446_spl.c` | 契约实现：时钟/GPIO/ADC/DMA/TIM2/USART2/SysTick 初始化，采样率、双 ADC 启动与等待、电压换算、削顶统计、串口发帧、毫秒计数、DMA 中断 |
| `port_stm32f446_spl_cfg.h` | 编译期配置：缓冲 4096 点、VREF 3.3 V、中心码 2048、两路增益/偏置、TIM2 84 MHz、fs 上下限、波特率 115200、削顶阈值 1900、电压换算宏、引脚与 DMA 映射、中断归属开关 |
| `README.md` | 本文件：接线、库版本与工程集成、采样率、DMA 映射、与 HAL 版差异、RAM、验证与限制 |

依赖（由工程其它部分提供，本目录不复制）：`port/port.h`、SPL 驱动源文件、
CMSIS 器件头与启动文件。

## 1. 采集链路

```
TIM2（计数时钟 84 MHz，PSC=0，TRGO=更新事件）
  |-- ADC1 规则通道 IN0（PA0）-- DMA2 Stream0 Channel0 --> s_raw_in[]  （激励）
  |-- ADC2 规则通道 IN1（PA1）-- DMA2 Stream2 Channel1 --> s_raw_out[] （响应）

两片 ADC 配成“双 ADC 规则组同步”（ADC->CCR.MULTI = 0b00110）：
每个 TIM2 更新事件同时启动两片各一次转换，两条 DMA 流各搬 n 个半字。
```

- 采样率由 TIM2 的 ARR 决定，PSC 固定 0；实际值由 `port_adc_set_rate` 回填。
- 转换完成由 DMA 传输完成中断置标志；`port_adc_wait` 同时保留 TC 标志/NDTR 轮询，
  NVIC 没开也能等到采集完成。
- 4096 点粗采与 1024 点精采复用同一组静态缓冲。

## 2. 接线表

| 信号 | MCU 引脚 | 外设/通道 | 说明 |
|---|---|---|---|
| 输入信号（激励） | PA0 | ADC1_IN0 | 单端 0–3.3 V，前端抬到 1.65 V 中心 |
| 输出信号（响应） | PA1 | ADC2_IN1 | 同上，与输入同一时刻采样 |
| 串口 TX | PA2 | USART2_TX（AF7） | 接 USB-TTL 的 RX |
| 串口 RX | PA3 | USART2_RX（AF7） | 接 USB-TTL 的 TX（只发帧时可不接） |
| 地 | GND | — | 与模拟前端、USB-TTL 共地 |
| 模拟电源/参考 | VDDA、VREF+ | — | 3.3 V；VDDA 与 VSSA 之间 100 nF + 1 µF 去耦 |

注意：

- **输入范围 0–3.3 V**。算法按中心 2048 码（1.65 V）换算，前端必须把双极性信号抬到
  1.65 V 附近；超出会削顶，幅值/相位/THD 全部失真，负电压会损坏引脚。
- PA2/PA3 同时是 ADC123_IN2/IN3 与 TIM2_CH3/CH4 的复用脚，这里只作 USART2 用。
- TIM2 只用内部 TRGO，不占引脚。

## 3. 库版本与工程集成（SPL 可以用在 F446 上）

### 3.1 版本事实

**STM32F4xx_DSP_StdPeriph_Lib V1.8.0（2016-11-09 构建）已经支持 STM32F446xx**：

- 器件头 `Libraries/CMSIS/Device/ST/STM32F4xx/Include/stm32f4xx.h` 是单文件式，
  内含 `STM32F446xx` 分支（本机核对：文件 940,127 B，`@date 09-November-2016`，
  `STM32F446xx` 出现 120 次）；
- CMSIS 器件包的 `Release_Notes.html` 明确写有
  “Add support of STM32F446xx devices”，并随之提供
  `Source/Templates/arm/startup_stm32f446xx.s`（另有 iar/gcc/TrueSTUDIO 版本）；
- 系统时钟文件用 `Source/Templates/system_stm32f4xx.c`（同一个文件按 `STM32F446xx`
  宏选择实现），不需要单独的 `system_stm32f446xx.c`；
- SPL 驱动目录里带 `stm32f4xx_dfsdm.h / _fmpi2c.h / _lptim.h / _qspi.h / _spdifrx.h`
  等 F446 外设，这也是判断“新版库”的标志之一。

**注意 2014 年那版 V1.8.0 不含 F446**（版本号相同，差别在发布日期）。判断办法：
看 `stm32f4xx.h` 的 `@date`、能否搜到 `STM32F446xx`、驱动目录里有没有上面那组
F446 外设头。如果手上是旧版，再按下面任一条补：

1. 从 CubeF4 的 `Drivers/CMSIS/Device/ST/STM32F4xx/` 取 `stm32f446xx.h`、
   `system_stm32f446xx.c`、`startup_stm32f446xx.s`，并把工程里的 `stm32f4xx.h`
   换成选择器版（按 `STM32F446xx` include `stm32f446xx.h`）；
2. 从 Keil.STM32F4xx_DFP 取同样的三件套；
3. 若你的 `stm32f4xx.h` 是“选择器 + 分支”结构，直接加
   `#elif defined(STM32F446xx)  #include "stm32f446xx.h"`。

本层只使用 SPL API 与 CMSIS 寄存器名，换哪种 device 头都不需要改代码。

### 3.2 编译宏与头文件路径

工程宏（与现有 Keil 工程一致）：

```
STM32F446xx
USE_STDPERIPH_DRIVER
__FPU_PRESENT
```

头文件路径：

```
port
port/stm32f446_spl
Libraries/STM32F4xx_StdPeriph_Driver/inc
Libraries/CMSIS/Device/ST/STM32F4xx/Include
Libraries/CMSIS/Include
<放 stm32f4xx_conf.h 的目录>        （工程里通常是 user/）
```

### 3.3 必须加入工程的 SPL 源文件

```
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_adc.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_dma.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_tim.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_usart.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_rcc.c
Libraries/STM32F4xx_StdPeriph_Driver/src/stm32f4xx_gpio.c
Libraries/STM32F4xx_StdPeriph_Driver/src/misc.c
```

加上 CMSIS 的 `system_stm32f4xx.c` 与启动文件 `startup_stm32f446xx.s`。

### 3.4 把本层加进工程

1. 把 `port/stm32f446_spl/port_stm32f446_spl.c` 加入工程（**不要**同时加入
   `port/stm32f446/port_stm32f446.c`）；
2. 头文件路径加上 `port` 与 `port/stm32f446_spl`；
3. 工程里若已有同名的 `DMA2_Stream0_IRQHandler` / `DMA2_Stream2_IRQHandler` /
   `SysTick_Handler`，按第 4.4 节处理；
4. 编译、下载。

## 4. 初始化与调用约定

### 4.1 时钟树要求（168 MHz）

| 项目 | 值 |
|---|---|
| SYSCLK / HCLK | 168 MHz |
| APB1 / APB2 | 42 MHz / 84 MHz |
| TIM2 计数时钟 | 84 MHz（APB1×2，PSC=0） |
| ADC 时钟 | PCLK2/4 = 21 MHz（F446 上限 36 MHz） |

`PORT_TIM2_CLK_HZ` 必须与实际时钟树一致；换主频要同时改本文件与 cfg。

### 4.2 调用顺序（与 port/port.h 一致）

```c
SystemInit();                 /* CMSIS：时钟、FPU，工程自带 */
/* 可选：自己的 GPIO/外设初始化 */
(void)port_init();            /* 本层配置全部外设并读回自检 */

for (;;) {
    (void)port_adc_set_rate(target_hz, &actual_hz);
    (void)port_adc_start(n);
    if (port_adc_wait(timeout_ms, &in, &out, &n) == PORT_OK) {
        /* 算法处理；再用 port_adc_get_clip / port_adc_get_clip_extra 判削顶 */
    }
    (void)port_send_frame(frame, 60);
}
```

### 4.3 port_init 做什么

- 打开 GPIOA / DMA2 / TIM2 / USART2 / ADC1 / ADC2 时钟，并读回 `RCC->APB2ENR` 确认；
- PA0/PA1 配模拟输入，PA2/PA3 配 USART2 复用；
- ADC 公共配置：`ADC_DualMode_RegSimult`（MULTI=0b00110）、`ADC_Prescaler_Div4`、
  `ADC_DMAAccessMode_Disabled`、两采样相位延迟 5 周期；
- 两片 ADC：12 位、单次、`ADC_ExternalTrigConv_T2_TRGO` + 上升沿、右对齐、1 个通道、
  15 周期采样时间；
- DMA2 Stream0（ADC1，Ch0）与 Stream2（ADC2，Ch1）：外设→内存、半字、内存自增、
  Normal、High；开 TC/TE/DME 中断并配 NVIC；
- TIM2：PSC=0、ARR=26249（默认 3.2 kHz）、TRGO=更新事件；
- USART2：115200 8N1，TX/RX 使能；
- SysTick：1 kHz（`SysTick_Config(SystemCoreClock/1000)`）；
- 最后读回检查 MULTI / DMA 模式 2 / EXTSEL / EXTEN / 12 位 / SQR3 通道 /
  两条 DMA 流的通道、方向、宽度、自增、PAR、M0AR；任何一项不符返回 `PORT_ERR_IO`。

**可重复调用**：外设只在第一次成功初始化时配置；之后每次调用只丢弃未取走的采集、
清状态，并重新做一遍读回自检；毫秒计数只在第一次成功初始化时清零。

### 4.4 中断归属

| 中断 | 默认 | 开关 |
|---|---|---|
| `DMA2_Stream0_IRQHandler`（ADC1） | 本文件定义 | `PORT_SPL_OWNS_DMA_IRQ=1` |
| `DMA2_Stream2_IRQHandler`（ADC2） | 本文件定义 | 同上 |
| `SysTick_Handler` | 本文件定义，只调 `port_systick_tick()` | `PORT_SYSTICK_OWNS_HANDLER=1` |
| USART2 GPIO/波特率 | 本层配置 | `PORT_SPL_OWNS_USART2=1` |

若工程里 `stm32f4xx_it.c` 已有同名函数：把对应开关设为 0，并在你的函数里调用
`port_dma_isr_adc1()` / `port_dma_isr_adc2()` / `port_systick_tick()`；
或者删掉工程里的那一个。**同名函数重复定义会在链接期报错。**

NVIC 抢占优先级默认 5、子优先级 0，要求优先级分组至少有 3 位抢占
（`NVIC_PriorityGroup_2` 或更细）。

## 5. 采样率

TIM2 计数时钟 84 MHz、PSC=0：

```
divider = round(84000000 / fs)
ARR     = divider - 1
actual  = 84000000 / divider
```

| 目标 fs (Hz) | 用途 | divider | ARR | 实际 fs (Hz) | 误差 |
|---|---|---|---|---|---|
| 3,200 | 100 Hz 输入的精采 | 26,250 | 26,249 | 3,200.00 | 0 |
| 10,000 | 312.5 Hz 输入的精采 | 8,400 | 8,399 | 10,000.00 | 0 |
| 32,000 | 1 kHz 输入的精采 | 2,625 | 2,624 | 32,000.00 | 0 |
| 64,000 | **粗采** | 1,312.5 → 1,313 | 1,312 | 63,975.63 | −0.038% |
| 100,000 | 3.125 kHz 输入的精采 | 840 | 839 | 100,000.00 | 0 |
| 200,000 | 6.25 kHz 输入的精采 | 420 | 419 | 200,000.00 | 0 |
| 320,000 | 10 kHz 输入的精采 | 262.5 → 263 | 262 | 319,391.62 | −0.19% |

- 目标值必须落在 `[PORT_FS_MIN_HZ, PORT_FS_MAX_HZ]`（默认 3.2–320 kHz），
  越界或 NaN 返回 `PORT_ERR_PARAM`；有采集未取走时返回 `PORT_ERR_BUSY`。
- **调用者必须把回填的 actual 填进 `et_config_t.fs` 与估频函数**，不能用目标值，
  否则频率/相位/THD 会按错误时基计算。

## 6. 电压换算与削顶统计

### 6.1 原始码 -> 电压

```
V = (code - 2048) / 4096 * 3.3 * GAIN + OFFSET
```

- 1 LSB = 3.3/4096 = 0.8057 mV；code=0 → −1.6500 V；code=4095 → +1.6492 V。
- 宏在 cfg：`PORT_ADC_VREF_V`、`PORT_ADC_FULL_SCALE`、`PORT_ADC_MID_CODE`、
  `PORT_ADC_IN_GAIN/IN_OFFSET_V`、`PORT_ADC_OUT_GAIN/OUT_OFFSET_V`、
  `PORT_ADC_CODE_TO_VOLT(code, gain, offset)`。

### 6.2 削顶统计

`port_adc_wait` 在交付数据前扫一遍两路原始码（`n` 点）：

| 计数 | 口径 | 接口 |
|---|---|---|
| `lo` | raw == 0 的点数（两路合计） | `port_adc_get_clip` |
| `hi` | raw == 4095 的点数（两路合计） | 同上 |
| `near` | `abs(raw-2048) >= PORT_ADC_CLIP_LEVEL`（默认 1900）的点数 | `port_adc_get_clip_extra` |
| `flat` | 连续同码 ≥ 3 且偏离中点 ≥ 200 的“等码平台”点数 | 同上 |
| `max_run` | 两路中最长一段等码平台的点数 | 同上 |

- 统计对象是**最近一次成功交付**的采集；`port_adc_start` 清零，超时/出错没交付的
  采集不更新。计数类型 uint32，最多 2×4096，不会溢出。
- 主流程常用判据：`(lo+hi) > n/100` 判“撞端点饱和”；低频高采样率时干净正弦在峰顶
  本来就会出现等码平台，`flat` 要结合 `max_run` 与周期判（见 `port/port.h` 注释）。
- 本层实现的是 `port_adc_get_clip` 与 `port_adc_get_clip_extra(near, flat, max_run)`
  两个扩展（`PORT_HAS_CLIP=1`、`PORT_HAS_CLIP_EXTRA=1`）。

## 7. DMA 映射（必读）

RM0390（STM32F446 参考手册）Table 28 “DMA2 request mapping”（PDF 第 204 页）写的是：

| ADC | DMA2 流 | 通道 |
|---|---|---|
| ADC1 | Stream 0 / Stream 4 | Channel 0 |
| ADC2 | Stream 2 / Stream 3 | Channel 1 |
| ADC3 | Stream 0 / Stream 1 | Channel 2 |

所以本层默认：

- ADC1 → **DMA2 Stream0，Channel0**
- ADC2 → **DMA2 Stream2，Channel1**

**关于“DMA2 Stream0/4”**：Stream4 的 ADC 请求属于 ADC1（是 ADC1 的备用请求线），
ADC2 没有 Stream4 这条请求线；照 0/4 配，ADC2 永远搬不到数据，`port_adc_wait` 只会超时。
本层按手册写 0/2。整组映射（流、通道、TC/TE/DME 的标志与中断宏、IRQ 编号、中断函数名）
都在 `port_stm32f446_spl_cfg.h` 的“DMA 映射”一节，改板子只改那一段；
换流时必须把这一组宏一起改（本版 SPL 的标志/中断宏按流编号区分：
`DMA_FLAG_TCIF0…7` / `DMA_IT_TCIF0…7`）。

## 8. 与 HAL 版的差异

| 项目 | SPL 版（本目录） | HAL 版（port/stm32f446） |
|---|---|---|
| 依赖 | SPL + CMSIS | HAL + CubeMX 句柄 |
| 外设配置 | port_init 自己配 RCC/GPIO/ADC/DMA/TIM/USART/SysTick | 依赖 CubeMX 的 MX_*_Init 与 hadc1/htim2/huart2 |
| 采集完成 | 本文件定义 DMA 中断 + TC/NDTR 轮询 | HAL_ADC_ConvCpltCallback + 轮询 |
| DMA 流 | ADC1→Stream0 Ch0、ADC2→Stream2 Ch1（手册口径） | 同左（CubeMX 常用配置） |
| SysTick | 本层配置 1 kHz，默认接管 SysTick_Handler | 默认不接管，要求用户在 it.c 里调 port_systick_tick |
| 配置校验 | 每次 init 读回寄存器自检（时钟、MULTI、EXTSEL/EXTEN、12 位、SQR3、两条 DMA 流） | 校验句柄与 ADC 寄存器 |
| 采样率 API | `TIM_PrescalerConfig` + `TIM_SetAutoreload` | `__HAL_TIM_SET_PRESCALER/AUTORELOAD` |
| 契约函数 | 完全相同（6 个 + 2 个削顶扩展） | 相同 |

## 9. RAM 占用

| 缓冲 | 4096 点（默认） |
|---|---|
| `s_raw_in`（uint16，DMA 目标） | 8,192 B |
| `s_raw_out`（uint16，DMA 目标） | 8,192 B |
| `s_volt_in`（float，交算法） | 16,384 B |
| `s_volt_out`（float，交算法） | 16,384 B |
| **合计** | **49,152 B（48 KiB）** |

另有约 40 B 状态变量（忙标志、完成标志、点数、5 个削顶计数、毫秒计数）。
全部 file-static，无 malloc。精采 1024 点复用同一组缓冲。

- `s_raw_*` 由 DMA 写，**必须在 SRAM，不能放 CCM**（F446 的 CCM 不能被 DMA 访问）；
  `s_volt_*` 若改放 CCM，需要在 .c 里加段属性并改链接脚本，本层默认不挪。
- 算法层的 FFT 工作区另算（`ET_MAX_N` / `ET_FFT_PAD`），上板前按
  `port/stm32f446/README.md` 第 6 节的组合表核对总 RAM；4096 点 + 默认
  `ET_FFT_PAD=4` 在 128 KB SRAM 上放不下。

## 10. 验证情况

本机没有 Keil/ARMCC，也没有 arm-none-eabi-gcc；**没有做 Keil 编译，也没有上板**。
做过的检查：

1. **对真实 SPL 头文件做语法检查**（STM32F4xx_DSP_StdPeriph_Lib V1.8.0 的
   `Libraries` 目录，宏 `STM32F446xx`、`USE_STDPERIPH_DRIVER`、`__FPU_PRESENT`）：

   ```
   gcc -std=c99 -Wall -Wextra -Wpedantic -fsyntax-only \
       -DSTM32F446xx -DUSE_STDPERIPH_DRIVER -D__FPU_PRESENT \
       -Iport -Iport/stm32f446_spl -I<user> \
       -isystem <Libraries/STM32F4xx_StdPeriph_Driver/inc> \
       -isystem <Libraries/CMSIS/Device/ST/STM32F4xx/Include> \
       -isystem <Libraries/CMSIS/Include> \
       port/stm32f446_spl/port_stm32f446_spl.c
   ```

   结果：**EXIT=0，无警告**（`-isystem` 只屏蔽 CMSIS 系统头自身的 unused-parameter）。

2. **最小 SPL 桩头检查**（本机 %TEMP%，同一份桩头已留存在
   `_AI处理文件/_work/port_spl_verify/stub/`）：`gcc -fsyntax-only` 同样通过。
3. **主机侧假寄存器自检**（`_AI处理文件/_work/port_spl_verify/`）：
   假 SPL 函数 + 假寄存器，覆盖采样率换算、越界拒绝、启动顺序（DMA→ADC DMA→TIM）、
   忙/超时语义、电压换算、削顶计数、发帧超时等 **46 项，全部 PASS，0 FAIL**。

未做：Keil/ARMCC 编译、上板波形、ADC 时序/信噪比、模拟前端与 EMC 验证。

## 11. 已知限制

1. **未用 Keil/ARMCC 编译、未上板**；第 10 节是主机侧与语法层面的证据。
2. **DMA 映射按 RM0390 表 28**（ADC1→Stream0 Ch0、ADC2→Stream2 Ch1）。任务书写的
   “Stream0/4”与手册冲突，按 0/4 接 ADC2 收不到数据；若你的板子另有约定，改 cfg 的
   DMA 映射段并同步改 IRQ/标志宏。
3. **320 kHz 与 64 kHz 不能整除**：实际 319,391.62 Hz / 63,975.63 Hz，必须用回填值。
4. **采样时间固定 15 周期**（ADC 时钟 21 MHz 时 1.286 µs）；320 kHz 下 56 周期会来不及，
   高阻源可改 28 周期，但不要再往上加。
5. **本层不做 ADC 校准**：本版 SPL 的 `stm32f4xx_adc.h` 没有校准 API（已核对）；
   需要校准时按所用库/手册另行处理。
6. **SysTick 必须是 1 kHz**：本层默认接管 `SysTick_Handler` 并在首次 init 时
   `SysTick_Config(SystemCoreClock/1000)`；换节拍要自己保证 `port_systick_tick()`
   每秒 1000 次，否则 `port_millis` 与超时都会错。
7. **中断独占**：DMA2 Stream0/2 与 SysTick 默认由本层定义，工程里不能有同名函数
   （见 4.4）。
8. **阻塞发送**：60 字节 @115200 约 5.2 ms，10 Hz 发帧占 CPU 约 5%；要省 CPU 自行改 DMA 发送。
9. **非线程安全**：所有函数共用静态缓冲与状态机，只能在一个上下文顺序调用；RTOS 下加互斥。
10. **缓冲有效期**：`port_adc_wait` 返回的指针在下一次 `port_adc_start` 或 `port_init`
    后失效。
11. **4096 点静态占 48 KiB**：改小 `PORT_ADC_MAX_POINTS` 会触发编译期 `#error`
    （契约 `PORT_MAX_SAMPLES=4096` 与粗采要求）。
12. **模拟前端保护**：输入必须 0–3.3 V；过压/负压损坏引脚，本层只管采样，不管保护。

## 12. 上板前检查清单

- [ ] 工程宏：`STM32F446xx`、`USE_STDPERIPH_DRIVER`；启动文件 `startup_stm32f446xx.s`；
- [ ] 时钟树 168 MHz / APB1 42 MHz / APB2 84 MHz / ADC 21 MHz；
- [ ] 只加入一个 port 实现（SPL 或 HAL，不能同时）；
- [ ] 头文件路径含 `port`、`port/stm32f446_spl` 与 SPL/CMSIS 三个 Include；
- [ ] 7 个 SPL 源文件 + `system_stm32f4xx.c` 已加入；
- [ ] 中断函数不重复定义（或把 cfg 开关设为 0 并接到 `port_dma_isr_*` / `port_systick_tick`）；
- [ ] NVIC 优先级分组 ≥ 3 位抢占；
- [ ] 按 RM0390 表 28 核对两条 DMA 流的映射与通道；
- [ ] PA0/PA1 输入在 0–3.3 V、中心 1.65 V；
- [ ] 先用 3.2 kHz / 1024 点跑通 `port_adc_wait`，再上 64 kHz / 4096 点粗采。
