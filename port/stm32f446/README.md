# STM32F446 平台适配层（port/stm32f446）

本目录把平台契约 `port/port.h` 落到 STM32F446：
**TIM2 触发 + ADC1/ADC2 规则组同步 + DMA2 双流搬运 + USART2 发帧**。
算法层 `alg/` 与主流程 `app/app_fw_main.c` 都不包含本目录任何文件；换芯片只改 `port/`。

固件主流程对采样能力的要求（`app/app_fw_main.c`）：

| 阶段 | 目标采样率 | 点数 | 用途 |
|---|---|---|---|
| 粗采 | 64,000 Hz | 4,096 | 覆盖 100 Hz–10 kHz；FFT + 三点插值估频 |
| 精采 | 32 × f_in（3.2–320 kHz） | 1,024 | 每周期 32 点、32 个整周期；拟合输入/输出 |

所以本层默认按 **4096 点**分配缓冲，精采 1024 点复用同一组缓冲。

## 1. 文件清单

| 文件 | 作用 |
|---|---|
| `port_stm32f446.c` | 契约实现：采样率、双 ADC 启动/等待、电压换算、串口发送、毫秒计数、HAL 回调 |
| `port_stm32f446_cfg.h` | 编译期配置：缓冲点数、VREF/中心码/增益、TIM2 时钟、fs 范围、波特率、SysTick 接法 |
| `README.md` | 本文件：接线、CubeMX 配置、RAM 测算、移植与限制 |

依赖（由工程其它部分提供，本目录不复制）：

- `port/port.h`：平台契约（6 个必备函数 + 2 个可选削顶统计 `port_adc_get_clip` / `port_adc_get_clip_extra`、`PORT_*` 错误码、`PORT_MAX_SAMPLES`、`PORT_FS_MIN_HZ/MAX_HZ`）。
- CubeMX 生成的全局句柄：`hadc1`、`hadc2`、`htim2`、`huart2`，以及两条 DMA 流。

编译时把 `port/` 加入头文件路径（`-Iport`），例如：

```
arm-none-eabi-gcc -std=c99 -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 \
  -mfloat-abi=hard -Iport -Iport/stm32f446 -Ialg -ICore/Inc \
  -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
  -IDrivers/CMSIS/Include ...
```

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

- **输入范围是 0–3.3 V**。算法按中心 2048 码（1.65 V）换算，所以前端必须把双极性信号抬到 1.65 V 附近；超出 0–3.3 V 会削顶，幅值/相位/THD 全部失真。
- PA2/PA3 同时是 ADC123_IN2/IN3 和 TIM2_CH3/CH4 的复用脚，这里只作 USART2 使用；不要再把它们配成模拟输入或定时器输出。
- TIM2 只用内部 TRGO，不占引脚。
- 输入阻抗高的信号源要加运放缓冲；ADC 采样保持电容会在采样窗口内拉低高阻节点。

## 3. CubeMX 配置清单

### 3.1 时钟树（168 MHz，TIM2 = 84 MHz）

| 项目 | 设置 |
|---|---|
| HSE | 8 MHz 晶振 |
| PLL Source | HSE |
| PLLM / PLLN / PLLP / PLLQ | 8 / 336 / 2 / 7 |
| SYSCLK | 168 MHz |
| AHB Prescaler | /1（HCLK 168 MHz） |
| APB1 Prescaler | /4（PCLK1 42 MHz） |
| APB2 Prescaler | /2（PCLK2 84 MHz） |
| TIM2 时钟 | 84 MHz（APB1 42 MHz × 2） |
| ADC 时钟 | PCLK2 /4 = 21 MHz（F446 的 ADC 时钟上限 36 MHz） |

> **时钟口径：全工程按 84 MHz 算。** 上表就是 F446 的 168 MHz 时钟树：APB1 = 42 MHz、
> 定时器倍频 x2 = TIM2 计数时钟 84 MHz。两侧实现都写死这个口径：
> `port_stm32f446_cfg.h` 的 `PORT_TIM2_CLK_HZ = 84000000.0f`、
> `port/pc/port_sim.c` 的 `SIM_TIMER_CLK_HZ = 84000000.0f`。
> 若确实改用 180 MHz 主频（APB1 = 45 MHz、TIM2 = 90 MHz），必须**两处一起**改成
> `90000000.0f`，否则所有采样率都会偏 7.1%，而且 PC 端与上板结果对不上、掩盖移植错误。

### 3.2 ADC1 / ADC2

两片 ADC 的参数必须一致（尤其是采样时间），否则“同时采样”会变成“同时启动、不同时刻保持”。

| 项目 | ADC1 | ADC2 |
|---|---|---|
| 通道 | IN0（PA0） | IN1（PA1） |
| Resolution | 12 bits | 12 bits |
| Data Alignment | Right | Right |
| Scan Conversion Mode | Disabled | Disabled |
| Continuous Conversion Mode | Disabled | Disabled |
| Discontinuous Conversion Mode | Disabled | Disabled |
| Number of Conversion | 1 | 1 |
| External Trigger Conversion Source | TIM2 TRGO | TIM2 TRGO |
| External Trigger Conversion Edge | Rising | Rising |
| Sampling Time | 15 cycles（高阻源可 28） | 同左 |
| DMA Continuous Requests | Disabled | Disabled |
| Overrun | Overrun data overwritten | 同左 |

采样时间与 320 kHz 上限的关系（ADC 时钟 21 MHz，12 位转换固定 12 个 ADC 周期）：

| 采样周期 | 总转换周期 | 时间 | 320 kHz（3.125 µs）能否完成 |
|---|---|---|---|
| 15 | 27 | 1.286 µs | 能 |
| 28 | 40 | 1.905 µs | 能 |
| 56 | 68 | 3.238 µs | **不能** |

所以 `fs` 要跑到 320 kHz 时，采样时间最多选 28 cycles。

**ADC Common（在 ADC1 的参数页里）**：

| 项目 | 设置 |
|---|---|
| Mode | Dual regular simultaneous |
| DMA Access Mode | **Disabled**（关键，见下） |
| Delay between 2 sampling phases | 5 cycles（仅交错模式用，保持默认即可） |

> **为什么 DMA Access Mode 必须 Disabled**：F4 的“DMA 模式 2”会把 ADC1/ADC2 的结果打包进
> 公共寄存器 `ADC_CDR`，只用一个 DMA 流搬 32 位字。本层按任务要求用**两条独立 DMA 流**分别搬
> `ADC1->DR` 和 `ADC2->DR`，所以公共寄存器的 DMA 模式必须关闭。

#### 3.2.1 `port_init` 的配置校验（不满足一律返回 `PORT_ERR_IO`）

带病运行比报错更糟：配置错了照样能出数，只是数字全错。所以 `port_init` **每次调用**（含重复调用）
都先过一遍下表，任何一项不符就直接返回 `PORT_ERR_IO`，不会启动采集。

| 校验项 | 要求 | 不符的后果 |
|---|---|---|
| `ADC->CCR` 的 `MULTI[4:0]` | **必须恰好等于 `0b00110`**（dual regular simultaneous） | 独立模式 / 注入组同步 / 交错模式下两路样本不在同一时刻，相位差与增益整体错位 |
| `ADC->CCR` 的 `DMA[1:0]` | 必须为 0（关闭 DMA 模式 2） | 结果被打包进 `ADC_CDR`，两条独立 DMA 流搬不到数据 |
| `hadc1.Init.ExternalTrigConv`、`hadc2.Init.ExternalTrigConv` | 两片都必须等于 `ADC_EXTERNALTRIGCONV_T2_TRGO` | 一片被软件触发或别的定时器触发 → 不再同步，而拟合结果看不出来 |
| `hadc1.Init.ExternalTrigConvEdge`、`hadc2.Init.ExternalTrigConvEdge` | 两片都必须等于 `ADC_EXTERNALTRIGCONVEDGE_RISING` | `EXTEN = 00` 表示禁止外部触发，EXTSEL 写得再对也不会启动，采集一路超时 |
| ADC1/ADC2 **第一个规则通道**的采样时间码（`SQR3.SQ1` + `SMPR1/SMPR2`） | 两片必须相同，且通道号必须在 0..18 | 采样保持时刻不同，幅值比/相位差带上随输入频率长大的系统误差；通道号 > 18 时寄存器字段不存在 |
| `ADC1->CR1`、`ADC2->CR1` 的 `RES` | 必须为 0（12 位） | 电压换算按 12 位写死，8/10/6 位会整体偏 |
| `hadc1/hadc2.Instance`、`.DMA_Handle`、`htim2.Instance`、`huart2.Instance` | 非空 | 空句柄直接解引用 |

两点说明：

- **`0b00111` 是交错模式，不是三重。** F4 的 `MULTI[4:0]` 表里没有三重编码（ADC3 是独立的第三片，
  不参与多重模式），所以本层只放行 `0b00110` 一种组合；`0b00111`（interleaved）、`0b00101`
  （injected simultaneous only）、`0b00100`/`0b00011`（保留值）、`0b00000`（独立模式）全部拒绝。
- **采样时间为什么查寄存器而不是句柄**：F4 的 `ADC_InitTypeDef` 里没有 `SamplingTime` 字段
  （采样时间是按通道通过 `HAL_ADC_ConfigChannel` 配进 `SMPRx` 的），句柄里查不到，只能读硬件寄存器。
  本层取每片 `SQR3.SQ1` 指向的那**唯一**一个规则通道，提取它的 3 位采样时间码做比较。
- **SMPR 的通道分组别记反**（RM0390）：**SMPR2 管通道 0..9**（通道 c 在第 `c*3` 位起），
  **SMPR1 管通道 10..18**（通道 c 在第 `(c-10)*3` 位起）。反着读不会崩溃，只会把两片
  不相干的字段拿来比：真实配置 IN0=84 周期、IN1=28 周期时读到的都是 0，校验静默放行。

**校准**：本层不代做校准。CubeMX 初始化完成后、第一次采样前，两片各做一次：

```c
(void)HAL_ADCEx_Calibration_Start(&hadc1);
(void)HAL_ADCEx_Calibration_Start(&hadc2);
```

两片都校准，否则两路增益/偏置不一致，会直接变成幅值比和相位差的系统误差。

### 3.3 DMA

| ADC | DMA | Stream | Channel | 方向 | 模式 | 外设宽度 | 内存宽度 | 内存自增 | 优先级 |
|---|---|---|---|---|---|---|---|---|---|
| ADC1 | DMA2 | Stream 0 | Channel 0 | Peripheral → Memory | Normal | Half Word | Half Word | Enabled | High |
| ADC2 | DMA2 | Stream 2 | Channel 1 | Peripheral → Memory | Normal | Half Word | Half Word | Enabled | High |

- 两条流都要在 **NVIC** 里使能：`DMA2_Stream0_IRQn`、`DMA2_Stream2_IRQn`，抢占优先级建议 5、子优先级 0。
- 不使能 NVIC 时 DMA 照样搬完数据，但完成回调不会进，`port_adc_wait` 只能等到超时。
- FIFO 关闭，Burst 单次即可；F446 上 ADC1/ADC2 的 DMA 请求固定在 DMA2。

### 3.4 TIM2

| 项目 | 设置 |
|---|---|
| Clock Source | Internal Clock |
| Prescaler | 0（代码里也会写 0） |
| Counter Mode | Up |
| Auto-reload Preload | Disabled |
| ARR | 26249（3.2 kHz 默认值，代码按目标 fs 重写） |
| Trigger Event Selection (TRGO) | Update Event |
| NVIC | 不需要（不用定时器中断） |

`port_init` 会再写一遍 PSC=0 和 TRGO=Update，防止 CubeMX 里漏配。

### 3.5 USART2

| 项目 | 设置 |
|---|---|
| Mode | Asynchronous |
| Baud Rate | 115200 |
| Word Length | 8 bits |
| Parity | None |
| Stop Bits | 1 |
| Hardware Flow Control | None |
| Over Sampling | 16 |
| Pins | PA2 / PA3（AF7） |
| DMA / NVIC | 不需要（阻塞发送） |

### 3.6 SysTick

HAL 默认 1 kHz。本层默认**不定义** `SysTick_Handler`（避免和 CubeMX 生成的 `stm32f4xx_it.c` 重复），
需要在该函数里补一行：

```c
/* stm32f4xx_it.c */
extern void port_systick_tick(void);

void SysTick_Handler(void)
{
    HAL_IncTick();          /* HAL 的超时/延时依赖它 */
    port_systick_tick();    /* 本层的毫秒计数 */
}
```

如果希望本层自己定义 Handler：把 `PORT_SYSTICK_OWNS_HANDLER` 设为 1，并删掉 `stm32f4xx_it.c`
里的 `SysTick_Handler`，否则链接会报重复定义。

> 不接这一行，`port_millis()` 恒为 0，`port_adc_wait` 会立刻返回 `PORT_ERR_TIMEOUT`。

### 3.7 与 CubeMX 初始化代码的调用顺序

`port_init` 不生成时钟树和 GPIO，也不调用 CubeMX 的 `MX_*_Init`。main 里必须按下面顺序：

```c
HAL_Init();
SystemClock_Config();
MX_GPIO_Init();
MX_DMA_Init();
MX_ADC1_Init();       /* 含 HAL_ADCEx_MultiModeConfigChannel */
MX_ADC2_Init();
MX_TIM2_Init();
MX_USART2_UART_Init();

(void)HAL_ADCEx_Calibration_Start(&hadc1);
(void)HAL_ADCEx_Calibration_Start(&hadc2);

/* 之后才进入 app_fw_main.c 的流程，port_init 每轮都会被调用 */
```

`port_init` 可重复调用（固件主流程每轮都调）：外设只在第一次调用时初始化，之后每次调用
只丢弃未取走的采集并清状态，不改采样率、不重置串口；毫秒计数只在第一次成功初始化时清零，
之后保持单调递增。

## 4. 采样率与定时器

TIM2 计数时钟 84 MHz，PSC = 0：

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

说明：

- 任务文字里的“3.2 kHz → 26250”是分频数（divider），减一后 ARR = 26249；“320 kHz → 262”是 ARR。
- 64 kHz 和 320 kHz 在 84 MHz 下都不能整除，代码四舍五入取分频数；实际值由
  `port_adc_set_rate` 回填。
- **调用者必须把回填的 `actual_hz` 填进 `et_config_t.fs` / 估频函数**，不能填目标值；
  否则频率、相位、THD 都会按错误的时基计算。
- 本层按 16 位上限检查 ARR（`1..65535`），换到 16 位定时器的 MCU 也能用。F446 的 TIM2 实际是
  32 位，若确实需要更低的 fs，可自行放宽该检查。
- 采样率量化是**固定频偏**，不是抖动：每个采样周期都是 `(ARR+1)/84 MHz`，没有累积抖动。

## 5. 电压换算与削顶检测

### 5.1 原始码 -> 电压

12 位、VDDA = 3.3 V、单极性、中心 2048：

```
V = (code - 2048) / 4096 * 3.3 * GAIN + OFFSET
```

- 1 LSB = 3.3 / 4096 = 0.8057 mV。
- code = 0 → −1.6500 V；code = 4095 → +1.6492 V。
- 宏在 `port_stm32f446_cfg.h`：`PORT_ADC_VREF_V`、`PORT_ADC_FULL_SCALE`、`PORT_ADC_MID_CODE`、
  `PORT_ADC_IN_GAIN`/`PORT_ADC_IN_OFFSET_V`、`PORT_ADC_OUT_GAIN`/`PORT_ADC_OUT_OFFSET_V`。
- 前端有 1/2 分压就把 GAIN 设 2；运放失调用 OFFSET 扣，单位 V。

### 5.2 削顶检测（三类判据）

前端一旦饱和，波形被削平，**最小二乘拟合照样给出很小的残差**（`res_pp` 反而更小），
看上去像一次干净测量，实际幅值、相位、THD 全部失真。只看 `raw == 0 / 4095` 只能抓住
"撞到 ADC 量程"的那一种；前端在到达端点之前就限幅时（真幅值 500 码只量到 359 码，
raw 停在 1748~2348），端点码永远是 0，端点判据全 0。所以本层统计三类点：

| 计数 | 判据 | 说明 |
|---|---|---|
| `lo` / `hi` | `raw == 0` / `raw == 4095` | 撞到 ADC 量程端点 |
| `near` | `\|raw - 2048\| >= PORT_ADC_CLIP_LEVEL`（默认 1900 码） | 已压到满量程附近（离端点不到 148 码） |
| `flat` / `max_run` | 连续同码长度 >= `PORT_ADC_CLIP_FLAT_RUN`（默认 3）且偏离中点 >= `PORT_ADC_CLIP_FLAT_MIN`（默认 200） | 硬限幅把波形顶部削平后留下的等码平台；`max_run` 是最长一段 |

```c
uint32_t lo, hi, near_n, flat_n, max_run;

if (port_adc_get_clip(&lo, &hi) != PORT_OK) {
    return;                                   /* 平台没实现，跳过 */
}
if ((lo > n / 100u) || (hi > n / 100u) ||     /* n 为单路点数 */
    (port_adc_get_clip_extra(&near_n, &flat_n, &max_run) == PORT_OK &&
     (near_n > n / 100u ||
      (max_run >= 周期点数的 10% && flat_n > n / 100u)))) {
    return;                                   /* 本次测量不可信 */
}
```

为什么要按周期而不是按点数判平台：100 Hz、粗采 64 kHz 时每周期 640 点，干净正弦在峰顶
会因量化连续出现 6~8 个同码点（约占周期 1%），直接按"超过 n/100"判会误报；真正被限幅
削平（限到幅值 60%）的平台约占周期 29.5%，两者差一个数量级。主流程的做法是
`max_run >= max(3, 10% × fs/f)`，见 `app/app_fw_main.c` 的 `et_fw_check_clip`。

口径（与 `port/port.h` 的注释一致）：

| 项 | 说明 |
|---|---|
| 统计对象 | 最近一次 `port_adc_wait` 返回 `PORT_OK` 的那次采集 |
| 清零时机 | 每次 `port_adc_start`（以及 `port_init`）清零；超时/出错没交付数据的采集不更新计数 |
| 实现位置 | `port_adc_wait` 里两路 DMA 都完成、触发已停之后扫一遍（不在中断里扫 4096 点） |
| 计数关系 | 三类计数都是两路（in + out）合计；`max_run` 取两路中较长的那一段 |
| PC 仿真 | 默认恒返回 0/0/0；设置 `ET_SIM_CLIP=<码数>` 后按真实限幅注入并统计 |

阈值都在 `port_stm32f446_cfg.h` 里可配（`PORT_ADC_CLIP_LEVEL` / `PORT_ADC_CLIP_FLAT_RUN` /
`PORT_ADC_CLIP_FLAT_MIN`）；端点码可换 `PORT_ADC_CLIP_LO_CODE` / `PORT_ADC_CLIP_HI_CODE`。
平台不实现时把 `port.h` 的 `PORT_HAS_CLIP` / `PORT_HAS_CLIP_EXTRA` 改成 0，主流程自动跳过。

### 5.3 结果帧 status 字节：主流程错误码

`app/app_fw_main.c` 的每一段失败都会发一帧 `status = ET_FW_ERR_*`、其余字段全 0 的结果帧。
主机因此能区分两种“没数据”：

- **一帧都收不到** → 设备挂了 / 串口断了 / 供电掉了（主机侧只能等超时）；
- **收到帧但 `status != 0`** → 这一轮测量失败，`status` 直接指出断在哪一步。

| `status` | 常量 | 含义 |
|---|---|---|
| 0 | `ET_FW_OK` | 本轮成功 |
| 1 | `ET_FW_ERR_INIT` | `port_init` 失败（配置校验没过 / 句柄空） |
| 2 | `ET_FW_ERR_RATE` | `port_adc_set_rate` 失败或没回填实际采样率 |
| 3 | `ET_FW_ERR_START` | `port_adc_start` 失败（含 BUSY） |
| 4 | `ET_FW_ERR_WAIT` | `port_adc_wait` 失败 / 超时 / 点数不符 |
| 5 | `ET_FW_ERR_EST` | `et_estimate_freq` 失败 |
| 6 | `ET_FW_ERR_REFINE` | `et_refine_freq` 失败 |
| 7 | `ET_FW_ERR_RANGE` | 估出频率超出 100 Hz–10 kHz（判据留 0.1% 余量，即 99.9 Hz–10.01 kHz；99.5 Hz 仍判 7） |
| 8 | `ET_FW_ERR_PROCESS` | `et_process` 失败（算法层错误码不单独进帧） |
| 9 | `ET_FW_ERR_PACK` | `et_pack_frame` 失败 |
| 10 | `ET_FW_ERR_SEND` | `port_send_frame` 失败（这一帧没到主机，主机侧表现为超时） |
| 11 | `ET_FW_ERR_CLIP` | 前端削顶：端点码 / 近轨点任一 > n/100，或等码平台长度达到周期的 10% 且点数 > n/100 |

> 帧里的 `status` 只表达“主流程走到哪一步断了”，不承载算法层 `ET_ERR_*`：`et_process` 一失败
> 就按 `ET_FW_ERR_PROCESS(8)` 上报，所以 1..11 这套码在帧内自洽、无歧义。
> 序号 `seq` 按“确实发出去的帧”递增，**失败帧也占一个序号**，主机可以用它发现丢帧。

## 6. RAM 占用测算

### 6.1 本层静态占用

本层按最大点数 4096 静态分配，精采 1024 点复用同一组缓冲：

| 缓冲 | 4096 点（默认） |
|---|---|
| `s_raw_in`（uint16，DMA 目标） | 8,192 B |
| `s_raw_out`（uint16，DMA 目标） | 8,192 B |
| `s_volt_in`（float，交算法） | 16,384 B |
| `s_volt_out`（float，交算法） | 16,384 B |
| **合计** | **49,152 B（48 KB）** |

另有约 20 B 状态变量。全部是 file-static，无 malloc。
任务文字里的“1024 点 × 2 通道 × 4 B = 8 KB”只是**精采**阶段的 float 缓冲；
因为粗采要 4096 点，静态上限必须按 4096 点算，即 48 KB。
若把 `PORT_ADC_MAX_POINTS` 改小到 1024，缓冲是 12 KB，但契约的
`PORT_MAX_SAMPLES=4096` 与粗采 4096 点就无法满足，编译期检查会报错。

### 6.2 算法层静态占用（必须一起算）

`alg/et_fit.c` 的静态数组：

- 法方程与系数：`s_g[17][17]` + `s_rhs/s_phi/s_theta[17]` + `s_ang/s_dang[8]` = **1,424 B**。
- 自动估频 FFT：`2 × ET_MAX_FFT × 4 B`，而 `ET_MAX_FFT = ET_FFT_PAD × ET_MAX_N`。

| 编译配置 | FFT 工作区 | 算法静态合计 |
|---|---|---|
| `ET_MAX_N=4096, ET_FFT_PAD=1` | 32,768 B | 34,192 B（33.4 KB） |
| `ET_MAX_N=4096, ET_FFT_PAD=2` | 65,536 B | 66,960 B（65.4 KB） |
| `ET_MAX_N=4096, ET_FFT_PAD=4`（**工程默认**） | 131,072 B | 132,496 B（129.4 KB） |
| `ET_MAX_N=1024, ET_FFT_PAD=2`（仅改小粗采时） | 16,384 B | 17,808 B（17.4 KB） |

> **工程默认配置 `ET_MAX_N=4096 + ET_FFT_PAD=4` 单是 FFT 工作区就 128 KB，F446 的 128 KB SRAM
> 装不下。** 上板必须用 `-DET_MAX_N=4096 -DET_FFT_PAD=1` 重新编译算法。
> 这不是本层造成的，但会直接决定本层能不能用 4096 点。

### 6.3 组合结论（F446：128 KB SRAM = 112 KB SRAM1 + 16 KB SRAM2，另有 64 KB CCM）

| 方案 | 本层 | 算法 | 合计 | 剩余（栈/HAL/其它） | 评价 |
|---|---|---|---|---|---|
| 4096 点 + `ET_FFT_PAD=1` | 48.0 KB | 33.4 KB | **81.4 KB** | 约 46.6 KB | **推荐** |
| 4096 点 + `ET_FFT_PAD=2` | 48.0 KB | 65.4 KB | 113.4 KB | 约 14.6 KB | 太紧，不建议 |
| 4096 点 + `ET_FFT_PAD=4` | 48.0 KB | 129.4 KB | 177.4 KB | 放不下 | 不可行 |
| 4096 点 + float 缓冲放 CCM | SRAM 16.0 KB | 33.4 KB | **49.4 KB SRAM + 32 KB CCM** | 约 78.6 KB | 最宽裕 |

### 6.4 粗采 4096 点怎么处理才不爆 RAM

粗采**必须**是 4096 点，不能降成 1024：

- 粗采固定 64 kHz，4096 点的频率分辨率是 15.625 Hz/bin；100 Hz 信号落在第 6.4 个 bin。
- 若改成 1024 点，bin 变成 62.5 Hz，100 Hz 只有 1.6 个 bin，FFT 三点插值无法可靠估频。
- 算法 `et_estimate_freq` 还要求 n 是 2 的幂且 n ≤ ET_MAX_N；粗采 4096 要求 `ET_MAX_N=4096`。

在“必须 4096 点”的前提下，按代价从低到高：

1. **把 `ET_FFT_PAD` 从默认 4 降到 1**（必做）。算法 FFT 从 129.4 KB 降到 33.4 KB，总占用
   从 177.4 KB 降到 81.4 KB。代价：三点插值系统偏差从约 0.001 bin 升到约 0.14 bin；
   64 kHz/4096 点下 0.14 bin ≈ 2.2 Hz，对 10 kHz 是 0.022%，而且后面还有 `et_refine_freq`
   做最小二乘细化，粗采完全够用。
2. **float 缓冲放 CCM**。`s_volt_in/s_volt_out` 在 4096 点下共 32 KB，用链接脚本的 `.ccmram`
   段 + `__attribute__((section(".ccmram")))` 放 CCM（0x10000000，64 KB，CPU 可访问、DMA 不可访问）。
   原始码缓冲 `s_raw_*` 必须留在 SRAM（DMA 要写）。这样 SRAM 侧本层只占 16 KB，
   总 SRAM 约 49.4 KB，CCM 32 KB。
3. **同时把算法 FFT 工作区也放 CCM**（需改 `et_fit.c` 的数组段属性或链接脚本），
   SRAM 还能再省 32 KB；这不是本层的改动，属于算法/链接配置。
4. **换更大 RAM 的 MCU**（F429/F439 192 KB、H7 系列）。最后手段。

**不要**用“DMA 回调里边采边把 uint16 原地转 float”的做法：uint16 与 float 宽度不同，
原地转换会覆盖尚未读取的原始码；算法要的是完整两路序列。

## 7. 移植到其它 MCU 要改哪几处

1. **`port_stm32f446_cfg.h`**：`PORT_TIM2_CLK_HZ`（定时器计数时钟）、`PORT_FS_MIN/MAX_HZ`、
   `PORT_ADC_MAX_POINTS`、`PORT_ADC_VREF_V`、串口波特率、SysTick 接法。
2. **`port_stm32f446.c` 的 HAL 调用与句柄**：`hadc1/hadc2/htim2/huart2` 换成新芯片的句柄；
   `HAL_ADC_Start_DMA/Stop_DMA`、`HAL_TIM_Base_Start/Stop`、`HAL_UART_Transmit` 的 API 名。
3. **多重模式与同步配置检查**：`ADC->CCR` 的 MULTI/DMA 位、`hadc*.Init.ExternalTrigConv`、
   两片采样时间码都是 F4 特有的写法；换成 G4/H7/L4 时要改成对应寄存器（或删掉检查、改用
   CubeMX 的 dual mode 配置）。**这些检查不能省**：配错了系统照样出数，只是数字全错。
4. **DMA 映射**：F446 是 ADC1→DMA2 Stream0 Ch0、ADC2→DMA2 Stream2 Ch1；换芯片要查参考手册的
   DMA 请求表，改 Stream/Channel，并改 NVIC 中断名。
5. **定时器位宽与时钟**：16 位定时器决定最低 fs；换 32 位定时器可放宽。定时器时钟变了要同步改宏。
6. **双 ADC 同步能力**：新 MCU 若没有“双 ADC 同时采样”，只能单 ADC 交替采样，两路之间有固定
   时间差；10 kHz 下这个时间差会直接变成相位误差，必须改成两片 ADC 同时采样或外加采样保持。
7. **SysTick/RTOS tick**：裸机按第 3.6 节接；用 FreeRTOS 时把 `port_systick_tick()` 挂到
   1 kHz 的 tick 钩子里，或直接用 `HAL_GetTick()` 替换 `port_millis()` 的实现。
8. **削顶统计**：`port_adc_get_clip` 是可选扩展。新移植层要么实现它（统计两路 raw 的端点码点数），
   要么把 `port.h` 的 `PORT_HAS_CLIP` 改成 0 —— 后者会让主流程跳过削顶判据，前端饱和时又会
   给出“很干净”的假结果。

`port/port.h` 的签名与 `alg/`、`app/app_fw_main.c` 不动，这是平台隔离的全部意义。

## 8. 已知限制

1. **320 kHz 不能精确得到**：84 MHz / 320 kHz = 262.5，只能取 262 或 263，实际 320,610.69 或
   319,391.62 Hz，误差 0.19%。64 kHz 同样不能整除，实际 63,975.63 Hz（−0.038%）。
   必须用回填的 actual 填 `et_config_t.fs`。
2. **缓冲按 4096 点静态分配**：默认占 48 KB，改小 `PORT_ADC_MAX_POINTS` 会违反契约
   （`PORT_MAX_SAMPLES` 默认 4096，粗采需要），编译期 `#error` 会拦住。
3. **两片 ADC 采样时间必须一致**：不一致时“同时启动”不等于“同时保持”，高频下会引入相位误差。
4. **ADC 时钟上限 36 MHz**：21 MHz 下 320 kHz 只能用 15/28 cycles 采样；56 cycles 会超时。
5. **本层不做校准**：上电后要自己调 `HAL_ADCEx_Calibration_Start`，两片都做。
6. **覆盖了全局 HAL 回调**：`HAL_ADC_ConvCpltCallback`、`HAL_ADC_ErrorCallback` 由本层实现；
   工程里若还有其它 ADC 用这两个回调，需要合并处理。
7. **非线程安全**：`port_adc_start` / `port_adc_wait` 不能被多个任务同时调用；RTOS 下请加互斥。
8. **SysTick 必须接**：不接 `port_systick_tick()` 时 `port_millis()` 恒为 0，等待会立刻超时。
9. **串口是阻塞发送**：60 字节帧在 115200 下约 5.2 ms；10 Hz 发帧占 CPU 约 5%。要省 CPU 按
   `port_send_frame` 注释里的步骤改 DMA。
10. **DMA 缓冲不能放 CCM**：`s_raw_*` 由 DMA 写，必须在 SRAM；只有 `s_volt_*` 可以搬 CCM。
11. **每次 start 会覆盖上次数据**：`port_adc_wait` 返回的指针在下一次 `port_adc_start`
   或 `port_init` 后失效，算法必须在此之前用完或拷走。
12. **port_init 会丢弃在采数据**：固件主流程每轮开头调用它是安全的；不要在 start 与 wait 之间调用。
13. **输入必须 0–3.3 V**：超出会削顶；负电压直接损坏引脚，前端要加偏置和保护。削顶由
    `port_adc_get_clip`（端点码）与 `port_adc_get_clip_extra`（近轨点、等码平台）统计，
    主流程按 1% 门限判 `ET_FW_ERR_CLIP`（见 5.2 节），但判据只能告诉你"这批数据不可信"，
    救不回已经被削平的波形。前端在到达端点之前限幅（真幅值 500 码只量到 359 码）时，
    端点码永远是 0，只能靠等码平台判据发现。
14. **没有过采样/平均**：12 位 ENOB 取决于模拟前端；F446 不支持 ADC 硬件过采样，只能软件平均，
    会增加采集时间。
15. **TIM2 是 32 位但本层按 16 位检查**：这是为了兼容 16 位定时器；要更低 fs 可自行放宽。
16. **契约语义**：还没 start 就 wait 返回 `PORT_ERR_BUSY`；`port_send_frame` 的 len=0 或空指针
    返回 `PORT_ERR_PARAM`；发送失败统一归 `PORT_ERR_IO`（HAL 的 BUSY/TIMEOUT 不往外透传）。

## 9. 快速接入

main 里的外设初始化顺序见 3.7 节。进入固件主流程后，一轮的端口调用顺序是：

```c
#include "app_fw_main.h"   /* ET_FW_ERR_* 与 et_fw_run() 的唯一公开来源 */

/* 1) 平台初始化（app_fw_main.c 每轮开头都会调，幂等） */
if (port_init() != PORT_OK) { return ET_FW_ERR_INIT; }

float fs_c = 0.0f;
float fs_f = 0.0f;
float f0 = 0.0f;          /* 由粗采估频 + 细化得到 */
uint16_t seq = 0u;
const float *in = NULL;
const float *out = NULL;
uint32_t n = 0;

/* 2) 粗采：64 kHz、4096 点，估频 */
if (port_adc_set_rate(64000.0f, &fs_c) != PORT_OK) { return ET_FW_ERR_RATE; }
if (port_adc_start(4096u) != PORT_OK) { return ET_FW_ERR_START; }
if (port_adc_wait(1000u, &in, &out, &n) != PORT_OK) { return ET_FW_ERR_WAIT; }
/* 算法：et_estimate_freq(in, n, fs_c, ...) + et_refine_freq(...) 得到 f0 */

/* 3) 精采：32*f0、1024 点，拟合 */
float target = 32.0f * f0;
if (target < PORT_FS_MIN_HZ) { target = PORT_FS_MIN_HZ; }  /* 100 Hz：32*99.99 = 3199.7 */
if (target > PORT_FS_MAX_HZ) { target = PORT_FS_MAX_HZ; }
if (port_adc_set_rate(target, &fs_f) != PORT_OK) { return ET_FW_ERR_RATE; }
if (port_adc_start(1024u) != PORT_OK) { return ET_FW_ERR_START; }
if (port_adc_wait(1000u, &in, &out, &n) != PORT_OK) { return ET_FW_ERR_WAIT; }

et_config_t cfg = { fs_f, f0, 3u, 3u, 1u, n };
et_result_t res;
if (et_process(in, out, &cfg, &res) == ET_OK) {
    uint8_t frame[ET_FRAME_LEN];
    if (et_pack_frame(&res, seq++, frame, sizeof frame) == ET_OK) {
        (void)port_send_frame(frame, ET_FRAME_LEN);
    }
}
```

- `et_config_t` 的字段顺序是 `{ fs, f0, m_in, m_out, use_dc, n }`。
- `et_pack_frame` 成功返回 **`ET_OK(0)`**，不是帧长；写成 `== ET_FRAME_LEN` 条件恒假，
  一帧都发不出去。另外 `ET_FW_ERR_*` 定义在 `app/app_fw_main.h`，不包含该头直接用会编译失败。
- `port_adc_wait` 的超时要大于 `n / fs`：4096 点在 64 kHz 下约 64 ms，1024 点在 3.2 kHz 下
  是 320 ms，建议统一给 1000 ms。
- `port_adc_wait` 成功后数据立即可用；下一次 `port_adc_start` 或 `port_init` 会覆盖它。

## 10. 编译验证状态（2026-11-30）

- **ARM 工具链**：本机 `where.exe arm-none-eabi-gcc` 无结果，未安装 ARM 交叉编译器，
  因此**没有做 ARM 目标编译**，也没有上板/示波器验证。
- **主机语法检查**：MinGW-W64 gcc 16.1.0，`-std=c99 -Wall -Wextra -Wpedantic -fsyntax-only`，
  直接使用仓库里的正式 `port/port.h`，HAL 侧用最小 `stm32f4xx_hal.h` 桩头；
  两种配置（默认 4096 点、自带 SysTick Handler）全部 `EXIT=0`，无警告。
- **主机数值自检**：假寄存器 + 假 HAL 的 `host_test.c`，**60 项**检查全部 PASS，关键实测值：
  - 3.2 kHz → ARR 26249，actual 3200.00 Hz；
  - 10 kHz → ARR 8399，actual 10000.00 Hz；
  - 64 kHz（粗采）→ ARR 1312，actual 63975.63 Hz；
  - 320 kHz → ARR 262，actual 319391.62 Hz；
  - 4096 点采集成功路径 → n = 4096，零码换算 −1.650000 V；
  - 60 字节帧发送超时 → 55 ms（50 ms 余量 + 5 ms 传输）；
  - 重复 `port_init` 后毫秒计数保持（millis = 2），且未取走的采集被丢弃；
  - `port_init` 配置校验负例 11 条全部返回 `PORT_ERR_IO`：`MULTI` = `0b00111` / `0b00101` /
    `0b00100` / `0b00011` / `0b00000`、ADC1 触发源改 `T1_CC1`、ADC2 改 `T3_TRGO`、
    `EXTEN = NONE`、通道号 19、`SMPR2` 里 IN0=84cy / IN1=28cy、打开 DMA 模式 2；
    另有正例：通道 10/11 都在 `SMPR1`、字段偏移 0 与 3，时间码相同 → 放行；
  - 削顶统计（端点码）：输入 10 个 `raw == 0`、输出 10 个 `raw == 4095` → `lo = 10`、`hi = 10`，
    `lo + hi = 20 > n/100 = 10` 判超标；再跑一次干净采集，计数回到 `0 / 0`；
  - 削顶统计（±300 码限幅，raw 1748/2348 交替、每段 64 点）：`lo = 0`、`hi = 0`、`near = 0`，
    但 `flat = 2048`、`max_run = 64`，按平台判据检出；
  - 削顶统计（近轨）：raw 3950（偏离中点 1902 码）每路 100 点 → `near = 200`、`flat = 200`、
    `max_run = 100`，按 `near > n/100` 检出。
- 这些只证明**语法与纯逻辑**，不证明 HAL 版本兼容、寄存器时序或模拟性能。上板前必须用
  CubeMX 工程实际编译，并用示波器/信号源核对采样率与两路相位差。

验证脚本在 `_AI处理文件/_work/port_verify/`（不是交付物）：

```
gcc -std=c99 -Wall -Wextra -Wpedantic -fsyntax-only \
    -Iport -Iport/stm32f446 -I_AI处理文件/_work/port_verify/stub \
    port/stm32f446/port_stm32f446.c

gcc -std=c99 -Wall -Wextra -O2 \
    -Iport -Iport/stm32f446 -I_AI处理文件/_work/port_verify/stub \
    _AI处理文件/_work/port_verify/host_test.c port/stm32f446/port_stm32f446.c \
    -o %TEMP%/et_port_host_test.exe && %TEMP%/et_port_host_test.exe
```
