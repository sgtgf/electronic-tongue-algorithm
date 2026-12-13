# 电子舌正弦拟合算法（C 核心）

> **English**: single-tone sine least-squares fitting (DC + m-th harmonics) on the excitation/response channels of an electronic tongue. Outputs amplitude, frequency, phase, THD, residual, gain, phase difference and frequency difference in one 60-byte frame. C99, float-only, zero `malloc`, no vendor headers — port to another MCU by editing `port/` only.

对电子舌的**输入激励**与**输出响应**两路同步采样做单频正弦最小二乘拟合（含直流与 m 阶谐波），
输出两路的幅值、频率、相位、THD、残差，以及两者的增益、相位差、频率差，打包成一帧 60 字节上报。

**算法只做拟合与参数对比，不做液体/浓度分类**——分类在上位机，用拟合出的参数向量去做。

硬约束：C99、全 `float`、全静态分配（无 `malloc`）、全中文注释；`alg/` 只依赖标准 C，
不含 `stdio.h`、不含任何厂商头文件。目标平台 STM32F446，换芯片只改 `port/`。

---

## 1. 目录结构与隔离边界

```
电子舌算法/
├── alg/                        算法层（只依赖标准 C99）
│   ├── et_types.h              公共类型、结构体、错误码
│   ├── et_config.h             编译期配置（ET_MAX_N / ET_MAX_M / ET_FFT_PAD / 帧长）
│   ├── et_fit.h / et_fit.c     单通道拟合 + FFT 估频 + 最小二乘频率细化
│   ├── et_compare.h / .c       增益 / 相位差 / 频率差
│   ├── et_frame.h / .c         60 字节结果帧 + CRC16
│   └── et_api.h                et_process：双通道拟合并对比（对外聚合入口；估频/细化在 et_fit.h）
├── app/
│   ├── app_main.c              PC 端：读 CSV → 拟合 → 打印 → 写结果 CSV
│   ├── app_fw_main.h            固件主流程公开接口：ET_FW_ERR_*（1..11）+ et_fw_run()
│   └── app_fw_main.c           固件主流程（只 include port.h + et_api.h + 自己的头）
├── port/
│   ├── port.h                  平台契约：6 个函数，签名固定
│   ├── pc/
│   │   ├── port_csv.h / .c     PC 移植层：CSV 读写
│   │   └── port_sim.c          PC 移植层：合成信号 + 定时器分频模拟 + 结果帧解析
│   └── stm32f446/              STM32F446 移植层（ADC+DMA / TIM / UART，由移植任务另行提供）
├── test/
│   ├── test_fit.c              算法自检：16 组用例 / 181 条判据
│   └── test_freq_acc.c         频率估计精度自检：4 组 / 20 条判据
├── Makefile
└── README.md
```

### 隔离边界（谁可以 include 什么）

| 层 | 允许 include | 禁止 | 换芯片是否改动 |
|---|---|---|---|
| `alg/` | `stdint.h` `math.h` `string.h` + 自身头文件 | `stdio.h`、任何厂商头文件 | **不改** |
| `app/app_fw_main.c` | `port.h`、`et_api.h`、`app_fw_main.h`、`stdint.h`、`stddef.h` | 厂商头文件、`stdio.h` | **不改** |
| `port/port.h` | `stdint.h` | 算法内部头文件 | 不改（契约） |
| `port/pc/*`、`port/stm32f446/*` | 任意（本层就是适配层） | — | **只改这里** |
| `app/app_main.c`、`test/*` | 任意（PC 侧工具） | — | 不参与固件 |

判据：`grep -h "^#include" alg/*.c alg/*.h app/app_fw_main.c | sort -u` 只应出现
`<stdint.h> <math.h> <string.h> <stddef.h>`、`alg/` 自身头文件与 `port.h`；
出现 `stdio.h`、`stm32f4xx*.h`、`HAL_*`、CMSIS 即越界（当前实测：0 处）。

---

## 2. 编译与运行（mingw32-make 可用；也可用 gcc 直编）

**以下命令实测 0 warning**（gcc 16.1.0，`-std=c99 -O2 -Wall -Wextra`）：

### 2.1 固件主流程 + PC 仿真移植层（上板配置，必带容量宏）

```bash
gcc -std=c99 -O2 -Wall -Wextra -DET_MAX_N=4096 -DET_FFT_PAD=1 \
    -Ialg -Iapp -Iport \
    alg/et_fit.c alg/et_compare.c alg/et_frame.c \
    port/pc/port_sim.c app/app_fw_main.c -o et_fw_board.exe -lm

# 与 CubeMX/Keil 工程的 main 一起链接时，用 -DET_FW_NO_MAIN 关掉这里的 main（见 app/app_fw_main.h）
gcc -std=c99 -O2 -Wall -Wextra -DET_FW_NO_MAIN -DET_MAX_N=4096 -DET_FFT_PAD=1 \
    -Ialg -Iapp -Iport -c app/app_fw_main.c -o app_fw_main.o
```

上板一律用这组宏：`ET_FFT_PAD=1` 把 FFT 静态工作区从 128 KiB 降到 32 KiB（见 §8）。
PC 上想跑默认精度版可去掉两个宏、产物改回 `et_fw.exe`（`mingw32-make` 两个都编）。

### 2.2 PC 端 CSV 工具

```bash
gcc -std=c99 -O2 -Wall -Wextra -Ialg -Iport -Iport/pc \
    alg/et_fit.c alg/et_compare.c alg/et_frame.c \
    port/pc/port_csv.c app/app_main.c -o et_app.exe -lm
```

### 2.3 自检程序

```bash
gcc -std=c99 -O2 -Wall -Wextra -Ialg -Iapp -Iport -Iport/pc \
    alg/et_fit.c alg/et_compare.c alg/et_frame.c \
    test/test_fit.c -o test_fit.exe -lm

gcc -std=c99 -O2 -Wall -Wextra -Ialg -Iport -Iport/pc \
    alg/et_fit.c alg/et_compare.c alg/et_frame.c \
    test/test_freq_acc.c -o freq_acc.exe -lm
```

> 自检程序保留默认 `ET_FFT_PAD=4`（估频最准）。给自检加上板宏会让 Test 3 的
> 1000 Hz 纯音判据退化到 1.42e-3（>1e-3，实测见 §6）：上板宏只用于固件目标。

### 2.4 运行

```bash
./et_fw.exe                  # 跑一轮完整流程（默认场景 1 kHz / 1% 噪声 / 增益 0.8 / +30 度）
ET_SIM_CASE=1 ./et_fw.exe    # 5 kHz 场景
ET_SIM_CASE=2 ./et_fw.exe    # 200 Hz 场景
ET_SIM_CASE=3 ./et_fw.exe    # 100 Hz 下边界（修复点 A 的回归用例，应返回 0）
ET_SIM_CASE=4 ./et_fw.exe    # 99.5 Hz 越界（应返回 7，证明 0.1% 余量没放进边界外）
ET_SIM_CASE=5 ./et_fw.exe    # 10 kHz 上边界（应返回 0）
ET_SIM_CLIP=300 ./et_fw.exe  # ±300 码前端限幅（应返回 11，修复点 B 的回归用例）
./test_fit.exe               # 算法自检，退出码 0 表示全过
./freq_acc.exe               # 频率精度自检，退出码 0 表示全过
./et_app.exe in.csv out.csv 10000 1000 3 3 1   # 读 CSV -> 拟合 -> 写结果 CSV
```

> `et_app` 的 `f0=0`（自动估频）要求输入点数 `n` 是 2 的幂（FFT 估频器的约束），
> 否则 `et_process` 返回 `ET_ERR_N(1)`；`f0>0` 时输入频率固定、但输出仍会做
> ±1 bin 的频差细化，此时 `n` 不要求是 2 的幂。

Windows PowerShell 下设置环境变量用 `$env:ET_SIM_CASE='1'; ./et_fw.exe`。

Makefile 里已加 `et_app`/`test_fit`/`et_fw`/`freq_acc` 目标（`mingw32-make` 一次编四个），以及上板专用的 `et_fw_board`（写死 `-DET_MAX_N=4096 -DET_FFT_PAD=1`）；本机 `mingw32-make` 可用，上面几条 gcc 命令与它等价。

编译开关：

| 宏 | 默认 | 作用 |
|---|---|---|
| `ET_FW_LOOP` | 0 | 0：主流程跑一轮就返回；1：无限循环，出错才退出（`-DET_FW_LOOP=1`） |
| `ET_MAX_N` | 4096 | 单次处理最大点数，同时决定 FFT 工作区上限 |
| `ET_MAX_M` | 8 | 最大谐波阶数 |
| `ET_FFT_PAD` | 4 | 估频补零倍数；PC 保持 4（最准），上板用 1（见 §8 内存） |
| `ET_REFINE_FREQ_DIFF` | 1 | 1：输出频率独立细化，`freq_diff_hz` 有物理意义；0：输出沿用 f_in，频率差恒 0 |
| `ET_FIT_PHASE_ERR_DEG` | 3.0 | 拟合相位误差上界（180·\|df\|·n/fs）：超过它才按独立频率拟合输出，否则同频共模 |
| `PORT_MAX_SAMPLES` | 4096 | 移植层单次采集最大点数 |

---

## 3. 一次测量的完整流程（固件主流程 `app/app_fw_main.c`）

```
port_init()                         外设初始化
   │
   ├─ 第一段 粗采 ────────────────────────────────────────────
   │   port_adc_set_rate(64000, &fs1)      回填实际采样率 fs1（≠ 64000）
   │   port_adc_start(4096)
   │   port_adc_wait(1000 ms, &in, &out, &n)
   │   et_estimate_freq(in, 4096, fs1, &f0)          FFT + 三点抛物线，误差 ~4e-5
   │   et_refine_freq(in, 4096, fs1, f0, &f0')       局部最小二乘细化，误差 ~2e-6
   │   查削顶（端点码/近轨点/等码平台），超 1% 判 ET_FW_ERR_CLIP(11)
   │   检查 f0' ∈ [99.9 Hz, 10.01 kHz]（100 Hz~10 kHz 留 0.1% 余量）
   │
   ├─ 第二段 精采 ────────────────────────────────────────────
   │   target = 32 × f0'，钳进 [PORT_FS_MIN_HZ, PORT_FS_MAX_HZ] = [3200, 320000]
   │   port_adc_set_rate(target, &fs2)      回填实际采样率 fs2
   │   port_adc_start(1024)
   │   port_adc_wait(1000 ms, &in, &out, &n)
   │
   └─ 第三段 拟合与上报 ──────────────────────────────────────
       et_process(in, out, cfg{fs2, f0', m_in=m_out=3, use_dc=1, n=1024}, &res)
       et_pack_frame(&res, seq, frame[60], 60)
       port_send_frame(frame, 60)
```

每个返回码都判：`port_*` 返回 `PORT_*`，`et_*` 返回 `ET_*`，主流程映射为
`ET_FW_ERR_INIT/RATE/START/WAIT/EST/REFINE/RANGE/PROCESS/PACK/SEND/CLIP`（1..11），
成功返回 0。不做"出错继续跑"。这 11 个码定义在公开头 `app/app_fw_main.h` 里，
外部模块（main.c、RTOS 任务、上位机协议文档）直接包含该头即可，不需要抄常量。

**注意**：`et_process` 在 `cfg.f0 == 0` 时先 FFT 粗估、再自动做 ±1 个原始 bin 的最小二乘细化；
固件主流程仍自己先 `et_estimate_freq` 再 `et_refine_freq` 并把结果填进 `cfg.f0`，因为它要先用频率
定第二段精采的采样率（`fs = 32·f0'`）。两条路径的估频精度一致。

---

## 4. 采样率设计

### 4.1 为什么每周期 32 点

- **正交性**：`fs = 32·f` 且取 1024 点（32 个整周期）时，`sin(2πkfi/fs)`、`cos(2πkfi/fs)`
  在整数个周期上严格正交，法方程矩阵 G 接近对角、条件数小，Cholesky 稳定，
  谐波之间不互相泄漏（这正是 m=3 时能同时解出 a0、a1..a3、b1..b3 共 7 个参数的原因）。
- **谐波分辨率**：m=3 时最高次谐波 3f，32 点/周期意味着 3 次谐波每周期 10.7 点，
  远高于奈奎斯特下限（2 点/周期），拟合不会退化。
- **点数够用**：1024 点解 7 个参数，冗余 146 倍，残差指标（`res_pp`/`res_rms`）有意义。

### 4.2 三段式

| 段 | 采样率 | 点数 | 覆盖 | 目的 |
|---|---|---|---|---|
| 粗采 | 64000 Hz（目标） | 4096 | 100 Hz→640 点/周期，10 kHz→6.4 点/周期 | FFT 估频，64 ms |
| 细化 | — | — | 在 f0±1 个 FFT bin 内搜索 | 把 4e-5 的偏差压到 ~2e-6 |
| 精采 | 32·f0（3.2–320 kHz） | 1024 | 恒为 32 点/周期、32 个整周期 | 拟合与对比，100 Hz 时 320 ms，10 kHz 时 3.2 ms |

粗采选 64 kHz 的理由：不知道 f 时必须一次覆盖 100 Hz–10 kHz 全带（`fs > 2×10 kHz`），
同时 1 kHz 时正好 64 个整周期、FFT 分辨力 15.625 Hz，三点插值后够细；4096 点是 2 的幂，
radix-2 FFT 直接可用。

精采用 32·f0 的理由：任务书要求每周期 32 点；1024 点固定不变，拟合的运算量、
RAM 与耗时与频率无关（10 kHz 时 3.2 ms 采完，100 Hz 时 320 ms 采完）。

### 4.3 实际采样率必须回填

采样率来自定时器**整数分频**：`actual = 定时器时钟 / round(时钟 / target)`，
所以 `actual ≠ target`。实测（`port/pc/port_sim.c`，定时器时钟 84 MHz，
与 `port/stm32f446_cfg.h` 的 168 MHz 时钟树一致）：

| 目标 | 分频 | 实际 | 偏差 |
|---|---|---|---|
| 64000 Hz | 1313 | 63975.63 Hz | −24.37 Hz（−3.81e-4 相对） |
| 32000 Hz | 2625 | 32000.00 Hz | 0（整除） |
| 160000 Hz | 525 | 160000.00 Hz | 0（整除） |
| 6400 Hz | 13125 | 6400.00 Hz | 0（整除） |

后续所有计算（`et_estimate_freq` 的 `fs`、`et_process` 的 `cfg.fs`）必须用回填值。
用目标值会怎样：`et_fw` 的 5 kHz 场景（偏差 −8.9e-4）若用 160000 当 fs，
1024 点拟合的相位会偏 `2π × 32 × 8.9e-4 = 0.18 rad ≈ 10°`。

---

## 5. 频率估计精度（实测）

### 5.1 判据与结论

任务判据：**fs=64000、f=1000、4096 点、1% 噪声，相对误差 ≤ 1e-5**。

| 估计器 | 最坏相对误差（20 个种子） | 是否达判据 |
|---|---|---|
| `et_estimate_freq`（FFT + 三点抛物线） | **4.242e-05**（0.0424 Hz） | ❌ 不达 |
| `et_estimate_freq` + `et_refine_freq`（局部 LS） | **5.615e-06**（0.0056 Hz） | ✅ 达 |

扩到 200 次独立噪声实现：最大 **6.226e-06**、均值 1.810e-06、标准差 1.255e-06，
超过 1e-5 的次数 **0**。无噪声时残余 8.545e-07（单精度代价函数的数值地板）。

数据来源：`freq_acc.exe`（`test/test_freq_acc.c`），可复现。

`et_process(cfg.f0 = 0)` 现在也会先粗估、再自动细化（±1 个原始 bin），所以 PC 工具默认
`f0=0` 就能拿到细化后的 5.6e-6 量级，不再只有 4e-5 的粗估值。

### 5.2 为什么粗估不够，为什么细化能补

粗估是"在 FFT 谱峰上做三点抛物线插值"。矩形窗的谱峰不是标准抛物线，且负频率镜像
（−f0）的旁瓣会落到峰值左右两侧的采样点上，把峰值位置整体推偏。实测偏差与噪声无关：
无噪声时也是 −0.037 Hz（−3.7e-5），这正是粗估上不去的根因。

细化改用**残差最小**判据：对去均值后的信号做单频 2 参数最小二乘
（`x[i] = a·sin(2πfi/fs) + b·cos(2πfi/fs) + e[i]`，基函数对常数项正交化，等价于三参数拟合），
代价函数是残差平方和 RSS(f)。纯正弦在 f=真实值处 RSS=0，所以最小值理论上正好落在真值上，
不存在谱峰插值的系统偏差。

搜索：在 `f0 ± 1 个原始 bin`（bin = fs/n = 15.625 Hz）内取 5 点粗扫，选最小的一段，
再在 1/2 区间上做 22 次黄金分割（区间每次 ×0.618），返回区间中点。
每次 RSS 求值扫两遍（第一遍解 2×2 法方程，第二遍直接累加残差平方——第二遍是必需的：
`sum(x²) − bᵀG⁻¹b` 两项都是 2048 量级，相减只剩 1e-1，单精度相消会把有效位吃光）。
纯 float、全静态、无动态分配；PC 上 gcc -O2 实测 **0.78 ms/次**（4096 点）。

### 5.3 全频段实测（1% 噪声、2/3 次谐波各 2%）

| f (Hz) | 粗估最坏相对误差 | 细化后最坏 | 相位影响（32 周期） |
|---|---|---|---|
| 100 | 2.134e-03 | 1.350e-04 | 0.495° |
| 200 | 2.168e-04 | 3.403e-05 | 0.125° |
| 500 | 1.637e-04 | 1.599e-05 | 0.059° |
| 1000 | 4.163e-05 | 4.883e-06 | 0.018° |
| 2000 | 1.025e-05 | 1.099e-06 | 0.004° |
| 5000 | 2.051e-06 | 5.859e-07 | 0.002° |
| 8000 | 1.099e-06 | 4.883e-07 | 0.002° |
| 10000 | 4.883e-07 | 1.953e-07 | 0.001° |

低频段变差是因为粗采记录里周期数少（100 Hz 只有 6.4 个周期），谐波与基波基函数不再严格正交，
2 参数代价函数被拉偏；100 Hz 时残余 1.35e-4，对应精采 32 个周期上的相位偏差 0.5°。
**相位差不受影响**：输入输出同频时用同一个频率拟合，频率偏差是共模的，`phase_diff` 里抵消。

---

### 5.4 去均值与输出频率差（本次修复）

**去均值**：`et_estimate_freq` 现在先把原 n 点均值减掉再补零做 FFT。修复前 DC/AC ≥ 0.6 时
直流泄漏把谱峰压到 bin 1：DC=0.01、AC=0.01、f=1000、fs=64000、n=4096 实测粗估 3.90625 Hz、
细化 0.886 Hz；真实 ADC 原始码 DC=2048、AC=500 且 m=5 时 `et_process(f0=0)` 直接返回
`ET_ERR_SINGULAR(3)`。修复后同工况粗估 999.957~999.964 Hz、细化 1000.0000 Hz，
DC/AC = 1.0 / 0.6 / 2.0 与 ADC 2048/500 全部 `ET_OK`，增益 0.800000、相位差 30.000°（Test 15）。

**输出频率差**：`ET_REFINE_FREQ_DIFF=1`（默认）时，`et_process` 以 f_in 为初值对输出再做
一次 ±1 bin 细化得到 f_out，`freq_diff_hz = f_out − f_in`；拟合相位误差上界
（180·\|df\|·n/fs，注意整段累计漂移是它的两倍 360·\|df\|·n/fs）超过
`ET_FIT_PHASE_ERR_DEG`（默认 3°）时用 f_out 拟合输出，否则按同频共模处理（频差报 0）。
实测 fs=32000、n=1024、输入 1000 Hz、输出 1010/995 Hz、增益 0.7、相移 35°：
freq_diff = 9.9976 / −5.0134 Hz，gain = 0.700000，phase_diff = 35.014° / 35.081°，
相对 35° 的劣化 < 0.09°（修复前输出沿用 f_in：增益 0.5908、相位差 91.96°、频差恒 0）。
置 `-DET_REFINE_FREQ_DIFF=0` 恢复旧行为。

## 6. 测试真值表与自检结果

### 6.1 Test 1（`test_fit`，N=1024、fs=10 kHz、f=1 kHz、m=3、1% 噪声）

| 指标 | 真值 | 拟合值 | 误差 |
|---|---|---|---|
| 输入幅值 A1 | 1.0 | 0.9999431 | 相对 **5.686e-05** |
| 输入相位 φ1 | 0° | −0.0011509° | 绝对 **1.151e-03 度** |
| 输出增益 gain | 0.8 | 0.7999066 | 相对 **1.168e-04** |
| 相位差 Δφ | 30° | 30.0129433° | 绝对 **1.294e-02 度** |

> 这组数字是 `test_fit.c` 固定种子 10 的一次实现。同工况换噪声实现，LS 幅值误差的
> 1σ ≈ 噪声 / √(N/2) = 0.01/22.6 ≈ 4.4e-4，所以 5.7e-5 属于偏小的一次抽样；
> `et_fw` 默认场景（同 N、同噪声）实测 5.5e-4，正是 1σ 量级。两者都真实，不矛盾。

### 6.2 全部自检结果（11-30 实测）

| 程序 | 内容 | 结果 |
|---|---|---|
| `test_fit.exe` | 16 组用例（固定 f0、自动估频、FFT 估频、错误码、帧格式/CRC、use_dc=0、100 Hz/10 kHz 边界、m=1/2/3/5、SNR 20 dB、f0 给偏、对比项、n=4096 估频、内存预算、DC 偏置、输出频偏） | **181 条判据全过，0 失败** |
| `freq_acc.exe` | 判据工况 20 种子 + 200 次统计 + 无噪声地板 + 全频段扫 + 错误码 | **20 条判据全过，0 失败** |
| `port_host_test.exe`（移植层） | 假寄存器 + 假 HAL 的 60 项检查：配置校验 11 条负例 + 寄存器映射 + 三类削顶统计 + 状态机 | **60 项全 PASS，FAILURES=0** |
| `et_fw.exe`（6 个场景） | 粗采→估频→细化→精采→拟合→打包→发送，端到端 | **4 个正常场景各 4/4 判据 PASS、CRC PASS；99.5 Hz 返回 7；`ET_SIM_CLIP=300` 返回 11** |

`et_fw` 五个正常场景实测：

| 场景 | 实际粗采 fs | 实际精采 fs | 频率相对误差 | 输入幅值相对误差 | 增益相对误差 | 相位差误差 |
|---|---|---|---|---|---|---|
| 1 kHz / 1% 噪声 / 增益 0.8 / +30° | 63975.63 Hz | 32000.00 Hz | 2.8076e-06 | 5.5629e-04 | 1.7263e-04 | 1.4477e-02 度 |
| 5 kHz / 0.5% 噪声 / 增益 1.25 / −45° | 63975.63 Hz | 160000.00 Hz | 1.9531e-07 | 2.7770e-04 | 8.2111e-05 | 3.9112e-02 度 |
| 200 Hz / 2% 噪声 / 增益 0.5 / +90° | 63975.63 Hz | 6400.00 Hz | 2.5635e-05 | 1.1232e-03 | 1.3615e-03 | 1.2192e-02 度 |
| 100 Hz（下边界）/ 1% 噪声 / 增益 0.6 / −60° | 63975.63 Hz | 3200.00 Hz | 4.3716e-05 | 5.7769e-04 | 4.1028e-05 | 8.8650e-02 度 |
| 10 kHz（上边界）/ 1% 噪声 / 增益 0.8 / +45° | 63975.63 Hz | 319391.62 Hz | 3.9063e-07 | 4.6301e-04 | 1.1295e-04 | 7.3090e-03 度 |

各场景容差写死在 `port/pc/port_sim.c` 的场景表里（1 kHz/5 kHz/10 kHz：1e-5/1e-3/0.05；
200 Hz：1e-4/3e-3/0.1；100 Hz：5e-4/5e-3/0.2，因为粗采只有 6.4 个周期），依据见该文件
注释，未按实测结果反向调整。99.5 Hz 场景期望状态码 7，`ET_SIM_CLIP=300` 期望状态码 11，
两者都不做精度判据。

---

## 7. 60 字节结果帧

小端序，CRC16/MODBUS（初值 0xFFFF、多项式 0xA001，覆盖 0..57，小端存放）。

| 偏移 | 长度 | 内容 | 类型 |
|---|---|---|---|
| 0 | 2 | 帧头 0xAA 0x55 | — |
| 2 | 1 | 协议版本 = 1 | uint8 |
| 3 | 1 | 状态码（0 成功；1..11 为 ET_FW_ERR_*，见 `app/app_fw_main.h`） | uint8 |
| 4 | 2 | 帧序号 seq | uint16 |
| 6 | 4 | 输入基波幅值 in.amp | float32 |
| 10 | 4 | 输入基波频率 in.freq (Hz) | float32 |
| 14 | 4 | 输入基波相位 in.phase_deg (度) | float32 |
| 18 | 4 | 输入 THD in.thd | float32 |
| 22 | 4 | 输入残差占峰峰 in.res_pp | float32 |
| 26 | 4 | 输出基波幅值 out.amp | float32 |
| 30 | 4 | 输出基波频率 out.freq (Hz) | float32 |
| 34 | 4 | 输出基波相位 out.phase_deg (度) | float32 |
| 38 | 4 | 输出 THD out.thd | float32 |
| 42 | 4 | 输出残差占峰峰 out.res_pp | float32 |
| 46 | 4 | 增益 gain = A1_out / A1_in | float32 |
| 50 | 4 | 相位差 phase_diff_deg (度) | float32 |
| 54 | 4 | 频率差 freq_diff_hz (Hz) | float32 |
| 58 | 2 | CRC16 | uint16 |

实例（`et_app` 对 1 kHz、增益 0.8、+30° 的无噪数据）：

```
AA 55 01 00 01 00 | 08 00 80 3F | 00 00 7A 44 | 4F 65 34 BB | DC CC 4C 3D | 1F 94 D0 37
                  | 1.000001    | 1000.0      | -0.00275 deg| 0.050000    | 2.49e-05
C4 CC 4C 3F | 00 00 7A 44 | 6E FA EF 41 | BF CC 4C 3D | C6 D1 D1 37
0.7999995   | 1000.0      | 29.9973 deg | 0.0499999   | 2.50e-05
B7 CC 4C 3F | 11 00 F0 41 | 00 00 00 00 | 88 06
0.7999987   | 30.00003 deg| 0.0         | CRC=0x0688
```

`port/pc/port_sim.c` 里有一份**独立实现**的解码器与 CRC（不引用 `et_frame.h` 的常量），
所以帧格式一旦改错，`et_fw` 会直接报 `crc ... FAIL` / 字段对不上。

---

## 8. 移植到新 MCU 的 5 步

1. **读契约**：`port/port.h` 只要求 6 个函数（`port_init` / `port_adc_set_rate` /
   `port_adc_start` / `port_adc_wait` / `port_send_frame` / `port_millis`）。
   签名固定，错误码固定（`PORT_OK/ERR_PARAM/ERR_BUSY/ERR_TIMEOUT/ERR_IO`）。
2. **定时器给采样率**：`port_adc_set_rate` 里算整数分频 `div = round(clk/target)`，
   **必须把 `clk/div` 回填到 `*actual_hz`**；目标频率超出定时器能力返回 `PORT_ERR_PARAM`。
3. **ADC + DMA 双通道同步**：`port_adc_start(n)` 启动 `n` 点转换后立即返回；
   `port_adc_wait` 阻塞到完成（或超时），把 **移植层内部静态缓冲**的只读指针交出去。
   缓冲至少 `PORT_MAX_SAMPLES`（默认 4096）个 `float` × 2 通道，指针有效期到下一次
   `port_adc_start` 为止。
4. **发送**：`port_send_frame` 把 60 字节整帧发完（UART/USB/无线），要么成功要么报错。
5. **验证顺序**：先在 PC 上用 `port/pc/port_sim.c` 跑通 `et_fw`（`freq_acc` + `test_fit` 全过），
   再把同一份 `app/app_fw_main.c` 接到新 `port/` 上；上板先测 `port_millis` 与
   `port_adc_set_rate` 的回填值（用示波器或已知频率信号源验证），最后接电子舌电极。

RAM 提醒：默认 `ET_FFT_PAD=4`、`ET_MAX_N=4096` 时 FFT 静态工作区
`2 × 16384 × 4 = 131072 B = 128 KiB`，正好等于 STM32F446 的全部 SRAM，放不下。
**上板一律用 `et_fw_board` 目标（`-DET_MAX_N=4096 -DET_FFT_PAD=1`）**：
工作区降到 `2 × 4096 × 4 = 32768 B = 32 KiB`，且实测仍满足 1e-5 判据
（`-DET_FFT_PAD=1` 编译 `freq_acc`：20 个种子里最坏 5.859e-06）。
`ET_FFT_PAD=1` 时粗估偏差会到 1e-3 量级（实测最坏 9.4e-4），正好由细化吸收——
这也是细化必须存在的原因之一。

实测 `.bss`（`size -A`，gcc 16.1.0）：`alg/et_fit.o` 在 PAD=4 时 **132,608 B**、
PAD=1 时 **34,304 B**；整份 `et_fw` 分别是 **165,888 B** 与 **67,584 B**
（后者含移植层 32 KiB 采样缓冲，仍 < F446 的 128 KiB）。

---

## 9. 已知限制

1. **不可重入**：`alg/` 用文件级静态工作区（法方程矩阵、FFT 缓冲），`port/` 用静态采样缓冲，
   同一时刻只能有一个计算/采集在进行。多任务或中断里并发调用会互相踩数据。
2. **最高谐波必须 < fs/2**：`et_fit_signal` / `et_process` 会检查 `m·f < fs/2`，
   不满足返回 `ET_ERR_N`。精采 `fs = 32f`、`m=3` 时余量很大（`3f < 16f`）。
3. **细化是单频 2 参数代价函数**：记录里周期数太少又有强谐波时会被拉偏
   （100 Hz、2% 谐波实测 1.35e-4，等效相位偏差 0.5°）。输入输出同频时相位差是共模、
   不受影响；输出频率真偏时改用独立 f_out 拟合，两路的频率估计噪声会进入相位差
   （1% 噪声、1024 点实测约 0.15°）——这是"频率差有信息量"的代价。若要消除，可把
   代价函数扩成 m 阶谐波联合拟合，代价是运算量上升数倍。
4. **单精度**：全 float。幅值/相位噪声底约 1e-7；频率细化的数值地板约 1e-6（无噪声实测 8.5e-7）。
5. **帧只有 60 字节**：没有时间戳、温度、电极编号，只有 seq；多通道/多电极要上位机按端口区分。
6. **`port_adc_wait` 返回的指针有效期**到下一次 `port_adc_start` 为止，跨采集保存指针是错的
   （固件主流程不保存，用完即弃）。
7. **`port_sim.c` 是仿真，不是真硬件**：它只验证"逻辑链路与数值精度"，
   不验证 ADC 时序、DMA 半满中断、串口波特率这些板级问题。
8. **未做相位校准**：模拟前端、抗混叠滤波器与电极阻抗都会带来附加相移，`phase_diff_deg`
   是"含前端的总相移"，不是纯溶液响应；要得到电化学相位，需先用空载/标准液标定通道相移。
9. **FFT 三角函数现算**：`et_fft` 每个蝶形都用 `cosf/sinf` 现算旋转因子，没有查表或递推，
    保证单精度精度但 MCU 上较慢；PC 上 4096 点自动估频仍是毫秒级，ARM 上的耗时未实测。
10. **无 ARM 编译**：本仓库只做 PC（x86-64 gcc 16.1.0）构建与数值验证，没有 ARM 交叉编译产物；
    `port/stm32f446` 的板级时序、DMA、Cache 一致性等需上板另行验证。

---

## 10. 单位与符号约定

- 频率 Hz、时间 s、相位 度（范围 (−180, 180]）、幅值与直流为信号原始单位（V 或 ADC 码值，由前端决定）。
- 模型 `y(t) = A0 + Σ_{k=1..m}[ a_k·sin(2πkft) + b_k·cos(2πkft) ]`，
  合成 `A_k = √(a_k²+b_k²)`、`φ_k = atan2(b_k, a_k)`，即 `y = A_k·sin(2πkft + φ_k)`。
- `gain = A1_out / A1_in`；`phase_diff = φ1_out − φ1_in`（折到 (−180,180]）；`freq_diff = f_out − f_in`
  （默认 `ET_REFINE_FREQ_DIFF=1`，f_out 由输出独立细化；同频时按 `ET_FIT_PHASE_ERR_DEG` 门限报 0）。
- `thd = √(Σ_{k≥2} A_k²) / A1`；`res_pp = max|r| / (max(y) − min(y))`；`res_rms = √(mean(r²))`。

---

## License

MIT — 见 [LICENSE](LICENSE)。
