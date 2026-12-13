# 电子舌正弦拟合算法 —— 跨平台 Makefile（Windows 用 mingw32-make）
# 用法：
#   mingw32-make             编译 et_app / test_fit / et_fw / freq_acc 四个可执行文件
#   mingw32-make test        编译并运行 test_fit 与 freq_acc
#   mingw32-make et_fw_board 上板配置（-DET_MAX_N=4096 -DET_FFT_PAD=1）的固件主流程
#   mingw32-make clean       删除生成的可执行文件
# 说明：算法层 alg/ 只依赖标准 C99，不需要任何第三方库；-lm 用于链接 math 库。
#       et_fw = 固件主流程 + PC 仿真移植层（port/pc/port_sim.c），端到端跑通后再上板。
#       PC 构建保留 ET_FFT_PAD=4（估频最准）；上板必须用 et_fw_board，FFT 工作区
#       从 128 KiB 降到 32 KiB，才装得进 STM32F446 的 128 KiB SRAM。

CC         = gcc
CFLAGS     = -std=c99 -O2 -Wall -Wextra
CPPFLAGS   = -Ialg -Iapp -Iport -Iport/pc
LDLIBS     = -lm
BOARD_DEFS = -DET_MAX_N=4096 -DET_FFT_PAD=1

ALG_SRC   = alg/et_fit.c alg/et_compare.c alg/et_frame.c
PORT_SRC  = port/pc/port_csv.c
APP_SRC   = app/app_main.c
FW_SRC    = app/app_fw_main.c port/pc/port_sim.c
TEST_SRC  = test/test_fit.c
FREQ_SRC  = test/test_freq_acc.c

ifeq ($(OS),Windows_NT)
EXE      = .exe
TEST_RUN = test_fit.exe
FREQ_RUN = freq_acc.exe
else
EXE      =
TEST_RUN = ./test_fit
FREQ_RUN = ./freq_acc
endif

# 说明：Windows 下 mingw32-make 若找到 Git 自带的 sh.exe 就用 sh 执行命令，
# 找不到时才退回 cmd；下面用 $(RM)（GNU make 默认 rm -f）加 cmd 的 del 兜底。
RM_FALLBACK = del /Q /F et_app$(EXE) test_fit$(EXE) et_fw$(EXE) et_fw_board$(EXE) freq_acc$(EXE)

.PHONY: all test clean

all: et_app$(EXE) test_fit$(EXE) et_fw$(EXE) freq_acc$(EXE)

# PC 端：读 CSV -> 拟合 -> 写结果 CSV
et_app$(EXE): $(ALG_SRC) $(PORT_SRC) $(APP_SRC)
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@ $(LDLIBS)

# 算法自检（合成信号，16 组用例）
test_fit$(EXE): $(ALG_SRC) $(TEST_SRC)
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@ $(LDLIBS)

# 固件主流程 + PC 仿真移植层：端到端验证 粗采 -> 估频 -> 细化 -> 精采 -> 拟合 -> 上报
et_fw$(EXE): $(ALG_SRC) $(FW_SRC)
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@ $(LDLIBS)

# 上板配置：ET_FFT_PAD=1，FFT 静态工作区 2*4096*4 = 32768 B = 32 KiB（F446 装得下）
et_fw_board$(EXE): $(ALG_SRC) $(FW_SRC)
	$(CC) $(CFLAGS) $(BOARD_DEFS) $(CPPFLAGS) $^ -o $@ $(LDLIBS)

# Windows 下真实产物是 et_fw_board.exe，补一个不带后缀的别名，方便 mingw32-make et_fw_board
ifneq ($(EXE),)
.PHONY: et_fw_board
et_fw_board: et_fw_board$(EXE)
endif

# 频率估计精度自检（et_estimate_freq + et_refine_freq）
freq_acc$(EXE): $(ALG_SRC) $(FREQ_SRC)
	$(CC) $(CFLAGS) $(CPPFLAGS) $^ -o $@ $(LDLIBS)

test: test_fit$(EXE) freq_acc$(EXE)
	@$(TEST_RUN)
	@$(FREQ_RUN)

# 固件场景：0/1/2 = 1k/5k/200 Hz，3 = 100 Hz 下边界；最后一条用 ET_SIM_CLIP=300 注入前端限幅
# 与 clean 目标同一前提：用 Git 自带的 sh 执行（POSIX 环境变量前缀在 cmd 下不可用）
SIM = ET_SIM_CASE=$(1) ./et_fw$(EXE)
SIM_CLIP = ET_SIM_CASE=$(1) ET_SIM_CLIP=$(2) ./et_fw$(EXE)

et_fw_all: et_fw$(EXE)
	@$(call SIM,0)
	@$(call SIM,1)
	@$(call SIM,2)
	@$(call SIM,3)
	@$(call SIM,4) || test $$? -eq 7
	@$(call SIM,5)
	@$(call SIM_CLIP,0,300) || test $$? -eq 11
	@echo "== et_fw_all: 5 normal scenarios PASS, 99.5Hz -> 7, clip -> 11 =="

# 移植层主机自检（假寄存器 + 假 HAL，不接触硬件）不放进 Makefile：
# host_test.c 位于含中文的 _AI处理文件/_work/port_verify/ 下，mingw32-make 对
# 这类路径的编码处理不可靠（会报 "No rule to make target"）。请直接按 README
# §8.2 给出的 gcc 命令在 PowerShell 里编译运行。

clean:
	-$(RM) et_app$(EXE) test_fit$(EXE) et_fw$(EXE) et_fw_board$(EXE) freq_acc$(EXE) port_host_test$(EXE) || $(RM_FALLBACK)
