;*******************************************************************************
;* 文件：startup_stm32f446xx.s
;* 说明：STM32F446RE 启动文件（Keil MDK，armasm 语法）
;*
;*   向量表 113 项 = 16 个 Cortex-M4 系统异常 + 97 个外设中断（IRQ0..IRQ96）。
;*   F446 没有的外设/保留位（IRQ61、62、79、80、82、83、85、86、88、89、90）
;*   填 0 占位，保证后面的编号不整体前移。
;*
;*   Reset_Handler：先调 SystemInit()（FPU/向量表/168 MHz 时钟），再进 __main()
;*   （__main 做散加载，初始化 .data/.bss，最后调 C 的 main()）。
;*
;*   所有中断入口默认是弱定义的死循环；在 C 文件里写同名函数即可覆盖。
;*   本文件按 STM32F446 参考手册的中断向量表自行编写，不含 ST 版权代码。
;*******************************************************************************

Stack_Size      EQU     0x00000800              ; 2 KB 栈

                AREA    STACK, NOINIT, READWRITE, ALIGN=3
Stack_Mem       SPACE   Stack_Size
__initial_sp

Heap_Size       EQU     0x00000200              ; 512 B 堆（本工程不用 malloc）

                AREA    HEAP, NOINIT, READWRITE, ALIGN=3
__heap_base
Heap_Mem        SPACE   Heap_Size

                PRESERVE8
                THUMB

;============================== 向量表 ======================================
                AREA    RESET, DATA, READONLY
                EXPORT  __Vectors
                EXPORT  __Vectors_End
                EXPORT  __Vectors_Size

__Vectors
                DCD     __initial_sp            ;   0  栈顶
                DCD     Reset_Handler           ;   1  复位
                DCD     NMI_Handler             ;   2  NMI
                DCD     HardFault_Handler       ;   3  HardFault
                DCD     MemManage_Handler       ;   4  MemManage
                DCD     BusFault_Handler        ;   5  BusFault
                DCD     UsageFault_Handler      ;   6  UsageFault
                DCD     0                       ;   7  保留
                DCD     0                       ;   8  保留
                DCD     0                       ;   9  保留
                DCD     0                       ;  10  保留
                DCD     SVC_Handler             ;  11  SVC
                DCD     DebugMon_Handler        ;  12  DebugMon
                DCD     0                       ;  13  保留
                DCD     PendSV_Handler          ;  14  PendSV
                DCD     SysTick_Handler         ;  15  SysTick
;---------------------------- 外设中断 IRQ0..IRQ96 ---------------------------
                DCD     WWDG_IRQHandler         ;  16  IRQ 0 WWDG
                DCD     PVD_IRQHandler          ;  17  IRQ 1 PVD
                DCD     TAMP_STAMP_IRQHandler   ;  18  IRQ 2 TAMP_STAMP
                DCD     RTC_WKUP_IRQHandler     ;  19  IRQ 3 RTC_WKUP
                DCD     FLASH_IRQHandler        ;  20  IRQ 4 FLASH
                DCD     RCC_IRQHandler          ;  21  IRQ 5 RCC
                DCD     EXTI0_IRQHandler        ;  22  IRQ 6 EXTI0
                DCD     EXTI1_IRQHandler        ;  23  IRQ 7 EXTI1
                DCD     EXTI2_IRQHandler        ;  24  IRQ 8 EXTI2
                DCD     EXTI3_IRQHandler        ;  25  IRQ 9 EXTI3
                DCD     EXTI4_IRQHandler        ;  26  IRQ10 EXTI4
                DCD     DMA1_Stream0_IRQHandler ;  27  IRQ11 DMA1_Stream0
                DCD     DMA1_Stream1_IRQHandler ;  28  IRQ12 DMA1_Stream1
                DCD     DMA1_Stream2_IRQHandler ;  29  IRQ13 DMA1_Stream2
                DCD     DMA1_Stream3_IRQHandler ;  30  IRQ14 DMA1_Stream3
                DCD     DMA1_Stream4_IRQHandler ;  31  IRQ15 DMA1_Stream4
                DCD     DMA1_Stream5_IRQHandler ;  32  IRQ16 DMA1_Stream5
                DCD     DMA1_Stream6_IRQHandler ;  33  IRQ17 DMA1_Stream6
                DCD     ADC_IRQHandler          ;  34  IRQ18 ADC
                DCD     CAN1_TX_IRQHandler      ;  35  IRQ19 CAN1_TX
                DCD     CAN1_RX0_IRQHandler     ;  36  IRQ20 CAN1_RX0
                DCD     CAN1_RX1_IRQHandler     ;  37  IRQ21 CAN1_RX1
                DCD     CAN1_SCE_IRQHandler     ;  38  IRQ22 CAN1_SCE
                DCD     EXTI9_5_IRQHandler      ;  39  IRQ23 EXTI9_5
                DCD     TIM1_BRK_TIM9_IRQHandler ;  40  IRQ24 TIM1_BRK_TIM9
                DCD     TIM1_UP_TIM10_IRQHandler ;  41  IRQ25 TIM1_UP_TIM10
                DCD     TIM1_TRG_COM_TIM11_IRQHandler ;  42  IRQ26 TIM1_TRG_COM_TIM11
                DCD     TIM1_CC_IRQHandler      ;  43  IRQ27 TIM1_CC
                DCD     TIM2_IRQHandler         ;  44  IRQ28 TIM2
                DCD     TIM3_IRQHandler         ;  45  IRQ29 TIM3
                DCD     TIM4_IRQHandler         ;  46  IRQ30 TIM4
                DCD     I2C1_EV_IRQHandler      ;  47  IRQ31 I2C1_EV
                DCD     I2C1_ER_IRQHandler      ;  48  IRQ32 I2C1_ER
                DCD     I2C2_EV_IRQHandler      ;  49  IRQ33 I2C2_EV
                DCD     I2C2_ER_IRQHandler      ;  50  IRQ34 I2C2_ER
                DCD     SPI1_IRQHandler         ;  51  IRQ35 SPI1
                DCD     SPI2_IRQHandler         ;  52  IRQ36 SPI2
                DCD     USART1_IRQHandler       ;  53  IRQ37 USART1
                DCD     USART2_IRQHandler       ;  54  IRQ38 USART2
                DCD     USART3_IRQHandler       ;  55  IRQ39 USART3
                DCD     EXTI15_10_IRQHandler    ;  56  IRQ40 EXTI15_10
                DCD     RTC_Alarm_IRQHandler    ;  57  IRQ41 RTC_Alarm
                DCD     OTG_FS_WKUP_IRQHandler  ;  58  IRQ42 OTG_FS_WKUP
                DCD     TIM8_BRK_TIM12_IRQHandler ;  59  IRQ43 TIM8_BRK_TIM12
                DCD     TIM8_UP_TIM13_IRQHandler ;  60  IRQ44 TIM8_UP_TIM13
                DCD     TIM8_TRG_COM_TIM14_IRQHandler ;  61  IRQ45 TIM8_TRG_COM_TIM14
                DCD     TIM8_CC_IRQHandler      ;  62  IRQ46 TIM8_CC
                DCD     DMA1_Stream7_IRQHandler ;  63  IRQ47 DMA1_Stream7
                DCD     FMC_IRQHandler          ;  64  IRQ48 FMC
                DCD     SDIO_IRQHandler         ;  65  IRQ49 SDIO
                DCD     TIM5_IRQHandler         ;  66  IRQ50 TIM5
                DCD     SPI3_IRQHandler         ;  67  IRQ51 SPI3
                DCD     UART4_IRQHandler        ;  68  IRQ52 UART4
                DCD     UART5_IRQHandler        ;  69  IRQ53 UART5
                DCD     TIM6_DAC_IRQHandler     ;  70  IRQ54 TIM6_DAC
                DCD     TIM7_IRQHandler         ;  71  IRQ55 TIM7
                DCD     DMA2_Stream0_IRQHandler ;  72  IRQ56 DMA2_Stream0
                DCD     DMA2_Stream1_IRQHandler ;  73  IRQ57 DMA2_Stream1
                DCD     DMA2_Stream2_IRQHandler ;  74  IRQ58 DMA2_Stream2
                DCD     DMA2_Stream3_IRQHandler ;  75  IRQ59 DMA2_Stream3
                DCD     DMA2_Stream4_IRQHandler ;  76  IRQ60 DMA2_Stream4
                DCD     0                       ;  77  IRQ61 保留（F446 无此中断）
                DCD     0                       ;  78  IRQ62 保留（F446 无此中断）
                DCD     CAN2_TX_IRQHandler      ;  79  IRQ63 CAN2_TX
                DCD     CAN2_RX0_IRQHandler     ;  80  IRQ64 CAN2_RX0
                DCD     CAN2_RX1_IRQHandler     ;  81  IRQ65 CAN2_RX1
                DCD     CAN2_SCE_IRQHandler     ;  82  IRQ66 CAN2_SCE
                DCD     OTG_FS_IRQHandler       ;  83  IRQ67 OTG_FS
                DCD     DMA2_Stream5_IRQHandler ;  84  IRQ68 DMA2_Stream5
                DCD     DMA2_Stream6_IRQHandler ;  85  IRQ69 DMA2_Stream6
                DCD     DMA2_Stream7_IRQHandler ;  86  IRQ70 DMA2_Stream7
                DCD     USART6_IRQHandler       ;  87  IRQ71 USART6
                DCD     I2C3_EV_IRQHandler      ;  88  IRQ72 I2C3_EV
                DCD     I2C3_ER_IRQHandler      ;  89  IRQ73 I2C3_ER
                DCD     OTG_HS_EP1_OUT_IRQHandler ;  90  IRQ74 OTG_HS_EP1_OUT
                DCD     OTG_HS_EP1_IN_IRQHandler ;  91  IRQ75 OTG_HS_EP1_IN
                DCD     OTG_HS_WKUP_IRQHandler  ;  92  IRQ76 OTG_HS_WKUP
                DCD     OTG_HS_IRQHandler       ;  93  IRQ77 OTG_HS
                DCD     DCMI_IRQHandler         ;  94  IRQ78 DCMI
                DCD     0                       ;  95  IRQ79 保留（F446 无此中断）
                DCD     0                       ;  96  IRQ80 保留（F446 无此中断）
                DCD     FPU_IRQHandler          ;  97  IRQ81 FPU
                DCD     0                       ;  98  IRQ82 保留（F446 无此中断）
                DCD     0                       ;  99  IRQ83 保留（F446 无此中断）
                DCD     SPI4_IRQHandler         ; 100  IRQ84 SPI4
                DCD     0                       ; 101  IRQ85 保留（F446 无此中断）
                DCD     0                       ; 102  IRQ86 保留（F446 无此中断）
                DCD     SAI1_IRQHandler         ; 103  IRQ87 SAI1
                DCD     0                       ; 104  IRQ88 保留（F446 无此中断）
                DCD     0                       ; 105  IRQ89 保留（F446 无此中断）
                DCD     0                       ; 106  IRQ90 保留（F446 无此中断）
                DCD     SAI2_IRQHandler         ; 107  IRQ91 SAI2
                DCD     QuadSPI_IRQHandler      ; 108  IRQ92 QUADSPI
                DCD     CEC_IRQHandler          ; 109  IRQ93 CEC
                DCD     SPDIF_RX_IRQHandler     ; 110  IRQ94 SPDIF_RX
                DCD     FMPI2C1_Event_IRQHandler   ; 111  IRQ95 FMPI2C1_EV
                DCD     FMPI2C1_Error_IRQHandler   ; 112  IRQ96 FMPI2C1_ER

__Vectors_End

__Vectors_Size  EQU     __Vectors_End - __Vectors

;============================== 复位入口 ====================================
                AREA    |.text|, CODE, READONLY

Reset_Handler   PROC
                EXPORT  Reset_Handler             [WEAK]
                IMPORT  SystemInit
                IMPORT  __main

                LDR     R0, =SystemInit
                BLX     R0
                LDR     R0, =__main
                BX      R0
                ENDP

;=========================== 默认中断处理 ===================================
; 弱定义：C 里定义同名函数即可覆盖。全部停在同一地址的死循环上。
Default_Handler PROC
                EXPORT  NMI_Handler                       [WEAK]
                EXPORT  HardFault_Handler                 [WEAK]
                EXPORT  MemManage_Handler                 [WEAK]
                EXPORT  BusFault_Handler                  [WEAK]
                EXPORT  UsageFault_Handler                [WEAK]
                EXPORT  SVC_Handler                       [WEAK]
                EXPORT  DebugMon_Handler                  [WEAK]
                EXPORT  PendSV_Handler                    [WEAK]
                EXPORT  SysTick_Handler                   [WEAK]
                EXPORT  WWDG_IRQHandler                   [WEAK]
                EXPORT  PVD_IRQHandler                    [WEAK]
                EXPORT  TAMP_STAMP_IRQHandler             [WEAK]
                EXPORT  RTC_WKUP_IRQHandler               [WEAK]
                EXPORT  FLASH_IRQHandler                  [WEAK]
                EXPORT  RCC_IRQHandler                    [WEAK]
                EXPORT  EXTI0_IRQHandler                  [WEAK]
                EXPORT  EXTI1_IRQHandler                  [WEAK]
                EXPORT  EXTI2_IRQHandler                  [WEAK]
                EXPORT  EXTI3_IRQHandler                  [WEAK]
                EXPORT  EXTI4_IRQHandler                  [WEAK]
                EXPORT  DMA1_Stream0_IRQHandler           [WEAK]
                EXPORT  DMA1_Stream1_IRQHandler           [WEAK]
                EXPORT  DMA1_Stream2_IRQHandler           [WEAK]
                EXPORT  DMA1_Stream3_IRQHandler           [WEAK]
                EXPORT  DMA1_Stream4_IRQHandler           [WEAK]
                EXPORT  DMA1_Stream5_IRQHandler           [WEAK]
                EXPORT  DMA1_Stream6_IRQHandler           [WEAK]
                EXPORT  ADC_IRQHandler                    [WEAK]
                EXPORT  CAN1_TX_IRQHandler                [WEAK]
                EXPORT  CAN1_RX0_IRQHandler               [WEAK]
                EXPORT  CAN1_RX1_IRQHandler               [WEAK]
                EXPORT  CAN1_SCE_IRQHandler               [WEAK]
                EXPORT  EXTI9_5_IRQHandler                [WEAK]
                EXPORT  TIM1_BRK_TIM9_IRQHandler          [WEAK]
                EXPORT  TIM1_UP_TIM10_IRQHandler          [WEAK]
                EXPORT  TIM1_TRG_COM_TIM11_IRQHandler     [WEAK]
                EXPORT  TIM1_CC_IRQHandler                [WEAK]
                EXPORT  TIM2_IRQHandler                   [WEAK]
                EXPORT  TIM3_IRQHandler                   [WEAK]
                EXPORT  TIM4_IRQHandler                   [WEAK]
                EXPORT  I2C1_EV_IRQHandler                [WEAK]
                EXPORT  I2C1_ER_IRQHandler                [WEAK]
                EXPORT  I2C2_EV_IRQHandler                [WEAK]
                EXPORT  I2C2_ER_IRQHandler                [WEAK]
                EXPORT  SPI1_IRQHandler                   [WEAK]
                EXPORT  SPI2_IRQHandler                   [WEAK]
                EXPORT  USART1_IRQHandler                 [WEAK]
                EXPORT  USART2_IRQHandler                 [WEAK]
                EXPORT  USART3_IRQHandler                 [WEAK]
                EXPORT  EXTI15_10_IRQHandler              [WEAK]
                EXPORT  RTC_Alarm_IRQHandler              [WEAK]
                EXPORT  OTG_FS_WKUP_IRQHandler            [WEAK]
                EXPORT  TIM8_BRK_TIM12_IRQHandler         [WEAK]
                EXPORT  TIM8_UP_TIM13_IRQHandler          [WEAK]
                EXPORT  TIM8_TRG_COM_TIM14_IRQHandler     [WEAK]
                EXPORT  TIM8_CC_IRQHandler                [WEAK]
                EXPORT  DMA1_Stream7_IRQHandler           [WEAK]
                EXPORT  FMC_IRQHandler                    [WEAK]
                EXPORT  SDIO_IRQHandler                   [WEAK]
                EXPORT  TIM5_IRQHandler                   [WEAK]
                EXPORT  SPI3_IRQHandler                   [WEAK]
                EXPORT  UART4_IRQHandler                  [WEAK]
                EXPORT  UART5_IRQHandler                  [WEAK]
                EXPORT  TIM6_DAC_IRQHandler               [WEAK]
                EXPORT  TIM7_IRQHandler                   [WEAK]
                EXPORT  DMA2_Stream0_IRQHandler           [WEAK]
                EXPORT  DMA2_Stream1_IRQHandler           [WEAK]
                EXPORT  DMA2_Stream2_IRQHandler           [WEAK]
                EXPORT  DMA2_Stream3_IRQHandler           [WEAK]
                EXPORT  DMA2_Stream4_IRQHandler           [WEAK]
                EXPORT  CAN2_TX_IRQHandler                [WEAK]
                EXPORT  CAN2_RX0_IRQHandler               [WEAK]
                EXPORT  CAN2_RX1_IRQHandler               [WEAK]
                EXPORT  CAN2_SCE_IRQHandler               [WEAK]
                EXPORT  OTG_FS_IRQHandler                 [WEAK]
                EXPORT  DMA2_Stream5_IRQHandler           [WEAK]
                EXPORT  DMA2_Stream6_IRQHandler           [WEAK]
                EXPORT  DMA2_Stream7_IRQHandler           [WEAK]
                EXPORT  USART6_IRQHandler                 [WEAK]
                EXPORT  I2C3_EV_IRQHandler                [WEAK]
                EXPORT  I2C3_ER_IRQHandler                [WEAK]
                EXPORT  OTG_HS_EP1_OUT_IRQHandler         [WEAK]
                EXPORT  OTG_HS_EP1_IN_IRQHandler          [WEAK]
                EXPORT  OTG_HS_WKUP_IRQHandler            [WEAK]
                EXPORT  OTG_HS_IRQHandler                 [WEAK]
                EXPORT  DCMI_IRQHandler                   [WEAK]
                EXPORT  FPU_IRQHandler                    [WEAK]
                EXPORT  SPI4_IRQHandler                   [WEAK]
                EXPORT  SAI1_IRQHandler                   [WEAK]
                EXPORT  SAI2_IRQHandler                   [WEAK]
                EXPORT  QuadSPI_IRQHandler                [WEAK]
                EXPORT  CEC_IRQHandler                    [WEAK]
                EXPORT  SPDIF_RX_IRQHandler               [WEAK]
                EXPORT  FMPI2C1_Event_IRQHandler             [WEAK]
                EXPORT  FMPI2C1_Error_IRQHandler             [WEAK]
NMI_Handler
HardFault_Handler
MemManage_Handler
BusFault_Handler
UsageFault_Handler
SVC_Handler
DebugMon_Handler
PendSV_Handler
SysTick_Handler
WWDG_IRQHandler
PVD_IRQHandler
TAMP_STAMP_IRQHandler
RTC_WKUP_IRQHandler
FLASH_IRQHandler
RCC_IRQHandler
EXTI0_IRQHandler
EXTI1_IRQHandler
EXTI2_IRQHandler
EXTI3_IRQHandler
EXTI4_IRQHandler
DMA1_Stream0_IRQHandler
DMA1_Stream1_IRQHandler
DMA1_Stream2_IRQHandler
DMA1_Stream3_IRQHandler
DMA1_Stream4_IRQHandler
DMA1_Stream5_IRQHandler
DMA1_Stream6_IRQHandler
ADC_IRQHandler
CAN1_TX_IRQHandler
CAN1_RX0_IRQHandler
CAN1_RX1_IRQHandler
CAN1_SCE_IRQHandler
EXTI9_5_IRQHandler
TIM1_BRK_TIM9_IRQHandler
TIM1_UP_TIM10_IRQHandler
TIM1_TRG_COM_TIM11_IRQHandler
TIM1_CC_IRQHandler
TIM2_IRQHandler
TIM3_IRQHandler
TIM4_IRQHandler
I2C1_EV_IRQHandler
I2C1_ER_IRQHandler
I2C2_EV_IRQHandler
I2C2_ER_IRQHandler
SPI1_IRQHandler
SPI2_IRQHandler
USART1_IRQHandler
USART2_IRQHandler
USART3_IRQHandler
EXTI15_10_IRQHandler
RTC_Alarm_IRQHandler
OTG_FS_WKUP_IRQHandler
TIM8_BRK_TIM12_IRQHandler
TIM8_UP_TIM13_IRQHandler
TIM8_TRG_COM_TIM14_IRQHandler
TIM8_CC_IRQHandler
DMA1_Stream7_IRQHandler
FMC_IRQHandler
SDIO_IRQHandler
TIM5_IRQHandler
SPI3_IRQHandler
UART4_IRQHandler
UART5_IRQHandler
TIM6_DAC_IRQHandler
TIM7_IRQHandler
DMA2_Stream0_IRQHandler
DMA2_Stream1_IRQHandler
DMA2_Stream2_IRQHandler
DMA2_Stream3_IRQHandler
DMA2_Stream4_IRQHandler
CAN2_TX_IRQHandler
CAN2_RX0_IRQHandler
CAN2_RX1_IRQHandler
CAN2_SCE_IRQHandler
OTG_FS_IRQHandler
DMA2_Stream5_IRQHandler
DMA2_Stream6_IRQHandler
DMA2_Stream7_IRQHandler
USART6_IRQHandler
I2C3_EV_IRQHandler
I2C3_ER_IRQHandler
OTG_HS_EP1_OUT_IRQHandler
OTG_HS_EP1_IN_IRQHandler
OTG_HS_WKUP_IRQHandler
OTG_HS_IRQHandler
DCMI_IRQHandler
FPU_IRQHandler
SPI4_IRQHandler
SAI1_IRQHandler
SAI2_IRQHandler
QuadSPI_IRQHandler
CEC_IRQHandler
SPDIF_RX_IRQHandler
FMPI2C1_Event_IRQHandler
FMPI2C1_Error_IRQHandler
                B       .
                ENDP

;=========================== 栈/堆初始化 ====================================
                ALIGN

                IF      :DEF:__MICROLIB

                EXPORT  __initial_sp
                EXPORT  __heap_base
                EXPORT  __heap_limit

                ELSE

                IMPORT  __use_two_region_memory
                EXPORT  __user_initial_stackheap

__user_initial_stackheap PROC
                LDR     R0, =Heap_Mem
                LDR     R1, =(Stack_Mem + Stack_Size)
                LDR     R2, =(Heap_Mem + Heap_Size)
                LDR     R3, =Stack_Mem
                BX      LR
                ENDP

                ALIGN

                ENDIF

                END
