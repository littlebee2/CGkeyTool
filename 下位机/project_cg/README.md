# STM32F429IGT6 BSP（最小系统 + easyblink LED）

基于 RT-Thread 的独立板级支持包，目标芯片 **STM32F429IGT6**（Cortex-M4F，180MHz，1MB Flash，192KB SRAM）。

## 硬件配置

| 项目 | 配置 |
| :--- | :--- |
| MCU | STM32F429IGT6，LQFP176 |
| 时钟 | HSE 8MHz → PLL 180MHz（PLLM=4, PLLN=180, PLLP=DIV2，开启 Over-Drive） |
| 调试串口 | USART1，TX=PA9，RX=PA10，115200-8-N-1 |
| LED | PH2、PH3，低电平点亮，由 easyblink 软件包控制 |
| 链接脚本 | `board/linker_scripts/link.sct`（Flash 1MB / SRAM 192KB） |
| 编译器 | Keil MDK5，ARM Compiler 6（AC6/armclang） |

## 目录说明

```
project_cg/
├── applications/main.c        # 测试程序：easyblink 控制两个 LED
├── board/
│   ├── board.c / board.h      # 时钟配置、Flash/SRAM 参数
│   ├── Kconfig                # 板级外设配置（SOC_STM32F429IG、UART1）
│   ├── CubeMX_Config/         # HAL MSP：USART1 PA9/PA10
│   └── linker_scripts/link.sct
├── libraries/HAL_Drivers/     # RT-Thread STM32 HAL 驱动适配层
├── packages/                  # 依赖软件包（离线内置）
│   ├── CMSIS-Core-latest/
│   ├── stm32f4_cmsis_driver-latest/   # 含 F429 启动文件
│   ├── stm32f4_hal_driver-latest/
│   └── easyblink-latest/      # LED 闪烁包 V2.1.0
├── Kconfig / SConstruct / SConscript  # 构建与配置（RTT_ROOT 指向相邻源码树）
├── rtconfig.py / rtconfig.h / .config
└── project.uvprojx / project.uvoptx   # Keil5 工程（AC6）
```

RT-Thread 内核源码通过相对路径 `../rt-thread-master/rt-thread-master` 引用，**本工程不侵入源码树**。

## 快速上手

1. 用 Keil MDK5（AC6）打开 `project.uvprojx`。
   - 首次打开若提示缺少 `STM32F4xx_DFP` 设备支持包，按提示在线安装即可（工程已设为 `STM32F429IGTx`）。
2. 编译：Project → Build Target（F7）。
3. 下载：连接 ST-Link/DAP-Link 等调试器，点击 Download（F8）。
4. 验证：
   - PH2 以 500ms 亮 / 1000ms 周期闪烁；
   - PH3 以 200ms 亮 / 600ms 周期闪烁；
   - 串口 115200 输出：
     ```
      \ | /
     - RT -     Thread Operating System
      / | \     ... build ...
     STM32F429IGT6 BSP started, SYSCLK = 180MHz.
     LED control via easyblink: PH2 / PH3, active low.
     msh >
     ```

## 重新生成配置与工程

本机用 SCons（Python 模块）维护，未依赖 Env 工具：

```bash
# 重新生成 rtconfig.h（修改 .config 后）
RTT_ROOT=../rt-thread-master/rt-thread-master python -m SCons --pyconfig-silent

# 重新生成 Keil5 工程
RTT_ROOT=../rt-thread-master/rt-thread-master python -m SCons --target=mdk5
```

> 修改时钟/引脚后改 `board/board.c`、`board/CubeMX_Config/Src/stm32f4xx_hal_msp.c`、`applications/main.c`。
> `rtconfig.h` 由 `.config` 生成，请勿手工编辑。

## 编译验证记录

已用本机 Keil `UV4.exe -b` 命令行完整编译：**75 个目标文件全部编译成功**（含 main.c 与 easyblink.c），进入链接阶段。
唯一的链接错误为 `L6050U: code size (66130 bytes) exceeds the maximum allowed` —— 这是本机 Keil 未授权评估版的 32KB 代码上限所致，与本 BSP 代码无关；使用已授权 Keil 打开即可正常生成约 66KB 固件。HAL 库的 `[Wundef]` / `[Wpadded]` 警告不影响功能。

## easyblink API（本工程用法）

```c
#include <easyblink.h>
ebled_t led = easyblink_init_led(GET_PIN(H, 2), PIN_LOW); /* 低电平点亮 */
easyblink(led, -1, 500, 1000);  /* 无限闪烁：亮 500ms，周期 1000ms */
/* 还有：easyblink_stop() / easyblink_deinit() / eb_led_on() / eb_led_off() / eb_led_toggle() */
```
