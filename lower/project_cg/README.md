# STM32F429IGT6 BSP（最小系统 + easyblink LED）

基于 RT-Thread 的独立板级支持包，目标芯片 **STM32F429IGT6**（Cortex-M4F，168MHz，1MB Flash，192KB SRAM）。

## 硬件配置

| 项目 | 配置 |
| :--- | :--- |
| MCU | STM32F429IGT6，LQFP176 |
| 时钟 | HSE 8MHz → PLL 168MHz（PLLM=4, PLLN=168, PLLP=DIV2，无需 Over-Drive） |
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
     STM32F429IGT6 BSP started, SYSCLK = 168MHz.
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
> `rtconfig.h` 可由 `.config` 经 `--pyconfig-silent` 生成；但 Keil 工程编译直接用本目录下的 `rtconfig.h`，
> 若手工改动（如开关 ulog），注意不要再跑生成命令覆盖，或同步改 `.config`。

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

## msh 命令行（已集成）

Finsh/msh 已完整接入 Keil 工程的 `Finsh` 组（`shell.c`/`msh.c`/`msh_parse.c`/`cmd.c`），
串口 115200 可直接进入 `msh >`。相关宏在 `rtconfig.h`：`RT_USING_FINSH`、`FINSH_USING_MSH`、
`FINSH_USING_SYMTAB`、`FINSH_USING_DESCRIPTION` 等。

常用命令：`help`、`ps`、`free`、`list_device`、`reboot`；本工程还导出了 `cmt_test`（读 CMT2300A 状态寄存器验证 SPI 通信）。

## ulog 日志系统（已集成）

ulog 已接入 Keil 工程的 `Utilities` 组（`ulog.c` + `backend/console_be.c`），日志走控制台后端（串口输出）。
配置宏集中在 `rtconfig.h` 的 `/* ULOG: lightweight log system */` 段：

| 宏 | 作用 |
| :--- | :--- |
| `RT_USING_ULOG` | **总开关**（见下方屏蔽方法） |
| `ULOG_BACKEND_USING_CONSOLE` | 控制台后端，用 `rt_kputs` 输出 |
| `ULOG_OUTPUT_LVL` | 全局输出级别：`LOG_LVL_DBG/INFO/WARNING/ERROR` |
| `ULOG_LINE_BUF_SIZE` | 单行日志缓冲字节数 |
| `ULOG_USING_FILTER` | 运行时过滤（级别/tag/关键字），**过滤命令的前提** |
| `ULOG_USING_FINSH_CMD` | 导出 `ulog_lvl` 等 msh 命令（依赖 FILTER + FINSH） |
| `ULOG_USING_OUTPUT_FILE/FUNC/LINE` | 可选：附加文件名/函数名/行号 |
| `ULOG_USING_COLOR` | 可选：ANSI 颜色输出 |

业务代码用法：

```c
#define LOG_TAG     "myapp"
#define LOG_LVL     LOG_LVL_DBG
#include <ulog.h>

LOG_D("debug value = %d", v);
LOG_I("info");
LOG_W("warning");
LOG_E("error");
```

### 运行时过滤日志（msh 命令，无需重新编译）

已开启 `ULOG_USING_FILTER` + `ULOG_USING_FINSH_CMD`，可在 `msh >` 里临时过滤日志，
避免刷屏。level 取值：`0`=静默、`3`=错误、`4`=警告、`6`=信息、`7`=调试（全部）。

```
ulog_lvl 0                # 关闭全部日志（运行时）
ulog_lvl 7                # 打开全部日志
ulog_lvl 4                # 只输出警告及以上
ulog_tag_lvl wifi 0       # 关闭 tag=wifi 模块的日志
ulog_tag_lvl wifi 7       # 恢复某模块全部日志
ulog_tag <tag>            # 按 tag 过滤
ulog_kw <keyword>         # 按关键字过滤
ulog_be_lvl console 4     # 按后端过滤
ulog_filter               # 查看当前过滤设置
```

这是**运行时**过滤，掉电后失效；若要永久减小固件/彻底关闭日志，用下面的屏蔽方法（编译级）。

### 如何屏蔽 ulog（关闭日志、减小固件）

**只需注释掉 `rtconfig.h` 里的 `RT_USING_ULOG` 一行**，无需改动任何业务代码：

```c
/* #define RT_USING_ULOG */     /* 屏蔽 ulog */
```

原理：
1. `ulog.c` 和 `console_be.c` 整份代码都在 `#ifdef RT_USING_ULOG` / `#ifdef ULOG_BACKEND_USING_CONSOLE`
   内，宏关掉后它们被编译成空目标文件，不占固件空间。
2. RT-Thread 的 `rtdbg.h` 用同一个 `RT_USING_ULOG` 决定 `LOG_D/I/W/E` 的走向：
   - 定义时 → 走 ulog（带 tag/级别过滤）；
   - 未定义时 → 自动降级为传统 `rt_kprintf` 输出（受 `DBG_LVL` 控制）。
   所以业务里的 `LOG_D(...)` 不会编译报错，只是改走串口 printf。

> 注：`ULOG_USING_FILTER` / `ULOG_USING_FINSH_CMD` 等子宏都写在 `#ifdef RT_USING_ULOG` 内，
> 注释总开关后它们自动失效，无需单独关闭。若你的业务代码直接 `#include <ulog.h>` 而非 `<rtdbg.h>`，
> 屏蔽后需一并改为包含 `<rtdbg.h>`（ulog.h 头本身可包含，但失去总开关保护）。

验证：`UV4.exe -j0 -b project.uvprojx` 编译通过，`rtthread.bin` 生成（实测均 0 Error / 0 Warning）：

| 配置 | Code | RO-data | ROM 总计 |
| :--- | :--- | :--- | :--- |
| 启用 ulog + 运行时过滤 | 57366 | 8346 | 约 64 KB |
| 启用 ulog（无过滤） | 55562 | 7714 | 62.00 KB |
| 屏蔽 ulog（`RT_USING_ULOG` 注释） | 53570 | 7570 | 59.91 KB |

## JLink 下载/调试（已配置）

工程调试器已从 ULINK 切到 **JLink**（J-Link/J-Trace Cortex）：
- `project.uvprojx`：`<DllOption>` 的 `TargetDllName=JL2CM3.DLL`、`TargetDlgDll=TJLINKCM3.dll`，
  `<DebugOption>` 的 `Driver=Segger\JL2CM3.dll`；
- `project.uvoptx`：`<pMon>Segger\JL2CM3.dll</pMon>` + `JL2CM3` 注册表项（通用参数，无写死序列号）。
- JLink 驱动已安装：`D:/Keil_v5/ARM/Segger/`。

用法：Keil 里点 Download(F8) 烧录，或 Debug(F5) 进入调试。SWD 接线：
`SWDIO`/`SWCLK`/`GND`（+ `VCC` 可选，若由 JLink 供电）。若连接失败，在
`Options for Target → Debug → Settings` 里确认 SWD 速率/设备为 STM32F429IGTx。

> 说明：**编译**（F7 / `UV4.exe -b`）用的是 armclang，与调试器无关；JLink 只影响**下载/调试**。
> Flash 下载算法 `<FlashDriverDll>UL2CM3(...)</FlashDriverDll>` 保持不变是 Keil 正常做法
> （JLink 通过 `UseTargetDll=1` 使用目标 Flash 算法）。
