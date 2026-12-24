/*
 * Copyright (c) 2006-2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-12-19     RT-Thread    stm32f429igt6 minimal BSP
 * 2026-12-22     WorkBuddy    switch all console output to ulog (tag: app.main)
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <easyblink.h>
#include "cmt2300a_device.h"

/* ulog 标签与编译期级别（必须在 include <ulog.h> 之前定义）。
 * msh 里可用 ulog_tag_lvl / ulog_tag / ulog_kw / ulog_lvl 做运行时过滤，
 * 例如：ulog_tag_lvl app.main 3  只保留 app.main 的 INFO 及以上。 */
#define LOG_TAG     "app.main"
#define LOG_LVL     LOG_LVL_DBG
#include <ulog.h>

/* 板载 LED：PH2、PH3，低电平点亮 */
#define LED0_PIN    GET_PIN(H, 2)
#define LED1_PIN    GET_PIN(H, 3)
#define LED_ACTIVE  PIN_LOW

/* 时钟配置诊断（定义在 board/board.c） */
extern volatile rt_uint32_t g_clk_fail_stage;
extern volatile rt_uint32_t g_clk_status;
extern volatile rt_uint32_t g_hse_mismatch;
extern volatile rt_uint32_t g_boot_memrmp;
extern volatile rt_uint32_t g_boot_vtor;

int main(void)
{
    ebled_t led0;
    ebled_t led1;

    LOG_I("STM32F429IGT6 BSP started, SYSCLK = %dMHz (SystemCoreClock=%d)",
          (int)(SystemCoreClock / 1000000), (int)SystemCoreClock);
    if (g_clk_fail_stage != 0u)
    {
        LOG_W("clock config failed at stage %d (HAL status=%d), fallback to HSI 16MHz",
              (int)g_clk_fail_stage, (int)g_clk_status);
    }
    if (g_hse_mismatch != 0u)
    {
        LOG_W("HSE_VALUE does not match BSP_HSE_MHZ, SystemCoreClock may be wrong!");
    }
    /* 启动映射诊断：为 0 表示从主 Flash 正常启动；为 1 表示复位时映射到了
     * ST 系统 bootloader（BOOT0=1 或 jump2bl 残留），那就解释得通"卡死且无输出" */
    LOG_I("Boot map: MEMRMP=0x%02X (0=Flash,1=SysMem/bootloader), VTOR=0x%08X",
          (int)g_boot_memrmp, (int)g_boot_vtor);
    if (g_boot_memrmp != 0u)
    {
        LOG_W("booted with system-memory remap; power-cycle with BOOT0=0 is required");
    }
    LOG_D("LED control via easyblink: PH2 / PH3, active low");

    /* 初始化 LED：由 easyblink 守护线程统一控制，占用 RAM 极少 */
    led0 = easyblink_init_led(LED0_PIN, LED_ACTIVE);
    led1 = easyblink_init_led(LED1_PIN, LED_ACTIVE);

    if (led0 == RT_NULL || led1 == RT_NULL)
    {
        LOG_E("easyblink init failed, check PKG_EASYBLINK_MAX_LED_NUMS");
        return -RT_ERROR;
    }

    /* PH2：无限次闪烁，亮 500ms，周期 1000ms */
    easyblink(led0, -1, 500, 1000);
    /* PH3：无限次闪烁，亮 200ms，周期 600ms */
    easyblink(led1, -1, 200, 600);

    return RT_EOK;
}

/* 调试命令：读取三路 CMT2300A 的芯片状态寄存器，验证 SPI 读写是否正常。
 * 用法：在 msh 里输入 cmt_test
 * 若读到 0x02(STBY) 或 0x05(RX) 说明驱动与寄存器初始化正常；
 * 若全为 0x00/0xFF，请检查软件 SPI 引脚映射与硬件接线。 */
static void cmt_test(int argc, char **argv)
{
    rt_uint8_t ch;

    for (ch = 0u; ch < CMT_CH_NUM; ch++) {
        rt_uint8_t sta = 0u;
        rt_err_t ret = cmt2300a_read_reg(ch, CMT2300_CUS_MODE_STA, &sta);

        if (ret == RT_EOK) {
            LOG_I("CMT%u MODE_STA = 0x%02X (mode=0x%X)",
                  ch, sta, sta & CMT2300_MASK_CHIP_MODE_STA);
        } else {
            LOG_E("CMT%u read reg failed: %d", ch, ret);
        }
    }
}
MSH_CMD_EXPORT(cmt_test, read CMT2300A status registers);

/* 软件跳转到 ST 系统 bootloader（串口/USB DFU），用于"免改 BOOT0 硬件"重新烧录。
 * 用法：程序正常运行时，在 msh 里输入 jump2bl，芯片会进入系统 bootloader，
 *       随后用 STM32CubeProgrammer 经 UART/USB 连接即可重新下载固件。
 * 前提：程序仍可运行、串口可通信。若芯片已彻底锁死（SWD 无法 attach、
 *       串口也无输出），则只能用硬件 BOOT0=1 或 connect-under-reset 救砖。 */
#define STM32_SYS_MEM_BASE      0x1FFF0000UL   /* STM32F4 系统存储器起始地址 */
#define STM32_SYSCFG_BASE       0x40013800UL   /* SYSCFG 寄存器基址 */

static void jump2bl(int argc, char **argv)
{
    typedef void (*pFunction)(void);
    volatile rt_uint32_t *syscfg_memrmp = (volatile rt_uint32_t *)(STM32_SYSCFG_BASE + 0x00u);
    pFunction Jump_To_Bootloader;
    rt_uint32_t jump_addr;

    LOG_I("Jump to system bootloader ...");
    LOG_W("after this, a plain software reset still boots the bootloader");
    LOG_W("power-cycle with BOOT0=0 (or disconnect USB-TTL DTR/RTS) to return to app");
    rt_thread_mdelay(20);   /* 让打印发完 */

    /* 关中断、停 SysTick，恢复干净的运行环境 */
    __disable_irq();
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;

    /* 把系统存储器重映射到 0x00000000，等效于 BOOT0=1。
     * 该位不会被软件复位清除（复位时由 BOOT 引脚重新锁存），所以跳转后
     * 单纯"软件复位/调试复位"仍会进 bootloader，必须断电重启并让 BOOT0=0。 */
    *syscfg_memrmp = (*syscfg_memrmp & ~0x07u) | 0x01u;

    /* 从系统存储器向量表取 MSP 与复位向量并跳转 */
    jump_addr = *(volatile rt_uint32_t *)(STM32_SYS_MEM_BASE + 4u);
    Jump_To_Bootloader = (pFunction)jump_addr;
    __set_MSP(*(volatile rt_uint32_t *)STM32_SYS_MEM_BASE);
    Jump_To_Bootloader();
}
MSH_CMD_EXPORT(jump2bl, jump to ST system bootloader for re-flashing);

/* 打印启动/时钟/映射诊断，便于定位"串口无输出、看起来卡死" */
static void bootinfo(int argc, char **argv)
{
    LOG_I("SYSCLK       = %d MHz (SystemCoreClock=%d)",
          (int)(SystemCoreClock / 1000000), (int)SystemCoreClock);
    LOG_I("MEMRMP@reset = 0x%02X (0=Flash,1=SysMem/bootloader,2=SRAM)",
          (int)g_boot_memrmp);
    LOG_I("VTOR@reset   = 0x%08X, current = 0x%08X",
          (int)g_boot_vtor, (int)SCB->VTOR);
    LOG_I("MEMRMP now   = 0x%02X", (int)(SYSCFG->MEMRMP & 0x07u));
    LOG_I("clock stage  = %d (0=OK), HAL status = %d, HSE mismatch = %d",
          (int)g_clk_fail_stage, (int)g_clk_status, (int)g_hse_mismatch);
}
MSH_CMD_EXPORT(bootinfo, show boot map / clock diagnostics);
