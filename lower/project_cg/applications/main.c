/*
 * Copyright (c) 2006-2024, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-12-19     RT-Thread    stm32f429igt6 minimal BSP
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <easyblink.h>
#include "cmt2300a_device.h"

/* 板载 LED：PH2、PH3，低电平点亮 */
#define LED0_PIN    GET_PIN(H, 2)
#define LED1_PIN    GET_PIN(H, 3)
#define LED_ACTIVE  PIN_LOW

int main(void)
{
    ebled_t led0;
    ebled_t led1;

    rt_kprintf("STM32F429IGT6 BSP started, SYSCLK = 180MHz.\n");
    rt_kprintf("LED control via easyblink: PH2 / PH3, active low.\n");

    /* 初始化 LED：由 easyblink 守护线程统一控制，占用 RAM 极少 */
    led0 = easyblink_init_led(LED0_PIN, LED_ACTIVE);
    led1 = easyblink_init_led(LED1_PIN, LED_ACTIVE);

    if (led0 == RT_NULL || led1 == RT_NULL)
    {
        rt_kprintf("easyblink init failed, check PKG_EASYBLINK_MAX_LED_NUMS.\n");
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
            rt_kprintf("CMT%u MODE_STA = 0x%02X (mode=0x%X)\n",
                       ch, sta, sta & CMT2300_MASK_CHIP_MODE_STA);
        } else {
            rt_kprintf("CMT%u read reg failed: %d\n", ch, ret);
        }
    }
}
MSH_CMD_EXPORT(cmt_test, read CMT2300A status registers);
