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
