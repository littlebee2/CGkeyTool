/*
 * SI3933 底层驱动实现
 *
 * 分层原则：本文件只处理 SDI 三线时序与总线并发，不包含任何设备模型逻辑。
 * 所有对外 API 内部加锁；批量接口一次加锁完成整段操作。
 * 时序严格对照参考工程 Stm32F29/applications/si3933/drv_si3933.c 与芯片手册。
 */
#include "drv_si3933.h"

static rt_mutex_t s_si3933_bus_lock = RT_NULL;

/* 锁未创建时（初始化之前被误调用）直接放行，避免空指针访问。 */
static void si3933_bus_lock(void)
{
    if (s_si3933_bus_lock != RT_NULL)
    {
        rt_mutex_take(s_si3933_bus_lock, RT_WAITING_FOREVER);
    }
}

static void si3933_bus_unlock(void)
{
    if (s_si3933_bus_lock != RT_NULL)
    {
        rt_mutex_release(s_si3933_bus_lock);
    }
}

void si3933_gpio_init(void)
{
    /* 幂等：重复调用不重复创建锁，也不改变已配置的引脚状态 */
    if (s_si3933_bus_lock == RT_NULL)
    {
        s_si3933_bus_lock = rt_mutex_create("si3933bus", RT_IPC_FLAG_PRIO);
    }

    SI3933_GPIO_CLK_ENABLE();

    rt_pin_mode(SI3933_POWER_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(SI3933_POWER_PIN, PIN_HIGH);

    rt_pin_mode(SI3933_CS_PIN,   PIN_MODE_OUTPUT);
    rt_pin_mode(SI3933_SCLK_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(SI3933_SDI_PIN,  PIN_MODE_OUTPUT);
    rt_pin_mode(SI3933_SDO_PIN,  PIN_MODE_INPUT);
    rt_pin_mode(SI3933_DAT_PIN,  PIN_MODE_INPUT);

#ifdef SI3933_WAKE_PIN
    rt_pin_mode(SI3933_WAKE_PIN, PIN_MODE_INPUT);
#endif
#ifdef SI3933_CL_DAT_PIN
    rt_pin_mode(SI3933_CL_DAT_PIN, PIN_MODE_INPUT);
#endif

//    /* 空闲电平：CS 低、SCLK 低、SDI 低 */
//    rt_pin_write(SI3933_CS_PIN,   PIN_LOW);
//    rt_pin_write(SI3933_SCLK_PIN, PIN_LOW);
//    rt_pin_write(SI3933_SDI_PIN,  PIN_LOW);
}

/* ---------------- 内部无锁时序原语 ---------------- */

/* 写寄存器：16 位帧 = addr[7:0] + data[7:0]，MSB 先出 */
static void si3933_write_reg_nolock(rt_uint8_t reg_addr, rt_uint8_t data)
{
    rt_uint8_t i;
	//    rt_uint16_t frame = (rt_uint16_t)(((rt_uint16_t)reg_addr << 8) | data);
		rt_uint16_t frame = (rt_uint16_t)(((rt_uint16_t)reg_addr* 256) + data);
    SI3933_CS_H();
    SI3933_SCLK_L();
    SI3933_SDI_L();

    for (i = 0u; i < 16u; i++)
    {
        if (frame & 0x8000u)
        {
            SI3933_SDI_H();
        }
        else
        {
            SI3933_SDI_L();
        }
        frame = (rt_uint16_t)(frame << 1);

        SI3933_SCLK_H();
        rt_hw_us_delay(2u);
        SI3933_SCLK_L();          /* 下降沿采样 */
        rt_hw_us_delay(1u);
    }

    SI3933_CS_L();
    SI3933_SCLK_L();
    SI3933_SDI_L();
    rt_hw_us_delay(10u);
}

/* 读寄存器：先发 8 位地址（bit6=1 表示读），再从 SDO 读 8 位 */
static rt_uint8_t si3933_read_reg_nolock(rt_uint8_t reg_addr)
{
    rt_uint8_t i;
    rt_uint8_t value = 0u;

    SI3933_SCLK_L();
    SI3933_SDI_L();
    SI3933_CS_H();

    reg_addr |= 0x40u;            /* bit6 = 1：读命令 */

    for (i = 0u; i < 8u; i++)
    {
        if (reg_addr & 0x80u)
        {
            SI3933_SDI_H();
        }
        else
        {
            SI3933_SDI_L();
        }
        reg_addr = (rt_uint8_t)(reg_addr << 1);

        SI3933_SCLK_H();
        rt_hw_us_delay(2u);
        SI3933_SCLK_L();
        rt_hw_us_delay(1u);
    }

    SI3933_SDI_L();
    SI3933_SCLK_L();
    for (i = 0u; i < 8u; i++)
    {
        SI3933_SCLK_H();
        rt_hw_us_delay(2u);
        SI3933_SCLK_L();
        rt_hw_us_delay(1u);

        value = (rt_uint8_t)(value << 1);
        if (SI3933_SDO() != 0)
        {
            value |= 0x01u;
        }
    }

    SI3933_SDI_L();
    SI3933_CS_L();
    return value;
}

/* 直接命令：8 位帧（bit7..6=11 时为命令，例如 0xC4 = 恢复默认寄存器） */
static void si3933_comm_nolock(rt_uint8_t com)
{
    rt_uint8_t i;

    SI3933_CS_H();
    SI3933_SCLK_L();
    SI3933_SDI_L();

    for (i = 0u; i < 8u; i++)
    {
        if (com & 0x80u)
        {
            SI3933_SDI_H();
        }
        else
        {
            SI3933_SDI_L();
        }
        com = (rt_uint8_t)(com << 1);

        SI3933_SCLK_H();          /* 上升沿：主机输出 */
        rt_hw_us_delay(2u);
        SI3933_SCLK_L();          /* 下降沿：芯片采样 */
        rt_hw_us_delay(1u);
    }

    SI3933_CS_L();
    SI3933_SCLK_L();
    SI3933_SDI_L();
    rt_hw_us_delay(10u);
}

/* 内部 RC 振荡器校准：0xC2 命令 + 65 个 32.768kHz 时钟周期 */
static void si3933_rc_nolock(void)
{
    rt_uint8_t i;
    rt_uint8_t addr = 0xC2u;

    SI3933_CS_H();
    SI3933_SCLK_L();
    SI3933_SDI_L();

    for (i = 0u; i < 8u; i++)
    {
        if (addr & 0x80u)
        {
            SI3933_SDI_H();
        }
        else
        {
            SI3933_SDI_L();
        }
        addr = (rt_uint8_t)(addr << 1);

        SI3933_SCLK_H();
        rt_hw_us_delay(2u);
        SI3933_SCLK_L();
        rt_hw_us_delay(1u);
    }

    for (i = 0u; i < 65u; i++)
    {
        SI3933_SCLK_L();
        rt_hw_us_delay(15u);
        SI3933_SCLK_H();
        rt_hw_us_delay(15u);
    }

    SI3933_CS_L();
    SI3933_SCLK_L();
    SI3933_SDI_L();
    rt_hw_us_delay(10u);
}

/* ---------------- 对外线程安全 API ---------------- */

void drv_si3933_write_reg(rt_uint8_t reg_addr, rt_uint8_t data)
{
    si3933_bus_lock();
    si3933_write_reg_nolock(reg_addr, data);
    si3933_bus_unlock();
}

rt_uint8_t drv_si3933_read_reg(rt_uint8_t reg_addr)
{
    rt_uint8_t value;

    si3933_bus_lock();
    value = si3933_read_reg_nolock(reg_addr);
    si3933_bus_unlock();
    return value;
}

void drv_si3933_write_regs(rt_uint8_t reg_addr, const rt_uint8_t *buf, rt_size_t len)
{
    rt_size_t i;

    if (buf == RT_NULL)
    {
        return;
    }

    si3933_bus_lock();
    for (i = 0u; i < len; i++)
    {
        si3933_write_reg_nolock((rt_uint8_t)(reg_addr + i), buf[i]);
    }
    si3933_bus_unlock();
}

void drv_si3933_read_regs(rt_uint8_t reg_addr, rt_uint8_t *buf, rt_size_t len)
{
    rt_size_t i;

    if (buf == RT_NULL)
    {
        return;
    }

    si3933_bus_lock();
    for (i = 0u; i < len; i++)
    {
        buf[i] = si3933_read_reg_nolock((rt_uint8_t)(reg_addr + i));
    }
    si3933_bus_unlock();
}

void drv_si3933_comm(rt_uint8_t com)
{
    si3933_bus_lock();
    si3933_comm_nolock(com);
    si3933_bus_unlock();
}

void drv_si3933_rc(void)
{
    si3933_bus_lock();
    si3933_rc_nolock();
    si3933_bus_unlock();
}
