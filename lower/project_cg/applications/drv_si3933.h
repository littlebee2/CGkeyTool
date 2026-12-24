/*
 * SI3933 底层驱动：GPIO 配置与三线制 SDI 时序
 *
 * 架构约定：
 *   - 本层只负责"总线级"操作，所有对外 API 内部自带总线互斥锁，线程安全；
 *   - dev_si3933.c 负责 RT-Thread 设备模型与业务，不再重复加锁；
 *   - 批量读写接口一次加锁完成整段操作，避免多字节寄存器序列被中途打断。
 *
 * 引脚宏均可用工程全局宏覆盖（例如 Keil -D 或 board.h 中定义）。
 */
#ifndef __DRV_SI3933_H__
#define __DRV_SI3933_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

/* ================= 引脚定义（GET_PIN(port,pin)） ================= */
#ifndef SI3933_POWER_PIN
#define SI3933_POWER_PIN    GET_PIN(D, 5)   /* PD5：模块供电控制，高有效 */
#endif
#ifndef SI3933_CS_PIN
#define SI3933_CS_PIN       GET_PIN(B, 9)   /* PB9：片选，高有效（见手册 SDI 时序） */
#endif
#ifndef SI3933_SCLK_PIN
#define SI3933_SCLK_PIN     GET_PIN(I, 4)   /* PI4：时钟 */
#endif
#ifndef SI3933_SDI_PIN
#define SI3933_SDI_PIN      GET_PIN(I, 5)   /* PI5：主机输出 -> 芯片输入 */
#endif
#ifndef SI3933_SDO_PIN
#define SI3933_SDO_PIN      GET_PIN(I, 6)   /* PI6：芯片输出 -> 主机输入 */
#endif
#ifndef SI3933_DAT_PIN
#define SI3933_DAT_PIN      GET_PIN(E, 1)   /* PE1：谐振信号输出，仅用于天线调谐观察 */
#endif
/* WAKE / CL_DAT 在原理图中未使用，保留为可选宏；未定义时不会生成任何代码。 */

/* ================= GPIO 时钟 =================
 * 不伪装成 HAL 的 __HAL_RCC_xxx 宏，避免与 HAL 命名空间冲突。 */
#define SI3933_GPIO_CLK_ENABLE()          do {                    \
                                              __HAL_RCC_GPIOB_CLK_ENABLE(); \
                                              __HAL_RCC_GPIOD_CLK_ENABLE(); \
                                              __HAL_RCC_GPIOE_CLK_ENABLE(); \
                                              __HAL_RCC_GPIOI_CLK_ENABLE(); \
                                          } while (0)

/* ================= 底层电平操作 ================= */
#define SI3933_CS_H()       rt_pin_write(SI3933_CS_PIN,   PIN_HIGH)
#define SI3933_CS_L()       rt_pin_write(SI3933_CS_PIN,   PIN_LOW)
#define SI3933_SCLK_H()     rt_pin_write(SI3933_SCLK_PIN, PIN_HIGH)
#define SI3933_SCLK_L()     rt_pin_write(SI3933_SCLK_PIN, PIN_LOW)
#define SI3933_SDI_H()      rt_pin_write(SI3933_SDI_PIN,  PIN_HIGH)
#define SI3933_SDI_L()      rt_pin_write(SI3933_SDI_PIN,  PIN_LOW)
#define SI3933_SDO()        rt_pin_read(SI3933_SDO_PIN)
#define SI3933_DAT()        rt_pin_read(SI3933_DAT_PIN)

#ifdef __cplusplus
extern "C" {
#endif

/* GPIO 初始化（幂等，重复调用不会重复创建锁） */
void si3933_gpio_init(void);

/* 单寄存器读写（内部加锁，线程安全） */
void drv_si3933_write_reg(rt_uint8_t reg_addr, rt_uint8_t data);
rt_uint8_t drv_si3933_read_reg(rt_uint8_t reg_addr);

/* 批量寄存器读写：一次加锁完成整段操作（内部按地址自增） */
void drv_si3933_write_regs(rt_uint8_t reg_addr, const rt_uint8_t *buf, rt_size_t len);
void drv_si3933_read_regs(rt_uint8_t reg_addr, rt_uint8_t *buf, rt_size_t len);

/* SDI 直接命令 / 内部 RC 校准（内部加锁） */
void drv_si3933_comm(rt_uint8_t com);
void drv_si3933_rc(void);

#ifdef __cplusplus
}
#endif

/* 兼容参考工程旧函数名 */
#define Si3933Gpio_Init()   si3933_gpio_init()

#endif /* __DRV_SI3933_H__ */
