/*
 * SI3933 RT-Thread 标准设备层
 *
 * 架构约定：
 *   - 本层负责设备注册、控制命令分发、上电配置表，不直接操作 GPIO 时序；
 *   - 总线互斥锁由 drv_si3933.c 统一维护，本层不再重复加锁；
 *   - 自动初始化入口必须是 int fn(void) 形式，不能带参数。
 */
#ifndef __DEV_SI3933_H__
#define __DEV_SI3933_H__

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

#define SI3933_DEVICE_NAME      "si3933"

/* ================= 上电默认参数集 =================
 * 0 = RFPDK 整表（当前工程原配置，天线调谐 cap=0x0d×3）
 * 1 = 手写逐寄存器配置（0x11=0x11 / 0x12=0x1c / 0x13=0x00, 0x00=0xCE ...）
 * 可用命令行 si3933_cfg <0|1> 运行时切换并立即重配芯片。
 */
#ifndef SI3933_DEFAULT_PROFILE
#define SI3933_DEFAULT_PROFILE  0
#endif

/* ================= 控制命令 ================= */
#define SI3933_CTRL_RESET       0x01u   /* 0xC4 直接命令：恢复寄存器默认值 */
#define SI3933_CTRL_GET_STATUS  0x02u   /* 读取状态寄存器快照，args -> rt_uint8_t* */
#define SI3933_CTRL_READ_REG    0x03u   /* args -> struct si3933_reg_arg* */
#define SI3933_CTRL_WRITE_REG   0x04u   /* args -> struct si3933_reg_arg* */
#define SI3933_CTRL_RC_CAL      0x05u   /* 0xC2 直接命令：内部 RC 校准 */
#define SI3933_CTRL_SET_PROFILE 0x06u   /* 切换参数集并立即重配，args -> int* (0/1) */
#define SI3933_CTRL_GET_PROFILE 0x07u   /* 读取当前参数集，args -> int* */

/* 状态快照寄存器：按实际手册定义调整 */
#ifndef SI3933_STATUS_REG
#define SI3933_STATUS_REG       0x00u
#endif

struct si3933_reg_arg
{
    rt_uint8_t addr;
    rt_uint8_t val;
};

/* 设备对象：parent 必须是第一个成员，便于 rt_device 强转 */
struct si3933_device
{
    struct rt_device parent;
    rt_bool_t chip_ready;
};
typedef struct si3933_device *si3933_dev_t;

#ifdef __cplusplus
extern "C" {
#endif

/* 自动初始化入口（无参数，供 INIT_DEVICE_EXPORT 使用） */
int rt_hw_si3933_init(void);

/* 便捷接口：按设备名查找后读写寄存器（内部经 drv 层总线锁保护） */
rt_err_t si3933_read_reg(rt_uint8_t addr, rt_uint8_t *val);
rt_err_t si3933_write_reg(rt_uint8_t addr, rt_uint8_t val);

/* 参数集切换：0=RFPDK整表(默认)，1=手写逐寄存器；切换后立即重配芯片 */
rt_err_t si3933_set_profile(int profile);
int      si3933_get_profile(void);

#ifdef __cplusplus
}
#endif

#endif /* __DEV_SI3933_H__ */
