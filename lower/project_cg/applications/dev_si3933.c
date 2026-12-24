/*
 * SI3933 RT-Thread 标准设备层实现
 *
 * 相对参考工程 Stm32F29 修复的架构问题：
 *   1. INIT_DEVICE_EXPORT 要求 int fn(void)，原实现签名带 const char* 参数；
 *   2. 原实现只 rt_device_register()，从未调用 init 回调，GPIO/寄存器配置没执行；
 *   3. 设备名参数传入却不用，硬编码 "si3933"；
 *   4. 空宏 SI3933_WAKE_PIN / SI3933_CL_DAT_PIN 与 WAKE()/CL_DAT() 展开为空；
 *   5. 锁在 dev 层但初始化路径绕过锁，且批量读写会被中途打断；
 *   6. read/write 返回类型 rt_size_t 与 rt_device 的 rt_ssize_t 签名不符；
 *   7. control 的 RESET / GET_STATUS 是空实现；
 *   8. 日志统一改为 ulog（tag: si3933），可运行时过滤。
 */
#include "dev_si3933.h"
#include "drv_si3933.h"

#define LOG_TAG     "si3933"
#define LOG_LVL     LOG_LVL_DBG
#include <ulog.h>

/* 上电寄存器配置表：来自参考工程（RFPDK 生成值），保留位 10..15 跳过 */
static const rt_uint8_t s_si3933_init_regs[] = {
    0x4e, 0x30, 0x20, 0x00, 0x3f, 0x69, 0x96, 0xe0, 0x00, 0x00,
    0x0f, 0x0f, 0x15, 0xff, 0x1d, 0x00, 0x00, 0x1f, 0x1c, 0x11,
    0x00
};
#define SI3933_INIT_REG_SKIP_BEGIN   10u
#define SI3933_INIT_REG_SKIP_END     15u

/* 天线谐振电容：三通道分别写入 0x11/0x12/0x13，再经 0x10 输出到 DAT 观察 */
static const rt_uint8_t s_si3933_tune_cap[3] = { 0x0du, 0x0du, 0x0du };
static const rt_uint8_t s_si3933_tune_out[3] = { 0x41u, 0x42u, 0x44u };

/* 当前参数集：0=RFPDK 整表(默认)，1=手写逐寄存器，可由 si3933_cfg 命令切换 */
static int s_current_profile = SI3933_DEFAULT_PROFILE;

/* 整包配置并逐字节回读校验 */
static rt_bool_t si3933_apply_config(si3933_dev_t dev)
{
    rt_bool_t ok = RT_TRUE;
    rt_size_t i;
    rt_uint8_t readback;

    for (i = 0u; i < sizeof(s_si3933_init_regs); i++)
    {
        if (i >= SI3933_INIT_REG_SKIP_BEGIN && i <= SI3933_INIT_REG_SKIP_END)
        {
            continue;                      /* 保留位，不写 */
        }

        drv_si3933_write_reg((rt_uint8_t)i, s_si3933_init_regs[i]);
        rt_hw_us_delay(100u);

        readback = drv_si3933_read_reg((rt_uint8_t)i);
        if (readback != s_si3933_init_regs[i])
        {
            LOG_E("reg 0x%02X write 0x%02X but read 0x%02X",
                  (int)i, s_si3933_init_regs[i], readback);
            ok = RT_FALSE;
        }
        rt_hw_us_delay(1000u);
    }

    dev->chip_ready = ok;
    return ok;
}

/* ---------------- 参数集 0：RFPDK 整表（工程原默认配置） ----------------
 * GPIO -> 0xC4 复位 -> 天线调谐(cap=0x0d×3) -> 寄存器表回读校验 -> 0xC0/0xC1
 */
static void si3933_apply_profile_0(si3933_dev_t si3933)
{
    rt_uint8_t i;

    si3933_gpio_init();
    drv_si3933_comm(0xC4u);               /* 恢复所有寄存器默认值 */
    rt_hw_us_delay(5000u);

    /* 天线调谐：逐通道设置谐振电容，短时把谐振信号送到 DAT 供示波器观察 */
    for (i = 0u; i < 3u; i++)
    {
        drv_si3933_write_reg((rt_uint8_t)(0x11u + i), s_si3933_tune_cap[i]);
        rt_hw_us_delay(2000u);
        drv_si3933_write_reg(0x10u, s_si3933_tune_out[i]);
        rt_hw_us_delay(10000u);
        drv_si3933_write_reg(0x10u, 0x00u);
    }
    if (!si3933_apply_config(si3933))
    {
        LOG_W("profile 0: some registers mismatch after config");
    }
    else
    {
        LOG_I("profile 0 (RFPDK): config done, %d registers verified",
              (int)(sizeof(s_si3933_init_regs) - 6u));
    }
    drv_si3933_comm(0xC0u);
    drv_si3933_comm(0xC1u);
}

/* ---------------- 参数集 1：手写逐寄存器配置（用户提供的初始化序列） ----------------
 * 0xC4 复位 -> 三通道调谐(0x11=0x11,0x12=0x1c,0x13=0x00) ->
 * 0x00=0xCE / 0x01=0xF0 / RC×2 / 0x02=0x20 / 0x15=0x10 /
 * 0x03=0x00 / 0x04=0x00 / 0x07=0x00 / 0x08=0x00 -> 0xC0
 */
static void si3933_apply_profile_1(si3933_dev_t si3933)
{
    si3933_gpio_init();
    drv_si3933_comm(0xC4u);               /* 复位所有寄存器为默认值 */
    rt_hw_us_delay(5000u);

    /* 天线调谐：通道 1/2/3 谐振电容 + DAT 观察 10ms 后关闭输出 */
    drv_si3933_write_reg(0x11u, 0x11u);   /* 通道1 谐振电容 180P + 24P */
    rt_hw_us_delay(2000u);
    drv_si3933_write_reg(0x10u, 0x41u);
    rt_hw_us_delay(10000u);
    drv_si3933_write_reg(0x10u, 0x00u);

    drv_si3933_write_reg(0x12u, 0x1cu);   /* 通道2 谐振电容 180P + 12P */
    rt_hw_us_delay(2000u);
    drv_si3933_write_reg(0x10u, 0x42u);
    rt_hw_us_delay(10000u);
    drv_si3933_write_reg(0x10u, 0x00u);

    drv_si3933_write_reg(0x13u, 0x00u);   /* 通道3 谐振电容 100P + 24P */
    rt_hw_us_delay(2000u);
    drv_si3933_write_reg(0x10u, 0x44u);
    rt_hw_us_delay(10000u);
    drv_si3933_write_reg(0x10u, 0x00u);

    drv_si3933_write_reg(0x00u, 0xCEu);   /* 32位 Pattern，通道1/2/3 开启 */
    drv_si3933_write_reg(0x01u, 0xF0u);   /* AGC 增减增益；使能绝对阈值 */
    drv_si3933_rc();                      /* 内部晶振校验 */
    drv_si3933_rc();
    drv_si3933_write_reg(0x02u, 0x20u);   /* 开启 G_BOOST，绝对阈值降低 */
    drv_si3933_write_reg(0x15u, 0x10u);   /* 进一步增加增益 */
    drv_si3933_write_reg(0x03u, 0x00u);   /* 前导 >2.3ms，符号速率 1490 */
    drv_si3933_write_reg(0x04u, 0x00u);
    drv_si3933_write_reg(0x07u, 0x00u);   /* 超时 200ms，波特率 12 */
    drv_si3933_write_reg(0x08u, 0x00u);   /* 唤醒频率 95-150kHz */
    drv_si3933_comm(0xC0u);

    si3933->chip_ready = RT_TRUE;
    LOG_I("profile 1 (manual): config done");
}

/* 公共分派入口 */
static void si3933_apply_profile(si3933_dev_t si3933, int profile)
{
    if (profile == 1)
        si3933_apply_profile_1(si3933);
    else
        si3933_apply_profile_0(si3933);
}

/* 上电初始化：按默认参数集配置 */
static rt_err_t si3933_init(rt_device_t dev)
{
    si3933_apply_profile((si3933_dev_t)dev, s_current_profile);
    return RT_EOK;
}

static rt_err_t si3933_open(rt_device_t dev, rt_uint16_t oflag)
{
    return RT_EOK;
}

static rt_err_t si3933_close(rt_device_t dev)
{
    return RT_EOK;
}

/* 批量读寄存器：pos 为起始地址，一次加锁完成，返回实际读取字节数 */
static rt_ssize_t si3933_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    if (buffer == RT_NULL)
    {
        return -RT_EINVAL;
    }

    drv_si3933_read_regs((rt_uint8_t)pos, (rt_uint8_t *)buffer, size);
    return (rt_ssize_t)size;
}

/* 批量写寄存器：pos 为起始地址，一次加锁完成，返回实际写入字节数 */
static rt_ssize_t si3933_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{
    if (buffer == RT_NULL)
    {
        return -RT_EINVAL;
    }

    drv_si3933_write_regs((rt_uint8_t)pos, (const rt_uint8_t *)buffer, size);
    return (rt_ssize_t)size;
}

static rt_err_t si3933_control(rt_device_t dev, int cmd, void *args)
{
    si3933_dev_t si3933 = (si3933_dev_t)dev;
    struct si3933_reg_arg *reg;

    switch (cmd)
    {
    case SI3933_CTRL_RESET:
        drv_si3933_comm(0xC4u);
        rt_hw_us_delay(5000u);
        si3933_apply_config(si3933);
        break;

    case SI3933_CTRL_GET_STATUS:
        if (args == RT_NULL)
        {
            return -RT_EINVAL;
        }
        *(rt_uint8_t *)args = drv_si3933_read_reg(SI3933_STATUS_REG);
        break;

    case SI3933_CTRL_READ_REG:
        if (args == RT_NULL)
        {
            return -RT_EINVAL;
        }
        reg = (struct si3933_reg_arg *)args;
        reg->val = drv_si3933_read_reg(reg->addr);
        break;

    case SI3933_CTRL_WRITE_REG:
        if (args == RT_NULL)
        {
            return -RT_EINVAL;
        }
        reg = (struct si3933_reg_arg *)args;
        drv_si3933_write_reg(reg->addr, reg->val);
        reg->val = drv_si3933_read_reg(reg->addr);   /* 回写到 arg 便于校验 */
        break;

    case SI3933_CTRL_RC_CAL:
        drv_si3933_rc();
        break;

    case SI3933_CTRL_SET_PROFILE:
        if (args == RT_NULL)
        {
            return -RT_EINVAL;
        }
        {
            int profile = *(int *)args;
            if (profile != 0 && profile != 1)
            {
                return -RT_EINVAL;
            }
            s_current_profile = profile;
            si3933_apply_profile(si3933, profile);
            LOG_I("switched to profile %d", profile);
        }
        break;

    case SI3933_CTRL_GET_PROFILE:
        if (args == RT_NULL)
        {
            return -RT_EINVAL;
        }
        *(int *)args = s_current_profile;
        break;

    default:
        return -RT_ERROR;
    }

    return RT_EOK;
}

/* 便捷接口：按设备名查找后读写单个寄存器 */
rt_err_t si3933_read_reg(rt_uint8_t addr, rt_uint8_t *val)
{
    struct si3933_reg_arg arg;
    rt_device_t dev;
    rt_err_t ret;

    if (val == RT_NULL)
    {
        return -RT_EINVAL;
    }
    dev = rt_device_find(SI3933_DEVICE_NAME);
    if (dev == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    arg.addr = addr;
    arg.val  = 0u;
    ret = rt_device_control(dev, SI3933_CTRL_READ_REG, &arg);
    if (ret == RT_EOK)
    {
        *val = arg.val;
    }
    return ret;
}

rt_err_t si3933_write_reg(rt_uint8_t addr, rt_uint8_t val)
{
    struct si3933_reg_arg arg;
    rt_device_t dev = rt_device_find(SI3933_DEVICE_NAME);

    if (dev == RT_NULL)
    {
        return -RT_ENOSYS;
    }

    arg.addr = addr;
    arg.val  = val;
    return rt_device_control(dev, SI3933_CTRL_WRITE_REG, &arg);
}

/* 便捷接口：切换/读取参数集 */
rt_err_t si3933_set_profile(int profile)
{
    rt_device_t dev = rt_device_find(SI3933_DEVICE_NAME);
    if (dev == RT_NULL)
    {
        return -RT_ENOSYS;
    }
    return rt_device_control(dev, SI3933_CTRL_SET_PROFILE, &profile);
}

int si3933_get_profile(void)
{
    return s_current_profile;
}

/* 命令行：si3933_cfg [0|1]，切换并立即重配；无参打印当前参数集 */
static void si3933_cfg(int argc, char **argv)
{
    if (argc < 2)
    {
        LOG_I("current profile = %d (%s)", s_current_profile,
              s_current_profile == 1 ? "manual" : "RFPDK");
        LOG_I("usage: si3933_cfg <0|1>  0=RFPDK整表(默认) 1=手写逐寄存器");
        return;
    }
    if (rt_strcmp(argv[1], "0") == 0 || rt_strcmp(argv[1], "1") == 0)
    {
        int profile = atoi(argv[1]);
        rt_err_t ret = si3933_set_profile(profile);
        if (ret != RT_EOK)
        {
            LOG_E("set profile failed: %d", (int)ret);
        }
    }
    else
    {
        LOG_W("profile must be 0 or 1");
    }
}
MSH_CMD_EXPORT(si3933_cfg, switch SI3933 register profile 0/1);

/* 调试命令：打印寄存器快照，验证移植后 SPI 时序是否正确 */
static void si3933_dump(int argc, char **argv)
{
    rt_uint8_t i;

    for (i = 0u; i < 0x20u; i += 8u)
    {
        LOG_I("regs 0x%02X..0x%02X: %02X %02X %02X %02X %02X %02X %02X %02X",
              (int)i, (int)(i + 7u),
              drv_si3933_read_reg(i),      drv_si3933_read_reg(i + 1u),
              drv_si3933_read_reg(i + 2u), drv_si3933_read_reg(i + 3u),
              drv_si3933_read_reg(i + 4u), drv_si3933_read_reg(i + 5u),
              drv_si3933_read_reg(i + 6u), drv_si3933_read_reg(i + 7u));
    }
}
MSH_CMD_EXPORT(si3933_dump, dump SI3933 registers);

/* 自动初始化入口：签名必须是 int fn(void) */
int rt_hw_si3933_init(void)
{
    si3933_dev_t si3933;
    rt_err_t ret;

    si3933 = rt_calloc(1, sizeof(struct si3933_device));
    if (si3933 == RT_NULL)
    {
        LOG_E("calloc device failed");
        return -RT_ENOMEM;
    }

    si3933->parent.type       = RT_Device_Class_Char;
    si3933->parent.rx_indicate = RT_NULL;
    si3933->parent.tx_complete = RT_NULL;
    si3933->parent.init        = si3933_init;
    si3933->parent.open        = si3933_open;
    si3933->parent.close       = si3933_close;
    si3933->parent.read        = si3933_read;
    si3933->parent.write       = si3933_write;
    si3933->parent.control     = si3933_control;
    si3933->parent.user_data   = RT_NULL;

    ret = rt_device_register(&si3933->parent, SI3933_DEVICE_NAME,
                             RT_DEVICE_FLAG_RDWR);
    if (ret != RT_EOK)
    {
        LOG_E("register device failed: %d", (int)ret);
        rt_free(si3933);
        return ret;
    }

    /* 关键修复：register 不会调用 init 回调，必须显式调用，
     * 否则 GPIO 与上电寄存器配置根本不会执行。 */
    ret = rt_device_init(&si3933->parent);
    if (ret != RT_EOK)
    {
        LOG_E("device init failed: %d", (int)ret);
        return ret;
    }

    LOG_I("device registered and initialized");
    return RT_EOK;
}
INIT_DEVICE_EXPORT(rt_hw_si3933_init);
