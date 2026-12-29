#include "cmt2300a_device.h"

/* ulog 标签与编译期级别（必须在 include <ulog.h> 之前定义）。
 * msh 里可用 ulog_tag_lvl cmt2300a 2 只看本驱动的警告/错误，
 * 或 ulog_kw CMT 按关键字过滤。 */
#define LOG_TAG     "cmt2300a"
#define LOG_LVL     LOG_LVL_DBG
#include <ulog.h>

/* 说明：本工程 drv_gpio.c 已实现 EXTI0/1/2 的 IRQHandler 并接管 PIN 设备，
 * 这里不再直接定义 IRQHandler，改用 rt_pin_attach_irq 注册回调，避免重复定义。
 * DWT/CoreDebug 由 stm32f4xx.h -> core_cm4.h 提供，无需包含 HAL 头。 */

struct cmt2300a_dev cmt_dev[CMT_CH_NUM];

static rt_mutex_t spi_mutex = RT_NULL;   /* 3 路共享 SPI 总线的互斥锁 */
static rt_mq_t    cfg_mq    = RT_NULL;   /* 配置线程消息队列 */

/* ============================================================
 * 默认寄存器 bank 表（参考设计，来自 cmt2300a_paramsss.c）
 * 适用于 DIRECT 模式；实际射频参数须由 RFPDK 生成后替换。
 * ============================================================ */
//static const rt_uint8_t g_cmt_cmt_bank[CMT2300_CMT_BANK_SIZE] = {
//    0x00, 0x66, 0xEC, 0x1C, 0xF0, 0x80,
//    0x14, 0x08, 0x91, 0x02, 0x02, 0xD0,
//};
//static const rt_uint8_t g_cmt_sys_bank[CMT2300_SYSTEM_BANK_SIZE] = {
//    0xAE, 0xE0, 0x35, 0x00, 0x00, 0xF4,
//    0x10, 0xE2, 0x42, 0x20, 0x00, 0x81,
//};
//static const rt_uint8_t g_cmt_freq_bank[CMT2300_FREQUENCY_BANK_SIZE] = {
//    0x42, 0x9A, 0x2A, 0x1C, 0x42, 0x84, 0x78, 0x1B,
//};
//static const rt_uint8_t g_cmt_datarate_bank[CMT2300_DATA_RATE_BANK_SIZE] = {
//    0xC5, 0xC1, 0x12, 0x10, 0xCB, 0x13,
//    0x01, 0x0A, 0x9F, 0x5A, 0x29, 0x29,
//    0xC0, 0x73, 0x01, 0x53, 0x20, 0x00,
//    0xB4, 0x00, 0x00, 0x01, 0x00, 0x00,
//};
//static const rt_uint8_t g_cmt_baseband_bank[CMT2300_BASEBAND_BANK_SIZE] = {
//    0x12, 0x08, 0x00, 0xAA, 0x02, 0x00,
//    0x00, 0x00, 0x00, 0x00, 0x00, 0xD4,
//    0x2D, 0x00, 0x1F, 0x00, 0x00, 0x00,
//    0x00, 0x00, 0x00, 0x00, 0x00, 0x60,
//    0xFF, 0x00, 0x00, 0x1F, 0x10,
//};
//static const rt_uint8_t g_cmt_tx_bank[CMT2300_TX_BANK_SIZE] = {
//    0x50, 0x26, 0x03, 0x00, 0x01, 0x30,
//    0x00, 0x37, 0x0A, 0x3F, 0x7F,
//};


/* [CMT Bank] */
static const rt_uint8_t g_cmt_cmt_bank[CMT2300_CMT_BANK_SIZE] = {
    0x00,
    0x66,
    0xEC,
    0x1C,
    0xF0,
    0x80,
    0x14,
    0x08,
    0x91,
    0x02,
    0x02,
    0xD0,
};

/* [System Bank] */
static const rt_uint8_t g_cmt_sys_bank[CMT2300_SYSTEM_BANK_SIZE] = {
    0xAE,
    0xE0,
    0x35,
    0x00,
    0x00,
    0xF4,
    0x10,
    0xE2,
    0x42,
    0x20,
    0x00,
    0x81,
};

/* [Frequency Bank] */
static const rt_uint8_t g_cmt_freq_bank[CMT2300_FREQUENCY_BANK_SIZE] = {
    0x42,
    0x6C,
    0x1C,
    0x1E,
    0x42,
    0x56,
    0x6A,
    0x1D,
};

/* [Data Rate Bank] */
static const rt_uint8_t g_cmt_datarate_bank[CMT2300_DATA_RATE_BANK_SIZE] = {
    0xF2,
    0x5C,
    0x12,
    0x10,
    0xCB,
    0x13,
    0x01,
    0x0A,
    0x9F,
    0x5A,
    0x29,
    0x29,
    0xC0,
    0xB1,
    0x01,
    0x53,
    0x18,
    0x00,
    0xB4,
    0x00,
    0x00,
    0x01,
    0x00,
    0x00,
};

/* [Baseband Bank] */
static const rt_uint8_t g_cmt_baseband_bank[CMT2300_BASEBAND_BANK_SIZE] = {
    0x12,
    0x08,
    0x00,
    0xAA,
    0x02,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0xD4,
    0x2D,
    0x00,
    0x1F,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x00,
    0x60,
    0xFF,
    0x00,
    0x00,
    0x1F,
    0x10,
};

/* [Tx Bank] */
static const rt_uint8_t g_cmt_tx_bank[CMT2300_TX_BANK_SIZE] = {
    0x50,
    0x26,
    0x03,
    0x00,
    0x01,
    0x30,
    0x00,
    0x37,
    0x0A,
    0x3F,
    0x7F,
};

/*
 * 发射功率档位 -> CUS_TX2(0x56) 写入值。
 * 注意：CMT2300A 的 PA 功率在 RFPDK 生成的发射区寄存器中编码，
 * 没有独立的线性功率寄存器。下表为占位值（默认档位取 bank 原值），
 * 实际产品必须按所用匹配网络/频点用 RFPDK 重新生成并替换。
 */
static const rt_uint8_t g_cmt_power_tbl[8] = {
    0x26, 0x24, 0x22, 0x20, 0x1E, 0x1C, 0x1A, 0x18,
};

/* ============================================================
 * 软件 SPI 总线底层（3 线：CS / FCS / SCLK / SDA）
 * 三路共用 SCLK/SDA，各自独立 CS/FCS；全部在 spi_mutex 保护下调用。
 * 参考 CMOSTEK Cmt2300a_Bus.c，适配 RT-Thread PIN 设备。
 * ============================================================ */
static void cmt_bus_delay(void)
{
#if CMT_BUS_DELAY_US
    rt_hw_us_delay(1);
#else
    volatile rt_uint32_t i;
    for (i = 0u; i < CMT_BUS_DELAY_COUNT; i++) {
        __NOP();
    }
#endif
}

static void cmt_clk_write(const struct cmt2300a_dev *d, rt_base_t level)
{
    rt_pin_write(CMT_SPI_SCLK_PIN, level);
}

static void cmt_dat_write(const struct cmt2300a_dev *d, rt_base_t level)
{
    rt_pin_write(CMT_SPI_SDA_PIN, level);
}

static rt_uint8_t cmt_dat_read(const struct cmt2300a_dev *d)
{
    return (rt_uint8_t)rt_pin_read(CMT_SPI_SDA_PIN);
}

static void cs_write(const struct cmt2300a_dev *d, rt_base_t level)
{
    rt_pin_write(d->cs_pin, level);
}

static void fcs_write(const struct cmt2300a_dev *d, rt_base_t level)
{
    rt_pin_write(d->fcs_pin, level);
}

/* 上升沿发送一个字节 */
static void cmt_send_byte(const struct cmt2300a_dev *d, rt_uint8_t data)
{
    rt_uint8_t i;

    for (i = 0u; i < 8u; i++) {
        cmt_clk_write(d, PIN_LOW);
        cmt_dat_write(d, (data & 0x80u) ? PIN_HIGH : PIN_LOW);
        cmt_bus_delay();
        data <<= 1;
        cmt_clk_write(d, PIN_HIGH);
        cmt_bus_delay();
    }
}

/* 上升沿接收一个字节 */
static rt_uint8_t cmt_recv_byte(const struct cmt2300a_dev *d)
{
    rt_uint8_t i;
    rt_uint8_t data = 0u;

    for (i = 0u; i < 8u; i++) {
        cmt_clk_write(d, PIN_LOW);
        cmt_bus_delay();
        cmt_clk_write(d, PIN_HIGH);
        data <<= 1;
        if (cmt_dat_read(d)) {
            data |= 0x01u;
        }
        cmt_bus_delay();
    }
    return data;
}

/* 底层寄存器写：addr[6:0] + 数据（bit7=0 表示写）
 * 按 CMT2300A AN142 / Datasheet §5.1：寄存器区每次 CSB 拉低只写 1 个寄存器，
 * 不支持地址自增（只有 FIFO 访问才支持连续写）。因此每个字节都必须带自己的地址。 */
static void cmt_bus_write_reg(const struct cmt2300a_dev *d, rt_uint8_t addr, rt_uint8_t val)
{
    rt_pin_mode(CMT_SPI_SDA_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(CMT_SPI_SCLK_PIN, PIN_MODE_OUTPUT);
    cmt_dat_write(d, PIN_HIGH);
    cmt_clk_write(d, PIN_LOW);

    rt_pin_mode(d->fcs_pin, PIN_MODE_OUTPUT);
    fcs_write(d, PIN_HIGH);
    rt_pin_mode(d->cs_pin, PIN_MODE_OUTPUT);
    cs_write(d, PIN_LOW);

    cmt_bus_delay();
    cmt_bus_delay();

    cmt_send_byte(d, addr & 0x7Fu);   /* r/w = 0 */
    cmt_send_byte(d, val);

    cmt_clk_write(d, PIN_LOW);
    cmt_bus_delay();
    cmt_bus_delay();

    cmt_dat_write(d, PIN_HIGH);
    rt_pin_mode(CMT_SPI_SDA_PIN, PIN_MODE_INPUT);
    fcs_write(d, PIN_HIGH);
    cs_write(d, PIN_HIGH);
}

/* 批量写连续寄存器：在同一 mutex 内逐寄存器写 addr..addr+len-1。
 * 仍省掉每次调用的 mutex 抢占，但每字节独立 CS 事务、带正确地址。 */
static void cmt_bus_write_regs(const struct cmt2300a_dev *d, rt_uint8_t addr,
                               const rt_uint8_t *buf, rt_uint32_t len)
{
    rt_uint32_t i;
    for (i = 0u; i < len; i++) {
        cmt_bus_write_reg(d, (rt_uint8_t)((addr + i) & 0x7Fu), buf[i]);
    }
}

/* 底层寄存器读：addr|0x80 后切换 SDA 为输入读回 */
static rt_uint8_t cmt_bus_read_reg(const struct cmt2300a_dev *d, rt_uint8_t addr)
{
    rt_uint8_t val;

    rt_pin_mode(CMT_SPI_SDA_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(CMT_SPI_SCLK_PIN, PIN_MODE_OUTPUT);
    cmt_dat_write(d, PIN_HIGH);
    cmt_clk_write(d, PIN_LOW);

    rt_pin_mode(d->fcs_pin, PIN_MODE_OUTPUT);
    fcs_write(d, PIN_HIGH);
    rt_pin_mode(d->cs_pin, PIN_MODE_OUTPUT);
    cs_write(d, PIN_LOW);

    cmt_bus_delay();
    cmt_bus_delay();

    cmt_send_byte(d, addr | 0x80u);   /* r/w = 1 */

    /* 必须在 SCL 下降沿之前把 SDA 切成输入 */
    rt_pin_mode(CMT_SPI_SDA_PIN, PIN_MODE_INPUT);
    val = cmt_recv_byte(d);

    cmt_clk_write(d, PIN_LOW);
    cmt_bus_delay();
    cmt_bus_delay();

    cs_write(d, PIN_HIGH);
    cmt_dat_write(d, PIN_HIGH);
    rt_pin_mode(CMT_SPI_SDA_PIN, PIN_MODE_INPUT);
    fcs_write(d, PIN_HIGH);

    return val;
}

/* 总线引脚初始空闲电平 */
static void cmt_bus_init(const struct cmt2300a_dev *d)
{
    rt_pin_mode(d->cs_pin,  PIN_MODE_OUTPUT);
    rt_pin_mode(d->fcs_pin, PIN_MODE_OUTPUT);
    rt_pin_mode(CMT_SPI_SCLK_PIN, PIN_MODE_OUTPUT);
    rt_pin_mode(CMT_SPI_SDA_PIN,  PIN_MODE_OUTPUT);

    cs_write(d, PIN_HIGH);
    fcs_write(d, PIN_HIGH);
    cmt_clk_write(d, PIN_HIGH);
    cmt_dat_write(d, PIN_HIGH);
    rt_pin_mode(CMT_SPI_SDA_PIN, PIN_MODE_INPUT);

    cmt_bus_delay();
    cmt_bus_delay();
    cmt_bus_delay();
    cmt_bus_delay();
    cmt_bus_delay();
}

/* ============================================================
 * 寄存器读写封装（忙等芯片状态）
 * 注意：以下函数均要求调用方已持有 spi_mutex。
 * ============================================================ */
static rt_err_t cmt_reg_write(const struct cmt2300a_dev *d, rt_uint8_t addr, rt_uint8_t val)
{
    cmt_bus_write_reg(d, addr, val);
    return RT_EOK;
}

static rt_uint8_t cmt_reg_read(const struct cmt2300a_dev *d, rt_uint8_t addr)
{
    return cmt_bus_read_reg(d, addr);
}

static rt_uint8_t cmt_get_status(const struct cmt2300a_dev *d)
{
    return cmt_reg_read(d, CMT2300_CUS_MODE_STA) & CMT2300_MASK_CHIP_MODE_STA;
}

static rt_bool_t cmt_wait_status(const struct cmt2300a_dev *d, rt_uint8_t status)
{
    rt_uint8_t i;

    for (i = 0u; i < 10u; i++) {
        if (status == cmt_get_status(d)) {
            return RT_TRUE;
        }
        rt_thread_mdelay(1u);
    }
    return RT_FALSE;
}

static void cmt_soft_reset(const struct cmt2300a_dev *d)
{
    cmt_reg_write(d, 0x7F, 0xFFu);
}

static void cmt_go_stby(const struct cmt2300a_dev *d)
{
    cmt_reg_write(d, CMT2300_CUS_MODE_CTL, CMT2300_GO_STBY);
    cmt_wait_status(d, CMT2300_STA_STBY);
}

static void cmt_go_rx(const struct cmt2300a_dev *d)
{
    cmt_reg_write(d, CMT2300_CUS_MODE_CTL, CMT2300_GO_RX);
    cmt_wait_status(d, CMT2300_STA_RX);
}

static void cmt_clear_irq(const struct cmt2300a_dev *d)
{
    cmt_reg_write(d, CMT2300_CUS_INT_CLR1, 0xFFu);
    cmt_reg_write(d, CMT2300_CUS_INT_CLR2, 0xFFu);
}

/* 整包写一个 bank 并逐字节回读校验 */
static rt_bool_t cmt_config_bank(const struct cmt2300a_dev *d, rt_uint8_t base,
                                 const rt_uint8_t *bank, rt_uint8_t len)
{
    rt_bool_t ok = RT_TRUE;
    rt_uint8_t i;

    for (i = 0u; i < len; i++) {
        rt_uint8_t value;
        cmt_reg_write(d, (rt_uint8_t)(i + base), bank[i]);
        value = cmt_reg_read(d, (rt_uint8_t)(i + base));
        if (value != bank[i]) {
            LOG_E("[CMT%d] cfg fail: addr=0x%02X wr=0x%02X rd=0x%02X",
                  d->ch, (rt_uint32_t)(i + base), bank[i], value);
            ok = RT_FALSE;
        }
    }
    return ok;
}

/* 一次性写全部 6 组寄存器 */
static rt_bool_t cmt_apply_all_banks(const struct cmt2300a_dev *d)
{
    rt_bool_t ok = RT_TRUE;

    ok &= cmt_config_bank(d, CMT2300_CMT_BANK_ADDR,       g_cmt_cmt_bank,       CMT2300_CMT_BANK_SIZE);
    ok &= cmt_config_bank(d, CMT2300_SYSTEM_BANK_ADDR,    g_cmt_sys_bank,       CMT2300_SYSTEM_BANK_SIZE);
    ok &= cmt_config_bank(d, CMT2300_FREQUENCY_BANK_ADDR, g_cmt_freq_bank,      CMT2300_FREQUENCY_BANK_SIZE);
    ok &= cmt_config_bank(d, CMT2300_DATA_RATE_BANK_ADDR, g_cmt_datarate_bank,  CMT2300_DATA_RATE_BANK_SIZE);
    ok &= cmt_config_bank(d, CMT2300_BASEBAND_BANK_ADDR,  g_cmt_baseband_bank,  CMT2300_BASEBAND_BANK_SIZE);
    ok &= cmt_config_bank(d, CMT2300_TX_BANK_ADDR,        g_cmt_tx_bank,        CMT2300_TX_BANK_SIZE);
    return ok;
}

/* 配置为 DIRECT 模式：DATA_MODE=00，TX 数据源选 GPIO */
static void cmt_set_direct_mode(const struct cmt2300a_dev *d)
{ 
	cmt_reg_write(d, CMT2300_CUS_IO_SEL, CMT2300_GPIO2_SEL_DOUT | CMT2300_GPIO3_SEL_DOUT | CMT2300_GPIO2_SEL_DOUT);
	//配置direct模式
	rt_uint8_t tmp = cmt_reg_read(d, CMT2300_CUS_PKT1);//读取数据模式
	tmp &= (~0x01); //Direct 模式（默认）
	cmt_reg_write(d, CMT2300_CUS_PKT1, tmp);
	//配置tx数据源
	tmp = cmt_reg_read(d,CMT2300_TX_BANK_ADDR);//读取数据模式
	tmp |= 0x02; //TX_DIN_SOURCE
	cmt_reg_write(d, CMT2300_TX_BANK_ADDR, tmp);
}

/* 芯片完整初始化：软复位 -> 待机 -> 保留配置 -> 关 LFOSC ->
 * 清中断 -> 整包寄存器 -> DIRECT 模式 -> 进入接收 */
static rt_err_t cmt_chip_init(const struct cmt2300a_dev *d)
{
    rt_uint8_t tmp;

    cmt_bus_init(d);

    cmt_soft_reset(d);
    rt_thread_mdelay(20u);

    cmt_go_stby(d);

    tmp = cmt_reg_read(d, CMT2300_CUS_MODE_STA);
    tmp |= CMT2300_MASK_CFG_RETAIN;      /* 保留配置 */
    tmp &= (rt_uint8_t)~CMT2300_MASK_RSTN_IN_EN;  /* 关闭 RSTN_IN */
    cmt_reg_write(d, CMT2300_CUS_MODE_STA, tmp);

    /* 关闭 LFOSC（SYS2 bit7..5） */
    tmp = cmt_reg_read(d, 0x0Cu);
    tmp &= 0x1Fu;
    cmt_reg_write(d, 0x0Cu, tmp);

    cmt_clear_irq(d);

    if (!cmt_apply_all_banks(d)) {
        LOG_E("[CMT%d] register configuration has readback mismatch", d->ch);
    }

    cmt_set_direct_mode(d);
    cmt_clear_irq(d);
    cmt_go_rx(d);

    LOG_I("[CMT%d] chip init done, DIRECT mode, entered RX", d->ch);
    return RT_EOK;
}

/* 频点设置：freq = base + channel × ofs × 2.5kHz */
static rt_err_t cmt_set_frequency(const struct cmt2300a_dev *d, rt_uint32_t freq_hz)
{
    rt_int32_t delta;
    rt_uint32_t channel;
    const rt_uint32_t step = CMT_FREQ_STEP_HZ * CMT_FREQ_OFS_DEFAULT;

    cmt_reg_write(d, CMT2300_CUS_FREQ_OFS, (rt_uint8_t)CMT_FREQ_OFS_DEFAULT);

    if (freq_hz >= CMT_BASE_FREQ_HZ) {
        delta = (rt_int32_t)(freq_hz - CMT_BASE_FREQ_HZ);
    } else {
        delta = -(rt_int32_t)(CMT_BASE_FREQ_HZ - freq_hz);
    }

    channel = (rt_uint32_t)(delta < 0 ? -delta : delta) / step;
    if (channel > 255u) {
        channel = 255u;                   /* 最大跳频范围 637.5 kHz */
    }

    cmt_reg_write(d, CMT2300_CUS_FREQ_CHNL, (rt_uint8_t)channel);
    return RT_EOK;
}

/* 功率档位设置（见表 g_cmt_power_tbl 说明） */
static rt_err_t cmt_set_power(const struct cmt2300a_dev *d, rt_uint8_t level)
{
    if (level > 7u) {
        return -RT_EINVAL;
    }
    cmt_reg_write(d, CMT2300_CUS_TX2, g_cmt_power_tbl[level]);
    return RT_EOK;
}

/* ============================================================
 * DWT 周期计数器（5.95ns @168MHz，按 SystemCoreClock 自动换算）
 * ============================================================ */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    /* 只在首次使能时清零：DWT->CYCCNT 与 si3933 共享，运行中清零会打乱对方时间戳 */
    if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk))
    {
        DWT->CYCCNT = 0u;
        DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

/* ISR 入队（极速内联） */
rt_inline void edge_push(struct cmt2300a_dev *d, rt_uint32_t ts, rt_uint8_t lv)
{
    rt_uint16_t w = d->wr;
    rt_uint16_t n = (w + 1u) & EDGE_BUF_MASK;
    if (n != d->rd) {
        d->buf[w].ts    = ts;
        d->buf[w].level = lv;
        d->wr = n;
        d->stat.edges++;
    } else {
        d->stat.overflow++;
    }
}

/* ============================================================
 * DOUT 边沿回调 ×3：由 BSP PIN 设备分派，第一条指令读 DWT 时间戳
 * 参数 args = 对应路的 struct cmt2300a_dev*
 * ============================================================ */
static void cmt_dout_isr(void *args)
{
    struct cmt2300a_dev *d = (struct cmt2300a_dev *)args;
    rt_uint32_t ts = DWT->CYCCNT;
    rt_uint8_t  lv = (rt_pin_read(d->dout_pin) == PIN_HIGH) ? 1u : 0u;

    edge_push(d, ts, lv);
}

/* ============================================================
 * DOUT 引脚 + PIN 中断初始化（替代原 HAL EXTI 直配）
 * 注意：默认只挂载中断、不使能采集（dout_cap_on = 0）。
 * 由检测模块在需要判调制时按需开启，避免扫频全程灌入噪声边沿。
 * ============================================================ */
static rt_err_t cap_gpio_exti_init(void)
{
    static const rt_base_t dout_pins[CMT_CH_NUM] = {
        CMT_CH0_DOUT_PIN, CMT_CH1_DOUT_PIN, CMT_CH2_DOUT_PIN
    };
    rt_uint8_t i;

    for (i = 0u; i < CMT_CH_NUM; i++) {
        cmt_dev[i].dout_pin = dout_pins[i];
        cmt_dev[i].dout_cap_on = RT_FALSE;
        rt_pin_mode(dout_pins[i], PIN_MODE_INPUT_PULLUP);
        if (rt_pin_attach_irq(dout_pins[i], PIN_IRQ_MODE_RISING_FALLING,
                              cmt_dout_isr, &cmt_dev[i]) != RT_EOK) {
            LOG_E("[CMT%d] attach irq failed on pin %d", i, (int)dout_pins[i]);
            return -RT_ERROR;
        }
        /* 此处刻意不使能：采集开关交给 cmt2300a_dout_capture_enable() */
    }

    return RT_EOK;
}

/* ============================================================
 * 解码参数 seqlock：配置线程写（双缓冲），解码线程读（一致性快照）
 * 单写单读场景，无锁，写入极低频（上位机下发时才写）
 * ============================================================ */
static void decode_param_set(struct cmt2300a_dev *d,
                             const struct cmt_decode_param *p)
{
    rt_uint8_t next;

    d->dec_seq++;                        /* 变奇数：写入中 */
    __DMB();

    next = d->dec_active ^ 1u;           /* 写非活动缓冲 */
    d->dec_param[next] = *p;
    d->dec_active = next;                /* 切换为活动缓冲 */

    __DMB();
    d->dec_seq++;                        /* 变偶数：写入完成 */
}

void cmt2300a_get_decode_param(rt_uint8_t ch, struct cmt_decode_param *out)
{
    struct cmt2300a_dev *d = &cmt_dev[ch];
    rt_uint32_t s1, s2;
    rt_uint8_t  idx;

    do {
        s1 = d->dec_seq;                 /* 读序列号 */
        __DMB();
        idx = d->dec_active;
        *out = d->dec_param[idx];        /* 拷贝活动缓冲 */
        __DMB();
        s2 = d->dec_seq;                 /* 再读序列号 */
    } while ((s1 & 1u) || (s1 != s2));   /* 写入中或版本变化则重试 */
}

/* ============================================================
 * 底层 SPI 寄存器写（已实现：软件模拟 SPI）
 * ============================================================ */
static rt_err_t cmt_spi_write(struct cmt2300a_dev *d, rt_uint8_t addr, rt_uint8_t val)
{
    return cmt_reg_write(d, addr, val);
}

/* 对外寄存器读/写（带总线锁，线程安全） */
rt_err_t cmt2300a_read_reg(rt_uint8_t ch, rt_uint8_t addr, rt_uint8_t *val)
{
    rt_err_t ret = RT_EOK;

    if (ch >= CMT_CH_NUM || val == RT_NULL || spi_mutex == RT_NULL) {
        return -RT_EINVAL;
    }

    rt_mutex_take(spi_mutex, RT_WAITING_FOREVER);
    *val = cmt_reg_read(&cmt_dev[ch], addr);
    rt_mutex_release(spi_mutex);

    return ret;
}

rt_err_t cmt2300a_write_reg(rt_uint8_t ch, rt_uint8_t addr, rt_uint8_t val)
{
    if (ch >= CMT_CH_NUM || spi_mutex == RT_NULL) {
        return -RT_EINVAL;
    }

    rt_mutex_take(spi_mutex, RT_WAITING_FOREVER);
    cmt_reg_write(&cmt_dev[ch], addr, val);
    rt_mutex_release(spi_mutex);

    return RT_EOK;
}

/* 批量写连续寄存器：一次加锁内逐寄存器写 addr..addr+len-1。
 * 用于整组写 6 个 bank（0x00..0x5F 共 96 字节），
 * 每字节独立 CS 事务带正确地址，省掉的是逐次调用的 mutex 抢占。 */
rt_err_t cmt2300a_write_burst(rt_uint8_t ch, rt_uint8_t addr,
                              const rt_uint8_t *buf, rt_uint32_t len)
{
    if (ch >= CMT_CH_NUM || spi_mutex == RT_NULL ||
        buf == RT_NULL || len == 0u) {
        return -RT_EINVAL;
    }

    rt_mutex_take(spi_mutex, RT_WAITING_FOREVER);
    cmt_bus_write_regs(&cmt_dev[ch], addr, buf, len);
    rt_mutex_release(spi_mutex);

    return RT_EOK;
}

/* 解码线程与采集开关共用的边沿基准：每次重新开采集时置 first_edge，
 * 让第一个边沿只做时间基准、不产出跨越关闭窗口的伪脉宽，避免污染 edges。 */
static rt_uint32_t g_last_ts[CMT_CH_NUM] = {0};
static rt_uint8_t  g_last_lv[CMT_CH_NUM] = {0};
static rt_bool_t   g_dout_first_edge[CMT_CH_NUM] = {RT_TRUE, RT_TRUE, RT_TRUE};

/* DOUT 边沿捕获开关：关闭只停 EXTI 采集，DOUT 引脚电平输出不受影响。
 * 扫频阶段关闭可避免噪声边沿灌满 512 缓冲并伪造出"稳定码流"。 */
void cmt2300a_dout_capture_enable(rt_uint8_t ch, rt_bool_t on)
{
    if (ch >= CMT_CH_NUM) return;
    if (cmt_dev[ch].dout_cap_on == on) return;

    rt_pin_irq_enable(cmt_dev[ch].dout_pin,
                      on ? PIN_IRQ_ENABLE : PIN_IRQ_DISABLE);
    cmt_dev[ch].dout_cap_on = on;
    /* 切换时清空缓冲并复位边沿基准，避免关闭前残留或跨窗伪脉宽污染下一次判定 */
    cmt_dev[ch].wr = 0u;
    cmt_dev[ch].rd = 0u;
    if (on) g_dout_first_edge[ch] = RT_TRUE;
}

rt_bool_t cmt2300a_dout_capture_is_on(rt_uint8_t ch)
{
    if (ch >= CMT_CH_NUM) return RT_FALSE;
    return cmt_dev[ch].dout_cap_on;
}

/* ============================================================
 * 设备 ops 实现
 * ============================================================ */

static rt_err_t cmt_init(rt_device_t dev)
{
    struct cmt2300a_dev *d = (struct cmt2300a_dev *)dev;
    d->wr = 0u;
    d->rd = 0u;
    rt_memset(&d->stat, 0, sizeof(d->stat));
    d->dec_seq = 0u;
    d->dec_active = 0u;
    rt_memset(d->dec_param, 0, sizeof(d->dec_param));
    d->chip_ready = RT_FALSE;
    return RT_EOK;
}

static rt_err_t cmt_open(rt_device_t dev, rt_uint16_t oflag)
{
    return RT_EOK;
}

static rt_err_t cmt_close(rt_device_t dev)
{
    return RT_EOK;
}

/* read：解码线程从本设备的缓冲取边沿事件（非阻塞） */
static rt_ssize_t cmt_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{
    struct cmt2300a_dev *d = (struct cmt2300a_dev *)dev;
    edge_t *out = (edge_t *)buffer;
    rt_size_t n = 0u;
    rt_uint16_t r = d->rd;
    rt_uint16_t w = d->wr;

    while ((r != w) && (n < size)) {
        out[n++] = d->buf[r];
        r = (r + 1u) & EDGE_BUF_MASK;
    }
    d->rd = r;
    return n;
}

/* control：配置线程调用，内部加 SPI 锁；解码参数走 seqlock 发布 */
static rt_err_t cmt_control(rt_device_t dev, int cmd, void *args)
{
    struct cmt2300a_dev *d = (struct cmt2300a_dev *)dev;
    union cmt_arg *a = (union cmt_arg *)args;
    rt_err_t ret = RT_EOK;

    switch (cmd) {
    /* --- 解码参数：不碰 SPI，seqlock 发布给解码线程 --- */
    case CMT_CTRL_SET_DECODE_PARAM:
        decode_param_set(d, &a->dec);
        break;

    /* --- RF 配置：加 SPI 锁写寄存器 --- */
    case CMT_CTRL_SET_FREQ:
    case CMT_CTRL_SET_POWER:
    case CMT_CTRL_APPLY_CFG:
    case CMT_CTRL_GET_STAT:
    case CMT_CTRL_RESET:
    case CMT_CTRL_READ_REG:
    case CMT_CTRL_WRITE_REG:
    case CMT_CTRL_INIT_CHIP:
    default:
        rt_mutex_take(spi_mutex, RT_WAITING_FOREVER);
        switch (cmd) {
        case CMT_CTRL_SET_FREQ:
            d->cfg.freq_hz = a->val;
            ret = cmt_set_frequency(d, d->cfg.freq_hz);  /* 写 FREQ_OFS/FREQ_CHNL */
            LOG_D("[CMT%d] set freq %d Hz, ret=%d", d->ch, (int)d->cfg.freq_hz, ret);
            break;
        case CMT_CTRL_SET_POWER:
            d->cfg.power = (rt_uint8_t)a->val;
            ret = cmt_set_power(d, d->cfg.power);        /* 写 TX2 功率字节 */
            LOG_D("[CMT%d] set power level %d, ret=%d", d->ch, (int)d->cfg.power, ret);
            break;
        case CMT_CTRL_APPLY_CFG:
            d->cfg = a->cfg;
            LOG_D("[CMT%d] apply all banks", d->ch);
            /* 整包写全部寄存器（6 个 bank，逐字节回读校验） */
            if (!cmt_apply_all_banks(d)) {
                ret = -RT_ERROR;
            }
            cmt_set_frequency(d, d->cfg.freq_hz);
            cmt_set_power(d, d->cfg.power);
            break;
        case CMT_CTRL_READ_REG:
            a->reg.val = cmt_reg_read(d, a->reg.addr);
            break;
        case CMT_CTRL_WRITE_REG:
            ret = cmt_spi_write(d, a->reg.addr, a->reg.val);
            break;
        case CMT_CTRL_INIT_CHIP:
            ret = cmt_chip_init(d);
            d->chip_ready = (ret == RT_EOK) ? RT_TRUE : RT_FALSE;
            break;
        case CMT_CTRL_GET_STAT:
            rt_memcpy(args, &d->stat, sizeof(cap_stat_t));
            break;
        case CMT_CTRL_RESET:
            d->wr = 0u;
            d->rd = 0u;
            break;
        default:
            ret = -RT_ERROR;
            break;
        }
        rt_mutex_release(spi_mutex);
        break;
    }

    return ret;
}

/* 说明：本工程 rtconfig.h 未使能 RT_USING_DEVICE_OPS，
 * struct rt_device 使用旧式函数指针成员（见 rtdef.h），不设 ops 表。 */

/* ============================================================
 * 解码线程 ×1：取参数快照 -> 读 3 路边沿 -> 纯解码，不碰 SPI
 * ============================================================ */
static void decode_thread_entry(void *parameter)
{
    edge_t  buf[64];
    rt_size_t n;
    struct cmt_decode_param param[CMT_CH_NUM];
    const rt_uint32_t cyc_per_us = SystemCoreClock / 1000000u;

    while (1) {
        for (rt_uint8_t ch = 0u; ch < CMT_CH_NUM; ch++) {
            /* 每轮取一次本路解码参数的一致性快照（传给用户解码逻辑用） */
            cmt2300a_get_decode_param(ch, &param[ch]);

            n = rt_device_read(&cmt_dev[ch].parent, 0, buf, 64u);
            for (rt_size_t i = 0u; i < n; i++) {
                edge_t *e = &buf[i];
                rt_uint32_t width_us;
                rt_uint8_t rising;

                if (g_dout_first_edge[ch]) {
                    /* 重开采集后的首个边沿只做时间/电平基准，丢弃跨窗伪脉宽 */
                    g_last_ts[ch] = e->ts;
                    g_last_lv[ch] = e->level;
                    g_dout_first_edge[ch] = RT_FALSE;
                    continue;
                }
                width_us = (e->ts - g_last_ts[ch]) / cyc_per_us;
                rising = (e->level == 1u && g_last_lv[ch] == 0u);

                /* 参数随边沿一起交给用户：波特率换算 bit、帧头做同步 */
                cmt_on_edge(ch, rising, width_us, &param[ch]);

                g_last_ts[ch] = e->ts;
                g_last_lv[ch] = e->level;
            }
        }
        rt_thread_mdelay(1u);
    }
}

/* ============================================================
 * 配置线程 ×1：阻塞在消息队列，调 device->control
 * 上位机的 RF 配置和解码参数都从这里进
 * ============================================================ */
static void config_thread_entry(void *parameter)
{
    struct cmt_cfg_msg msg;

    while (1) {
        if (rt_mq_recv(cfg_mq, &msg, sizeof(msg), RT_WAITING_FOREVER) == RT_EOK) {
            if (msg.ch < CMT_CH_NUM) {
                rt_device_control(&cmt_dev[msg.ch].parent, msg.cmd, &msg.arg);
            }
        }
    }
}

/* 对外接口：业务层投递配置/解码参数（arg 按值拷贝，栈变量安全） */
rt_err_t cmt2300a_post_config(rt_uint8_t ch, int cmd,
                              const void *arg, rt_size_t size)
{
    struct cmt_cfg_msg msg;

    if (ch >= CMT_CH_NUM) {
        return -RT_EINVAL;
    }

    rt_memset(&msg, 0, sizeof(msg));
    msg.ch  = ch;
    msg.cmd = cmd;
    if (arg != RT_NULL && size > 0u) {
        RT_ASSERT(size <= sizeof(union cmt_arg));
        rt_memcpy(&msg.arg, arg, size);
    }
    return rt_mq_send(cfg_mq, &msg, sizeof(msg));
}

/* ============================================================
 * 默认弱实现
 * ============================================================ */
rt_weak void cmt_on_edge(rt_uint8_t ch, rt_uint8_t rising, rt_uint32_t width_us,
                         const struct cmt_decode_param *param)
{
    /* 用户重写：用 param->baud 算 bit，param->header 做帧同步 */
}

/* ============================================================
 * 总初始化
 * ============================================================ */
int cmt2300a_device_init(void)
{
    static const char *names[CMT_CH_NUM] = {"cmt0", "cmt1", "cmt2"};

    dwt_init();
    if (cap_gpio_exti_init() != RT_EOK) {
        return -RT_ERROR;
    }

    spi_mutex = rt_mutex_create("cmt_spi", RT_IPC_FLAG_PRIO);
    RT_ASSERT(spi_mutex != RT_NULL);
    cfg_mq = rt_mq_create("cmt_cfg", sizeof(struct cmt_cfg_msg), 8, RT_IPC_FLAG_FIFO);
    RT_ASSERT(cfg_mq != RT_NULL);

    for (rt_uint8_t i = 0u; i < CMT_CH_NUM; i++) {
        cmt_dev[i].ch = i;
        cmt_dev[i].cs_pin  = (i == 0u) ? CMT_CH0_CS_PIN  : (i == 1u) ? CMT_CH1_CS_PIN  : CMT_CH2_CS_PIN;
        cmt_dev[i].fcs_pin = (i == 0u) ? CMT_CH0_FCS_PIN : (i == 1u) ? CMT_CH1_FCS_PIN : CMT_CH2_FCS_PIN;
        /* 旧式设备接口：直接挂函数指针（本工程未使能 RT_USING_DEVICE_OPS） */
        cmt_dev[i].parent.type       = RT_Device_Class_Miscellaneous;
        cmt_dev[i].parent.init       = cmt_init;
        cmt_dev[i].parent.open       = cmt_open;
        cmt_dev[i].parent.close      = cmt_close;
        cmt_dev[i].parent.read       = cmt_read;
        cmt_dev[i].parent.write      = RT_NULL;
        cmt_dev[i].parent.control    = cmt_control;
        cmt_dev[i].parent.user_data  = (void *)(rt_uint32_t)i;
        rt_device_register(&cmt_dev[i].parent, names[i], RT_DEVICE_FLAG_RDONLY);
        rt_device_init(&cmt_dev[i].parent);

        /* 上电即完成寄存器配置并进入接收；三路共用 SPI 总线，串行初始化 */
        rt_mutex_take(spi_mutex, RT_WAITING_FOREVER);
        if (cmt_chip_init(&cmt_dev[i]) == RT_EOK) {
            cmt_dev[i].chip_ready = RT_TRUE;
        }
        rt_mutex_release(spi_mutex);
    }

    rt_thread_t dec_tid = rt_thread_create("cmt_dec", decode_thread_entry, RT_NULL,
                                           2048u, 8u, 5u);
    RT_ASSERT(dec_tid != RT_NULL);
    rt_thread_startup(dec_tid);

    rt_thread_t cfg_tid = rt_thread_create("cmt_cfg", config_thread_entry, RT_NULL,
                                           1024u, 20u, 5u);
    RT_ASSERT(cfg_tid != RT_NULL);
    rt_thread_startup(cfg_tid);

    LOG_I("cmt2300a device init done, %d channels, decode/config threads started", CMT_CH_NUM);
    return 0;
}
INIT_APP_EXPORT(cmt2300a_device_init);
