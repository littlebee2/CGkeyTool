#ifndef __CMT2300A_DEVICE_H__
#define __CMT2300A_DEVICE_H__

/* board.h 已包含 stm32f4xx.h / rtdevice.h / drv_gpio.h（提供 GET_PIN） */
#include <board.h>
#include <rtthread.h>
#include <rtdevice.h>

/* ============================================================
 * 硬件配置：全部使用 RT-Thread PIN 编号（GET_PIN(port,pin)）
 *
 * 重要：本工程 drv_gpio.c 已占用 EXTI0/1/2/3/4 的 IRQHandler，
 * 因此捕获脚改用 rt_pin_attach_irq 回调方式，不直接写 IRQHandler。
 * 捕获脚建议选带 EXTI 的 GPIO；同一 PIN 号不能同时给 SPI 和捕获。
 *
 * 以下默认值来自参考设计，请按实际 PCB 修改。
 * ============================================================ */

/* 捕获脚：DIRECT 模式 DOUT（3 路各自独立 EXTI） */
#ifndef CMT_CH0_DOUT_PIN
#define CMT_CH0_DOUT_PIN    GET_PIN(A, 0)   /* PA0 */
#endif
#ifndef CMT_CH1_DOUT_PIN
#define CMT_CH1_DOUT_PIN    GET_PIN(A, 1)   /* PA1 */
#endif
#ifndef CMT_CH2_DOUT_PIN
#define CMT_CH2_DOUT_PIN    GET_PIN(A, 2)   /* PA2 */
#endif

/* 软件 SPI 总线：三路共用 SCLK/SDA，各自独立 CS/FCS */
#ifndef CMT_SPI_SCLK_PIN
#define CMT_SPI_SCLK_PIN    GET_PIN(A, 11)  /* PA11 */
#endif
#ifndef CMT_SPI_SDA_PIN
#define CMT_SPI_SDA_PIN     GET_PIN(A, 8)   /* PA8  */
#endif
#ifndef CMT_CH0_CS_PIN
#define CMT_CH0_CS_PIN      GET_PIN(C, 9)   /* PC9  */
#endif
#ifndef CMT_CH0_FCS_PIN
#define CMT_CH0_FCS_PIN     GET_PIN(C, 8)   /* PC8  */
#endif
#ifndef CMT_CH1_CS_PIN
#define CMT_CH1_CS_PIN      GET_PIN(D, 1)   /* PD1  */
#endif
#ifndef CMT_CH1_FCS_PIN
#define CMT_CH1_FCS_PIN     GET_PIN(D, 2)   /* PD2  */
#endif
#ifndef CMT_CH2_CS_PIN
#define CMT_CH2_CS_PIN      GET_PIN(D, 3)   /* PD3  */
#endif
#ifndef CMT_CH2_FCS_PIN
#define CMT_CH2_FCS_PIN     GET_PIN(D, 4)   /* PD4  */
#endif

/* 软件 SPI 时序延时：0=空循环（不依赖 BSP），1=rt_hw_us_delay(1) */
#ifndef CMT_BUS_DELAY_US
#define CMT_BUS_DELAY_US    0
#endif
#ifndef CMT_BUS_DELAY_COUNT
#define CMT_BUS_DELAY_COUNT 20u
#endif

/* ============================================================
 * CMT2300A 寄存器定义（摘自 CMOSTEK cmt2300_defs.h，仅列本驱动所需）
 * ============================================================ */
/* Bank 基地址与长度 */
#define CMT2300_CMT_BANK_ADDR        0x00u
#define CMT2300_SYSTEM_BANK_ADDR     0x0Cu
#define CMT2300_FREQUENCY_BANK_ADDR  0x18u
#define CMT2300_DATA_RATE_BANK_ADDR  0x20u
#define CMT2300_BASEBAND_BANK_ADDR   0x38u
#define CMT2300_TX_BANK_ADDR         0x55u

#define CMT2300_CMT_BANK_SIZE        12u
#define CMT2300_SYSTEM_BANK_SIZE     12u
#define CMT2300_FREQUENCY_BANK_SIZE  8u
#define CMT2300_DATA_RATE_BANK_SIZE  24u
#define CMT2300_BASEBAND_BANK_SIZE   29u
#define CMT2300_TX_BANK_SIZE         11u

/* 关键寄存器 */
#define CMT2300_CUS_PKT1             0x38u   /* DATA_MODE[1:0] 在 bit[1:0] */
#define CMT2300_CUS_TX1              0x55u   /* TX_DIN_SOURCE 在 bit1 */
#define CMT2300_CUS_TX2              0x56u   /* 发射功率/PA 相关（RFPDK 生成） */
#define CMT2300_CUS_MODE_CTL         0x60u   /* 写：模式切换命令 */
#define CMT2300_CUS_MODE_STA         0x61u   /* 读：芯片状态 */
#define CMT2300_CUS_FREQ_CHNL        0x63u   /* FH_CHANNEL[7:0] */
#define CMT2300_CUS_FREQ_OFS         0x64u   /* FH_OFFSET[7:0]，每单位约 2.5 kHz */
#define CMT2300_CUS_INT_CLR1         0x6Au
#define CMT2300_CUS_INT_CLR2         0x6Bu
#define CMT2300_CUS_INT_FLAG         0x6Du
#define CMT2300_CUS_RSSI_DBM         0x70u
#define CMT2300_SOFT_RESET           0x7Fu   /* 写 0xFF 软复位 */

/* DATA_MODE 选项 */
#define CMT2300_MASK_DATA_MODE       0x03u
#define CMT2300_DATA_MODE_DIRECT     0x00u
#define CMT2300_DATA_MODE_PACKET     0x02u

/* 模式切换命令（写 MODE_CTL） */
#define CMT2300_GO_STBY              0x02u
#define CMT2300_GO_RFS               0x04u
#define CMT2300_GO_RX                0x08u
#define CMT2300_GO_SLEEP             0x10u
#define CMT2300_GO_TFS               0x20u
#define CMT2300_GO_TX                0x40u

/* 芯片状态（读 MODE_STA 低 4 位） */
#define CMT2300_MASK_CHIP_MODE_STA   0x0Fu
#define CMT2300_STA_SLEEP            0x01u
#define CMT2300_STA_STBY             0x02u
#define CMT2300_STA_RFS              0x03u
#define CMT2300_STA_TFS              0x04u
#define CMT2300_STA_RX               0x05u
#define CMT2300_STA_TX               0x06u

/* MODE_STA 配置位 */
#define CMT2300_MASK_CFG_RETAIN      0x10u
#define CMT2300_MASK_RSTN_IN_EN      0x20u

/* ============================================================
 * 跳频参数：CMT2300A 频点 = 基准频点 + 信道号 × 信道宽度
 * 信道宽度由 FREQ_OFS 决定，每单位约 2.5 kHz（见 AN192）
 * 基准频点是寄存器 bank 表对应的中心频点，请按实际 RFPDK 配置修改。
 * ============================================================ */
#ifndef CMT_BASE_FREQ_HZ
#define CMT_BASE_FREQ_HZ             433920000u
#endif
#ifndef CMT_FREQ_STEP_HZ
#define CMT_FREQ_STEP_HZ             2500u    /* OFS=1 时每信道 2.5 kHz */
#endif
#ifndef CMT_FREQ_OFS_DEFAULT
#define CMT_FREQ_OFS_DEFAULT         1u
#endif

#define CMT_CH_NUM                   3u
#define EDGE_BUF_SIZE                512u
#define EDGE_BUF_MASK                (EDGE_BUF_SIZE - 1u)
#define CMT_HEADER_MAX               8u       /* 帧头最大字节数 */

/* 单个边沿事件（ISR 记录，线程消费） */
typedef struct {
    rt_uint32_t ts;      /* DWT 周期计数值 */
    rt_uint8_t  level;   /* 边沿后电平：1=上升 0=下降 */
} edge_t;

typedef struct {
    rt_uint32_t edges;
    rt_uint32_t overflow;
} cap_stat_t;

/* RF 芯片配置参数（写 CMT2300A 寄存器用） */
struct cmt_config {
    rt_uint32_t freq_hz;   /* 频点 Hz */
    rt_uint32_t baud;      /* RF 速率 bps */
    rt_uint8_t  power;     /* 发射功率档位 0~7 */
};

/* 解码参数（上位机下发，解码线程使用）
 * 注意：baud 是"解码波特率"，用于把脉宽换算成 bit；
 *       与 cmt_config.baud（RF 寄存器速率）是两个概念。 */
struct cmt_decode_param {
    rt_uint32_t baud;                    /* 解码波特率 bps */
    rt_uint8_t  header[CMT_HEADER_MAX];  /* 帧头字节序列 */
    rt_uint8_t  header_len;              /* 帧头长度（字节），0=不用帧头同步 */
    rt_uint8_t  coding;                  /* 编码方式：0=NRZ 1=曼彻斯特 2=PWM */
};

/* 寄存器直接读写参数（READ_REG / WRITE_REG） */
struct cmt_reg_arg {
    rt_uint8_t addr;
    rt_uint8_t val;
};

/* control 命令字 */
#define CMT_CTRL_SET_FREQ          0x01  /* arg.val  : Hz */
#define CMT_CTRL_SET_POWER         0x02  /* arg.val  : 功率档位 */
#define CMT_CTRL_APPLY_CFG         0x03  /* arg.cfg  : struct cmt_config */
#define CMT_CTRL_GET_STAT          0x04  /* 回传 cap_stat_t */
#define CMT_CTRL_RESET             0x05  /* 无参数 */
#define CMT_CTRL_SET_DECODE_PARAM  0x06  /* arg.dec  : 上位机下发的解码参数 */
#define CMT_CTRL_READ_REG          0x07  /* arg.reg  : 按 addr 读，回写 val */
#define CMT_CTRL_WRITE_REG         0x08  /* arg.reg  : 按 addr 写 val */
#define CMT_CTRL_INIT_CHIP         0x09  /* 无参数：软复位+整包配置+进 RX */

/* 消息参数联合体：按值整包拷贝进消息队列，避免栈地址悬空 */
union cmt_arg {
    rt_uint32_t            val;
    struct cmt_config      cfg;
    struct cmt_decode_param dec;
    struct cmt_reg_arg     reg;
};

struct cmt_cfg_msg {
    rt_uint8_t    ch;
    int           cmd;
    union cmt_arg arg;
};

/* 设备对象：parent 必须是第一个成员，便于 rt_device 强转 */
struct cmt2300a_dev {
    struct rt_device   parent;
    rt_uint8_t         ch;                       /* 0/1/2 */

    /* SPSC 边沿缓冲：ISR 写 wr，解码线程读 rd */
    edge_t             buf[EDGE_BUF_SIZE];
    volatile rt_uint16_t wr;
    volatile rt_uint16_t rd;
    cap_stat_t         stat;

    /* RF 配置缓存（配置线程独占） */
    struct cmt_config  cfg;

    /* 本路引脚：DOUT 捕获脚 + 软件 SPI 片选（SCLK/SDA 三路共用） */
    rt_base_t          dout_pin;
    rt_base_t          cs_pin;
    rt_base_t          fcs_pin;

    /* 芯片是否已初始化（软复位+寄存器配置+进RX） */
    rt_bool_t          chip_ready;

    /* 解码参数：配置线程写、解码线程读，双缓冲 + seqlock 保护 */
    volatile rt_uint32_t   dec_seq;              /* 偶=稳定 奇=写入中 */
    struct cmt_decode_param dec_param[2];
    volatile rt_uint8_t    dec_active;           /* 当前有效缓冲 0/1 */
};

extern struct cmt2300a_dev cmt_dev[CMT_CH_NUM];

/* 用户重写：具体位解码 + 帧同步（拿到当前解码参数快照）
 * param: 上位机下发的解码参数（波特率/帧头/编码方式） */
void cmt_on_edge(rt_uint8_t ch, rt_uint8_t rising, rt_uint32_t width_us,
                 const struct cmt_decode_param *param);

/* 业务层投递配置/解码参数（arg 按值拷贝，可传栈上局部结构） */
rt_err_t cmt2300a_post_config(rt_uint8_t ch, int cmd,
                              const void *arg, rt_size_t size);

/* 解码线程侧：取解码参数一致性快照（seqlock 读） */
void cmt2300a_get_decode_param(rt_uint8_t ch, struct cmt_decode_param *out);

/* 寄存器直接读写（内部加总线锁，线程安全） */
rt_err_t cmt2300a_read_reg(rt_uint8_t ch, rt_uint8_t addr, rt_uint8_t *val);
rt_err_t cmt2300a_write_reg(rt_uint8_t ch, rt_uint8_t addr, rt_uint8_t val);

/* 总入口：注册设备 + 建线程（INIT_APP_EXPORT 自动调用） */
int cmt2300a_device_init(void);

#endif /* __CMT2300A_DEVICE_H__ */
