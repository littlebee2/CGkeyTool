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

/* ---------- CMT bank defines ---------- */
#define CMT2300_CMT_BANK_ADDR           0x00
#define CMT2300_CMT_BANK_SIZE           12
#define CMT2300_CUS_CMT1                0x00
#define CMT2300_CUS_CMT2                0x01
#define CMT2300_CUS_CMT3                0x02
#define CMT2300_CUS_CMT4                0x03
#define CMT2300_CUS_CMT5                0x04
#define CMT2300_CUS_CMT6                0x05
#define CMT2300_CUS_CMT7                0x06
#define CMT2300_CUS_CMT8                0x07
#define CMT2300_CUS_CMT9                0x08
#define CMT2300_CUS_CMT10               0x09
#define CMT2300_CUS_CMT11               0x0A
#define CMT2300_CUS_RSSI                0x0B

/* ---------- System bank defines ---------- */
#define CMT2300_SYSTEM_BANK_ADDR        0x0C
#define CMT2300_SYSTEM_BANK_SIZE        12
#define CMT2300_CUS_SYS1                0x0C
#define CMT2300_CUS_SYS2                0x0D
#define CMT2300_CUS_SYS3                0x0E
#define CMT2300_CUS_SYS4                0x0F
#define CMT2300_CUS_SYS5                0x10
#define CMT2300_CUS_SYS6                0x11
#define CMT2300_CUS_SYS7                0x12
#define CMT2300_CUS_SYS8                0x13
#define CMT2300_CUS_SYS9                0x14
#define CMT2300_CUS_SYS10               0x15
#define CMT2300_CUS_SYS11               0x16
#define CMT2300_CUS_SYS12               0x17

/* ---------- Frequency bank defines ---------- */
#define CMT2300_FREQUENCY_BANK_ADDR     0x18
#define CMT2300_FREQUENCY_BANK_SIZE     8
#define CMT2300_CUS_RF1                 0x18
#define CMT2300_CUS_RF2                 0x19
#define CMT2300_CUS_RF3                 0x1A
#define CMT2300_CUS_RF4                 0x1B
#define CMT2300_CUS_RF5                 0x1C
#define CMT2300_CUS_RF6                 0x1D
#define CMT2300_CUS_RF7                 0x1E
#define CMT2300_CUS_RF8                 0x1F

/* ---------- Data rate bank defines ---------- */
#define CMT2300_DATA_RATE_BANK_ADDR     0x20
#define CMT2300_DATA_RATE_BANK_SIZE     24
#define CMT2300_CUS_RF9                 0x20
#define CMT2300_CUS_RF10                0x21
#define CMT2300_CUS_RF11                0x22
#define CMT2300_CUS_RF12                0x23
#define CMT2300_CUS_FSK1                0x24
#define CMT2300_CUS_FSK2                0x25
#define CMT2300_CUS_FSK3                0x26
#define CMT2300_CUS_FSK4                0x27
#define CMT2300_CUS_FSK5                0x28
#define CMT2300_CUS_FSK6                0x29
#define CMT2300_CUS_FSK7                0x2A
#define CMT2300_CUS_CDR1                0x2B
#define CMT2300_CUS_CDR2                0x2C
#define CMT2300_CUS_CDR3                0x2D
#define CMT2300_CUS_CDR4                0x2E
#define CMT2300_CUS_AGC1                0x2F
#define CMT2300_CUS_AGC2                0x30
#define CMT2300_CUS_AGC3                0x31
#define CMT2300_CUS_AGC4                0x32
#define CMT2300_CUS_OOK1                0x33
#define CMT2300_CUS_OOK2                0x34
#define CMT2300_CUS_OOK3                0x35
#define CMT2300_CUS_OOK4                0x36
#define CMT2300_CUS_OOK5                0x37

/* ---------- Baseband bank defines ---------- */
#define CMT2300_BASEBAND_BANK_ADDR      0x38
#define CMT2300_BASEBAND_BANK_SIZE      29
#define CMT2300_CUS_PKT1                0x38
#define CMT2300_CUS_PKT2                0x39
#define CMT2300_CUS_PKT3                0x3A
#define CMT2300_CUS_PKT4                0x3B
#define CMT2300_CUS_PKT5                0x3C
#define CMT2300_CUS_PKT6                0x3D
#define CMT2300_CUS_PKT7                0x3E
#define CMT2300_CUS_PKT8                0x3F
#define CMT2300_CUS_PKT9                0x40
#define CMT2300_CUS_PKT10               0x41
#define CMT2300_CUS_PKT11               0x42
#define CMT2300_CUS_PKT12               0x43
#define CMT2300_CUS_PKT13               0x44
#define CMT2300_CUS_PKT14               0x45
#define CMT2300_CUS_PKT15               0x46
#define CMT2300_CUS_PKT16               0x47
#define CMT2300_CUS_PKT17               0x48
#define CMT2300_CUS_PKT18               0x49
#define CMT2300_CUS_PKT19               0x4A
#define CMT2300_CUS_PKT20               0x4B
#define CMT2300_CUS_PKT21               0x4C
#define CMT2300_CUS_PKT22               0x4D
#define CMT2300_CUS_PKT23               0x4E
#define CMT2300_CUS_PKT24               0x4F
#define CMT2300_CUS_PKT25               0x50
#define CMT2300_CUS_PKT26               0x51
#define CMT2300_CUS_PKT27               0x52
#define CMT2300_CUS_PKT28               0x53
#define CMT2300_CUS_PKT29               0x54

/* ---------- Tx bank defines ---------- */
#define CMT2300_TX_BANK_ADDR            0x55
#define CMT2300_TX_BANK_SIZE            11
#define CMT2300_CUS_TX1                 0x55
#define CMT2300_CUS_TX2                 0x56
#define CMT2300_CUS_TX3                 0x57
#define CMT2300_CUS_TX4                 0x58
#define CMT2300_CUS_TX5                 0x59
#define CMT2300_CUS_TX6                 0x5A
#define CMT2300_CUS_TX7                 0x5B
#define CMT2300_CUS_TX8                 0x5C
#define CMT2300_CUS_TX9                 0x5D
#define CMT2300_CUS_TX10                0x5E
#define CMT2300_CUS_LBD                 0x5F

/* ---------- Control1 bank defines ---------- */
#define CMT2300_CONTROL1_BANK_ADDR      0x60
#define CMT2300_CONTROL1_BANK_SIZE      11
#define CMT2300_CUS_MODE_CTL            0x60
#define CMT2300_CUS_MODE_STA            0x61
#define CMT2300_CUS_EN_CTL              0x62
#define CMT2300_CUS_FREQ_CHNL           0x63
#define CMT2300_CUS_FREQ_OFS            0x64
#define CMT2300_CUS_IO_SEL              0x65
#define CMT2300_CUS_INT1_CTL            0x66
#define CMT2300_CUS_INT2_CTL            0x67
#define CMT2300_CUS_INT_EN              0x68
#define CMT2300_CUS_FIFO_CTL            0x69
#define CMT2300_CUS_INT_CLR1            0x6A

/* ---------- Control2 bank defines ---------- */
#define CMT2300_CONTROL2_BANK_ADDR      0x6B
#define CMT2300_CONTROL2_BANK_SIZE      7
#define CMT2300_CUS_INT_CLR2            0x6B
#define CMT2300_CUS_FIFO_CLR            0x6C
#define CMT2300_CUS_INT_FLAG            0x6D
#define CMT2300_CUS_FIFO_FLAG           0x6E
#define CMT2300_CUS_RSSI_CODE           0x6F
#define CMT2300_CUS_RSSI_DBM            0x70
#define CMT2300_CUS_LBD_RESULT          0x71


/* ********** CMT2300_CUS_CMT2 registers ********** */
#define CMT2300_MASK_PRODUCT_ID         0xFF

/* ********** CMT2300_CUS_CMT5 registers ********** */
#define CMT2300_MASK_LMT_CODE           0xC0

/* ********** CMT2300_CUS_CMT9 registers ********** */
#define CMT2300_MASK_RSSI_OFFSET_SIGN   0x80
#define CMT2300_MASK_DIG_CLKDIV         0x1F

/* ********** CMT2300_CUS_RSSI registers ********** */
#define CMT2300_MASK_RSSI_OFFSET        0xF8
#define CMT2300_MASK_RSSI_SLOPE         0x07

/* ********** CMT2300_CUS_SYS1 registers ********** */
#define CMT2300_MASK_LMT_VTR            0xC0
#define CMT2300_MASK_MIXER_BIAS         0x30
#define CMT2300_MASK_LNA_MODE           0x0C
#define CMT2300_MASK_LNA_BIAS           0x03

/* ********** CMT2300_CUS_SYS2 registers ********** */
#define CMT2300_MASK_LFOSC_RECAL_EN     0x80
#define CMT2300_MASK_LFOSC_CAL1_EN      0x40
#define CMT2300_MASK_LFOSC_CAL2_EN      0x20
#define CMT2300_MASK_RX_TIMER_EN        0x10
#define CMT2300_MASK_SLEEP_TIMER_EN     0x08
#define CMT2300_MASK_TX_DC_EN           0x04
#define CMT2300_MASK_RX_DC_EN           0x02
#define CMT2300_MASK_DC_PAUSE           0x01

/* ********** CMT2300_CUS_SYS3 registers ********** */
#define CMT2300_MASK_SLEEP_BYPASS_EN    0x80
#define CMT2300_MASK_XTAL_STB_TIME      0x70
#define CMT2300_MASK_TX_EXIT_STATE      0x0C
#define CMT2300_MASK_RX_EXIT_STATE      0x03

/* ********** CMT2300_CUS_SYS4 registers ********** */
#define CMT2300_MASK_SLEEP_TIMER_M_7_0  0xFF

/* ********** CMT2300_CUS_SYS5 registers ********** */
#define CMT2300_MASK_SLEEP_TIMER_M_10_8 0x70
#define CMT2300_MASK_SLEEP_TIMER_R      0x0F

/* ********** CMT2300_CUS_SYS6 registers ********** */
#define CMT2300_MASK_RX_TIMER_T1_M_7_0  0xFF

/* ********** CMT2300_CUS_SYS7 registers ********** */
#define CMT2300_MASK_RX_TIMER_T1_M_10_8 0x70
#define CMT2300_MASK_RX_TIMER_T1_R      0x0F

/* ********** CMT2300_CUS_SYS8 registers ********** */
#define CMT2300_MASK_RX_TIMER_T2_M_7_0  0xFF

/* ********** CMT2300_CUS_SYS9 registers ********** */
#define CMT2300_MASK_RX_TIMER_T2_M_10_8 0x70
#define CMT2300_MASK_RX_TIMER_T2_R      0x0F

/* ********** CMT2300_CUS_SYS10 registers ********** */
#define CMT2300_MASK_COL_DET_EN         0x80
#define CMT2300_MASK_COL_OFS_SEL        0x40
#define CMT2300_MASK_RX_AUTO_EXIT_DIS   0x20
#define CMT2300_MASK_DOUT_MUTE          0x10
#define CMT2300_MASK_RX_EXTEND_MODE     0x0F

/* ********** CMT2300_CUS_SYS11 registers ********** */
#define CMT2300_MASK_PJD_TH_SEL         0x80
#define CMT2300_MASK_CCA_INT_SEL        0x60
#define CMT2300_MASK_RSSI_DET_SEL       0x18
#define CMT2300_MASK_RSSI_AVG_MODE      0x07

/* ********** CMT2300_CUS_SYS12 registers ********** */
#define CMT2300_MASK_PJD_WIN_SEL        0xC0
#define CMT2300_MASK_CLKOUT_EN          0x20
#define CMT2300_MASK_CLKOUT_DIV         0x1F

/* ********** CMT2300_CUS_RF1 registers ********** */
#define CMT2300_MASK_FREQ_RX_N          0xFF

/* ********** CMT2300_CUS_RF2 registers ********** */
#define CMT2300_MASK_FREQ_RX_K_7_0      0xFF

/* ********** CMT2300_CUS_RF3 registers ********** */
#define CMT2300_MASK_FREQ_RX_K_15_8     0xFF

/* ********** CMT2300_CUS_RF4 registers ********** */
#define CMT2300_MASK_FREQ_PALDO_SEL     0x80
#define CMT2300_MASK_FREQ_DIVX_CODE     0x70
#define CMT2300_MASK_FREQ_RX_K_19_16    0x0F

/* ********** CMT2300_CUS_RF5 registers ********** */
#define CMT2300_MASK_FREQ_TX_N          0xFF

/* ********** CMT2300_CUS_RF6 registers ********** */
#define CMT2300_MASK_FREQ_TX_K_7_0      0xFF

/* ********** CMT2300_CUS_RF7 registers ********** */
#define CMT2300_MASK_FREQ_TX_K_15_8     0xFF

/* ********** CMT2300_CUS_RF8 registers ********** */
#define CMT2300_MASK_FSK_SWT            0x80
#define CMT2300_MASK_FREQ_VCO_BANK      0x70
#define CMT2300_MASK_FREQ_TX_K_19_16    0x0F

/* ********** CMT2300_CUS_PKT1 registers ********** */
#define CMT2300_MASK_RX_PREAM_SIZE      0xF8
#define CMT2300_MASK_PREAM_LENG_UNIT    0x04
#define CMT2300_MASK_DATA_MODE          0x03
/* CMT2300_MASK_PREAM_LENG_UNIT options */
#define CMT2300_PREAM_LENG_UNIT_8_BITS  0x00
#define CMT2300_PREAM_LENG_UNIT_4_BITS  0x04
/* CMT2300_MASK_DATA_MODE options */
#define CMT2300_DATA_MODE_DIRECT        0x00
#define CMT2300_DATA_MODE_PACKET        0x02

/* ********** CMT2300_CUS_PKT2 registers ********** */
#define CMT2300_MASK_TX_PREAM_SIZE_7_0  0xFF

/* ********** CMT2300_CUS_PKT3 registers ********** */
#define CMT2300_MASK_TX_PREAM_SIZE_15_8 0xFF

/* ********** CMT2300_CUS_PKT4 registers ********** */
#define CMT2300_MASK_PREAM_VALUE        0xFF

/* ********** CMT2300_CUS_PKT5 registers ********** */
#define CMT2300_MASK_SYNC_TOL           0x70
#define CMT2300_MASK_SYNC_SIZE          0x0E
#define CMT2300_MASK_SYNC_MAN_EN        0x01

/* ********** CMT2300_CUS_PKT6 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_7_0     0xFF

/* ********** CMT2300_CUS_PKT7 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_15_8    0xFF

/* ********** CMT2300_CUS_PKT8 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_23_16   0xFF

/* ********** CMT2300_CUS_PKT9 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_31_24   0xFF

/* ********** CMT2300_CUS_PKT10 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_39_32   0xFF

/* ********** CMT2300_CUS_PKT11 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_47_40   0xFF

/* ********** CMT2300_CUS_PKT12 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_55_48   0xFF

/* ********** CMT2300_CUS_PKT13 registers ********** */
#define CMT2300_MASK_SYNC_VALUE_63_56   0xFF

/* ********** CMT2300_CUS_PKT14 registers ********** */
#define CMT2300_MASK_PAYLOAD_LENG_10_8  0x70
#define CMT2300_MASK_AUTO_ACK_EN        0x08
#define CMT2300_MASK_NODE_LENG_POS_SEL  0x04
#define CMT2300_MASK_PAYLOAD_BIT_ORDER  0x02
#define CMT2300_MASK_PKT_TYPE           0x01
/* CMT2300_MASK_NODE_LENG_POS_SEL options */
#define CMT2300_NODE_LENG_FIRST_NODE    0x00
#define CMT2300_NODE_LENG_FIRST_LENGTH  0x04
/* CMT2300_MASK_PAYLOAD_BIT_ORDER options */
#define CMT2300_PAYLOAD_BIT_ORDER_MSB   0x00
#define CMT2300_PAYLOAD_BIT_ORDER_LSB   0x02
/* CMT2300_MASK_PKT_TYPE options */
#define CMT2300_PKT_TYPE_FIXED          0x00
#define CMT2300_PKT_TYPE_VARIABLE       0x01

/* ********** CMT2300_CUS_PKT15 registers ********** */
#define CMT2300_MASK_PAYLOAD_LENG_7_0   0xFF

/* ********** CMT2300_CUS_PKT16 registers ********** */
#define CMT2300_MASK_NODE_FREE_EN       0x20
#define CMT2300_MASK_NODE_ERR_MASK      0x10
#define CMT2300_MASK_NODE_SIZE          0x0C
#define CMT2300_MASK_NODE_DET_MODE      0x03
/* CMT2300_MASK_NODE_DET_MODE options */
#define CMT2300_NODE_DET_NODE           0x00
#define CMT2300_NODE_DET_VALUE          0x01
#define CMT2300_NODE_DET_VALUE_0        0x02
#define CMT2300_NODE_DET_VALUE_0_1      0x03

/* ********** CMT2300_CUS_PKT17 registers ********** */
#define CMT2300_MASK_NODE_VALUE_7_0     0xFF

/* ********** CMT2300_CUS_PKT18 registers ********** */
#define CMT2300_MASK_NODE_VALUE_15_8    0xFF

/* ********** CMT2300_CUS_PKT19 registers ********** */
#define CMT2300_MASK_NODE_VALUE_23_16   0xFF

/* ********** CMT2300_CUS_PKT20 registers ********** */
#define CMT2300_MASK_NODE_VALUE_31_24   0xFF

/* ********** CMT2300_CUS_PKT21 registers ********** */
#define CMT2300_MASK_FEC_TYPE           0x80
#define CMT2300_MASK_FEC_EN             0x40
#define CMT2300_MASK_CRC_BYTE_SWAP      0x20
#define CMT2300_MASK_CRC_BIT_INV        0x10
#define CMT2300_MASK_CRC_RANGE          0x08
#define CMT2300_MASK_CRC_TYPE           0x06
#define CMT2300_MASK_CRC_EN             0x01
/* CMT2300_MASK_CRC_BYTE_SWAP options */
#define CMT2300_CRC_ORDER_HBYTE         0x00
#define CMT2300_CRC_ORDER_LBYTE         0x20
/* CMT2300_MASK_CRC_RANGE options */
#define CMT2300_CRC_RANGE_PAYLOAD       0x00
#define CMT2300_CRC_RANGE_DATA          0x08
/* CMT2300_MASK_CRC_TYPE options */
#define CMT2300_CRC_TYPE_CCITT16        0x00
#define CMT2300_CRC_TYPE_IBM16          0x02
#define CMT2300_CRC_TYPE_ITU16          0x04

/* ********** CMT2300_CUS_PKT22 registers ********** */
#define CMT2300_MASK_CRC_SEED_7_0       0xFF

/* ********** CMT2300_CUS_PKT23 registers ********** */
#define CMT2300_MASK_CRC_SEED_15_8      0xFF

/* ********** CMT2300_CUS_PKT24 registers ********** */
#define CMT2300_MASK_CRC_BIT_ORDER      0x80
#define CMT2300_MASK_WHITEN_SEED_8_8    0x40
#define CMT2300_MASK_WHITEN_SEED_TYPE   0x20
#define CMT2300_MASK_WHITEN_TYPE        0x18
#define CMT2300_MASK_WHITEN_EN          0x04
#define CMT2300_MASK_MANCH_TYPE         0x02
#define CMT2300_MASK_MANCH_EN           0x01
/* CMT2300_MASK_CRC_BIT_ORDER options */
#define CMT2300_CRC_BIT_ORDER_MSB       0x00
#define CMT2300_CRC_BIT_ORDER_LSB       0x80
/* CMT2300_MASK_WHITEN_SEED_TYPE options */
#define CMT2300_WHITEN_SEED_TYPE_1      0x00
#define CMT2300_WHITEN_SEED_TYPE_2      0x20
/* CMT2300_MASK_WHITEN_TYPE options */
#define CMT2300_WHITEN_TYPE_PN9_CCITT   0x00
#define CMT2300_WHITEN_TYPE_PN9_IBM     0x08
#define CMT2300_WHITEN_TYPE_PN7         0x10
/* CMT2300_MASK_MANCH_TYPE options */
#define CMT2300_MANCH_TYPE_ONE_01       0x00
#define CMT2300_MANCH_TYPE_ONE_10       0x02

/* ********** CMT2300_CUS_PKT25 registers ********** */
#define CMT2300_MASK_WHITEN_SEED_7_0    0xFF

/* ********** CMT2300_CUS_PKT26 registers ********** */
#define CMT2300_MASK_TX_PREFIX_TYPE     0x03

/* ********** CMT2300_CUS_PKT27 registers ********** */
#define CMT2300_MASK_TX_PKT_NUM         0xFF

/* ********** CMT2300_CUS_PKT28 registers ********** */
#define CMT2300_MASK_TX_PKT_GAP         0xFF

/* ********** CMT2300_CUS_PKT29 registers ********** */
#define CMT2300_MASK_FIFO_AUTO_RES_EN   0x80
#define CMT2300_MASK_FIFO_TH            0x7F

/* ********** CMT2300_CUS_MODE_CTL registers ********** */
#define CMT2300_MASK_CHIP_MODE_SWT      0xFF
/* CMT2300_MASK_CHIP_MODE_SWT options */
#define CMT2300_GO_EEPROM               0x01
#define CMT2300_GO_STBY                 0x02
#define CMT2300_GO_RFS                  0x04
#define CMT2300_GO_RX                   0x08
#define CMT2300_GO_SLEEP                0x10
#define CMT2300_GO_TFS                  0x20
#define CMT2300_GO_TX                   0x40
#define CMT2300_GO_SWITCH               0x80

/* ********** CMT2300_CUS_MODE_STA registers ********** */
#define CMT2300_MASK_RSTN_IN_EN         0x20
#define CMT2300_MASK_CFG_RETAIN         0x10
#define CMT2300_MASK_CHIP_MODE_STA      0x0F
/* CMT2300_MASK_CHIP_MODE_STA options */
#define CMT2300_STA_IDLE                0x00
#define CMT2300_STA_SLEEP               0x01
#define CMT2300_STA_STBY                0x02
#define CMT2300_STA_RFS                 0x03
#define CMT2300_STA_TFS                 0x04
#define CMT2300_STA_RX                  0x05
#define CMT2300_STA_TX                  0x06
#define CMT2300_STA_EEPROM              0x07
#define CMT2300_STA_UNLOCKED            0x08
#define CMT2300_STA_LOW_VDD             0x08
#define CMT2300_STA_CAL                 0x09

/* ********** CMT2300_CUS_EN_CTL registers ********** */
#define CMT2300_MASK_UNLOCK_STOP_EN     0x20
#define CMT2300_MASK_LBD_STOP_EN        0x10

/* ********** CMT2300_CUS_FREQ_CHNL registers ********** */
#define CMT2300_MASK_FH_CHANNEL         0xFF

/* ********** CMT2300_CUS_FREQ_OFS registers ********** */
#define CMT2300_MASK_FH_OFFSET          0xFF

/* ********** CMT2300_CUS_IO_SEL registers ********** */
#define CMT2300_MASK_GPIO4_SEL          0xC0
#define CMT2300_MASK_GPIO3_SEL          0x30
#define CMT2300_MASK_GPIO2_SEL          0x0C
#define CMT2300_MASK_GPIO1_SEL          0x03
/* CMT2300_MASK_GPIO4_SEL options */
#define CMT2300_GPIO4_SEL_RSTIN         0x00
#define CMT2300_GPIO4_SEL_INT1          0x40
#define CMT2300_GPIO4_SEL_DOUT          0x80
#define CMT2300_GPIO4_SEL_DCLK          0xC0
/* CMT2300_MASK_GPIO3_SEL options */
#define CMT2300_GPIO3_SEL_CLKO          0x00
#define CMT2300_GPIO3_SEL_DOUT          0x10
#define CMT2300_GPIO3_SEL_DIN           0x10
#define CMT2300_GPIO3_SEL_INT2          0x20
#define CMT2300_GPIO3_SEL_DCLK          0x30
/* CMT2300_MASK_GPIO2_SEL options */
#define CMT2300_GPIO2_SEL_INT1          0x00
#define CMT2300_GPIO2_SEL_INT2          0x04
#define CMT2300_GPIO2_SEL_DOUT          0x08
#define CMT2300_GPIO2_SEL_DIN           0x08
#define CMT2300_GPIO2_SEL_DCLK          0x0C
/* CMT2300_MASK_GPIO1_SEL options */
#define CMT2300_GPIO1_SEL_DOUT          0x00
#define CMT2300_GPIO1_SEL_DIN           0x00
#define CMT2300_GPIO1_SEL_INT1          0x01
#define CMT2300_GPIO1_SEL_INT2          0x02
#define CMT2300_GPIO1_SEL_DCLK          0x03

/* ********** CMT2300_CUS_INT1_CTL registers ********** */
#define CMT2300_MASK_RF_SWT1_EN         0x80
#define CMT2300_MASK_RF_SWT2_EN         0x40
#define CMT2300_MASK_INT_POLAR          0x20
#define CMT2300_MASK_INT1_SEL           0x1F
/* CMT2300_MASK_INT_POLAR options */
#define CMT2300_INT_POLAR_SEL_0         0x00
#define CMT2300_INT_POLAR_SEL_1         0x20
/* CMT2300_MASK_INT1_SEL options */
#define CMT2300_INT_SEL_RX_ACTIVE       0x00
#define CMT2300_INT_SEL_TX_ACTIVE       0x01
#define CMT2300_INT_SEL_RSSI_VLD        0x02
#define CMT2300_INT_SEL_PREAM_OK        0x03
#define CMT2300_INT_SEL_SYNC_OK         0x04
#define CMT2300_INT_SEL_NODE_OK         0x05
#define CMT2300_INT_SEL_CRC_OK          0x06
#define CMT2300_INT_SEL_PKT_OK          0x07
#define CMT2300_INT_SEL_SL_TMO          0x08
#define CMT2300_INT_SEL_RX_TMO          0x09
#define CMT2300_INT_SEL_TX_DONE         0x0A
#define CMT2300_INT_SEL_RX_FIFO_NMTY    0x0B
#define CMT2300_INT_SEL_RX_FIFO_TH      0x0C
#define CMT2300_INT_SEL_RX_FIFO_FULL    0x0D
#define CMT2300_INT_SEL_RX_FIFO_WBYTE   0x0E
#define CMT2300_INT_SEL_RX_FIFO_OVF     0x0F
#define CMT2300_INT_SEL_TX_FIFO_NMTY    0x10
#define CMT2300_INT_SEL_TX_FIFO_TH      0x11
#define CMT2300_INT_SEL_TX_FIFO_FULL    0x12
#define CMT2300_INT_SEL_STATE_IS_STBY   0x13
#define CMT2300_INT_SEL_STATE_IS_FS     0x14
#define CMT2300_INT_SEL_STATE_IS_RX     0x15
#define CMT2300_INT_SEL_STATE_IS_TX     0x16
#define CMT2300_INT_SEL_LED             0x17
#define CMT2300_INT_SEL_TRX_ACTIVE      0x18
#define CMT2300_INT_SEL_PKT_DONE        0x19

/* ********** CMT2300_CUS_INT2_CTL registers ********** */
#define CMT2300_MASK_LFOSC_OUT_EN       0x40
#define CMT2300_MASK_TX_DIN_INV         0x20
#define CMT2300_MASK_INT2_SEL           0x1F

/* ********** CMT2300_CUS_INT_EN registers ********** */
#define CMT2300_MASK_SL_TMO_EN          0x80
#define CMT2300_MASK_RX_TMO_EN          0x40
#define CMT2300_MASK_TX_DONE_EN         0x20
#define CMT2300_MASK_PREAM_OK_EN        0x10
#define CMT2300_MASK_SYNC_OK_EN         0x08
#define CMT2300_MASK_NODE_OK_EN         0x04
#define CMT2300_MASK_CRC_OK_EN          0x02
#define CMT2300_MASK_PKT_DONE_EN        0x01

/* ********** CMT2300_CUS_FIFO_CTL registers ********** */
#define CMT2300_MASK_TX_DIN_EN          0x80
#define CMT2300_MASK_TX_DIN_SEL         0x60
#define CMT2300_MASK_FIFO_AUTO_CLR_DIS  0x10
#define CMT2300_MASK_FIFO_TX_RD_EN      0x08
#define CMT2300_MASK_FIFO_RX_TX_SEL     0x04
#define CMT2300_MASK_FIFO_MERGE_EN      0x02
#define CMT2300_MASK_SPI_FIFO_RD_WR_SEL 0x01
/* CMT2300_MASK_TX_DIN_SEL options */
#define CMT2300_TX_DIN_SEL_GPIO1        0x00
#define CMT2300_TX_DIN_SEL_GPIO2        0x20
#define CMT2300_TX_DIN_SEL_GPIO3        0x40

/* ********** CMT2300_CUS_INT_CLR1 registers ********** */
#define CMT2300_MASK_SL_TMO_FLG         0x20
#define CMT2300_MASK_RX_TMO_FLG         0x10
#define CMT2300_MASK_TX_DONE_FLG        0x08
#define CMT2300_MASK_TX_DONE_CLR        0x04
#define CMT2300_MASK_SL_TMO_CLR         0x02
#define CMT2300_MASK_RX_TMO_CLR         0x01

/* ********** CMT2300_CUS_INT_CLR2 registers ********** */
#define CMT2300_MASK_LBD_CLR            0x20
#define CMT2300_MASK_PREAM_OK_CLR       0x10
#define CMT2300_MASK_SYNC_OK_CLR        0x08
#define CMT2300_MASK_NODE_OK_CLR        0x04
#define CMT2300_MASK_CRC_OK_CLR         0x02
#define CMT2300_MASK_PKT_DONE_CLR       0x01

/* ********** CMT2300_CUS_FIFO_CLR registers ********** */
#define CMT2300_MASK_FIFO_RESTORE       0x04
#define CMT2300_MASK_FIFO_CLR_RX        0x02
#define CMT2300_MASK_FIFO_CLR_TX        0x01

/* ********** CMT2300_CUS_INT_FLAG registers ********** */
#define CMT2300_MASK_LBD_FLG            0x80
#define CMT2300_MASK_COL_ERR_FLG        0x40
#define CMT2300_MASK_PKT_ERR_FLG        0x20
#define CMT2300_MASK_PREAM_OK_FLG       0x10
#define CMT2300_MASK_SYNC_OK_FLG        0x08
#define CMT2300_MASK_NODE_OK_FLG        0x04
#define CMT2300_MASK_CRC_OK_FLG         0x02
#define CMT2300_MASK_PKT_OK_FLG         0x01

/* ********** CMT2300_CUS_FIFO_FLAG registers ********** */
#define CMT2300_MASK_RX_FIFO_FULL_FLG   0x40
#define CMT2300_MASK_RX_FIFO_NMTY_FLG   0x20
#define CMT2300_MASK_RX_FIFO_TH_FLG     0x10
#define CMT2300_MASK_RX_FIFO_OVF_FLG    0x08
#define CMT2300_MASK_TX_FIFO_FULL_FLG   0x04
#define CMT2300_MASK_TX_FIFO_NMTY_FLG   0x02
#define CMT2300_MASK_TX_FIFO_TH_FLG     0x01

/* ********** CMT2300_CUS_RSSI_CODE registers ********** */
#define CMT2300_MASK_RSSI_CODE          0xFF

/* ********** CMT2300_CUS_RSSI_DBM registers ********** */
#define CMT2300_MASK_RSSI_DBM           0xFF

/* ********** CMT2300_CUS_LBD_RESULT registers ********** */
#define CMT2300_MASK_LBD_RESULT         0xFF

#define CMT2300A_CUS_PKT17               0x48

/* ********** CMT2300_PARAMS DEFINE ********** */
#define CMT2300A_CMT_BANK_SIZE					12
#define	CMT2300A_SYSTEM_BANK_SIZE				12
#define CMT2300A_FREQUENCY_BANK_SIZE		8
#define CMT2300A_DATA_RATE_BANK_SIZE		24
#define CMT2300A_BASEBAND_BANK_SIZE			29
#define CMT2300A_TX_BANK_SIZE						11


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

    /* DOUT 边沿采集是否开启（扫频时关，判调制时开） */
    rt_bool_t          dout_cap_on;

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

/* ============================================================
 * DOUT 边沿捕获按需开关
 * 扫频阶段只需要 RSSI，不需要码流；而噪声在 DOUT 上产生的虚假边沿
 * 会污染码流统计（甚至伪造出"稳定码流"假阳性）。因此把捕获做成可开关：
 *   - 扫频/找峰阶段：关闭，只采 RSSI；
 *   - 命中候选后    ：打开，采集码流做调制判别。
 * 关闭时只停 EXTI 采集，DOUT 引脚的电平输出不受影响（逻辑分析仪仍可见波形）。
 * ============================================================ */
void cmt2300a_dout_capture_enable(rt_uint8_t ch, rt_bool_t on);
rt_bool_t cmt2300a_dout_capture_is_on(rt_uint8_t ch);

/* 批量写连续寄存器：在一次 mutex 内逐寄存器写 addr..addr+len-1。
 * 注意 CMT2300A 寄存器区不支持地址自增，内部按单寄存器时序逐字节带地址写；
 * 不切 STBY/RX，由调用方决定。 */
rt_err_t cmt2300a_write_burst(rt_uint8_t ch, rt_uint8_t addr,
                              const rt_uint8_t *buf, rt_uint32_t len);

/* 总入口：注册设备 + 建线程（INIT_APP_EXPORT 自动调用） */
int cmt2300a_device_init(void);

#endif /* __CMT2300A_DEVICE_H__ */
