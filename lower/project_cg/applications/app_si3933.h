/*
 * SI3933 DAT 解码线程（应用层）
 *
 * 输入引脚：SI3933_DAT_PIN = GET_PIN(E, 1)
 *
 * 采集架构（TIM6 周期采样中断 + DWT 时间戳 + 环形队列 + 空闲降频）：
 *   PE1 对应 EXTI1，与 cmt2300a 的 CH1_DOUT(PA1 -> EXTI1) 冲突，故不占用
 *   EXTI1，改用 TIM6 周期采样中断；ISR 首条指令读 DWT->CYCCNT 打时间戳，
 *   电平变化即把 (ts, level) 推入环形缓冲，解码线程离线处理。
 *
 * 解码逻辑（极简高电平脉宽判别）：
 *   只检测高电平持续时间：
 *     - 30..80us   -> bit 0
 *     - 85..180us  -> bit 1
 *     - 其余宽度忽略
 *   bit0_max 与 bit1_min 之间仅留 5us 死区：实测帧尾连续发射时 bit1 高电平
 *   会收窄（原 110us 下限导致帧尾最后 2 字节的 bit1 被判成 bit0，出现单向
 *   1->0 误码），放宽 bit1 下限可兼容收窄脉宽；bit0 稳定不会误判为 1。
 *   无论高电平还是低电平持续超过 200us 即视为进入空闲/帧结束，将累积的
 *   bits 组装输出；有效帧至少 5 个 bit，不足则丢弃。
 */
#ifndef __APP_SI3933_H__
#define __APP_SI3933_H__

#include <rtthread.h>
#include <rtdevice.h>

/* ================= 电平与判决阈值 =================
 * 以下宏是「上电默认值」，仍可用 Keil -D 覆盖；运行时可通过
 *   msh   : si3933_dec rule ...
 *   NDJSON: {"cmd":"set_rule",...}
 * 动态修改，无需重新编译烧录。
 */
#ifndef HIGH_LEVEL
#define HIGH_LEVEL          1u      /* 默认空闲电平：高，与 PIN_HIGH 一致 */
#endif
#ifndef LOW_LEVEL
#define LOW_LEVEL           0u
#endif
#ifndef SI3933_BIT0_MIN_US
#define SI3933_BIT0_MIN_US  30u     /* 高电平 30..80us -> bit 0 */
#endif
#ifndef SI3933_BIT0_MAX_US
#define SI3933_BIT0_MAX_US  80u
#endif
#ifndef SI3933_BIT1_MIN_US
#define SI3933_BIT1_MIN_US  85u     /* 高电平 85..180us -> bit 1（下限放宽兼容帧尾收窄） */
#endif
#ifndef SI3933_BIT1_MAX_US
#define SI3933_BIT1_MAX_US  180u
#endif
#ifndef SI3933_IDLE_US
#define SI3933_IDLE_US      200u    /* 高/低电平持续 >200us -> 空闲，帧结束 */
#endif
#ifndef SI3933_MIN_BITS
#define SI3933_MIN_BITS     5u      /* 有效帧最少 bit 数 */
#endif
#ifndef SI3933_MAX_BITS
#define SI3933_MAX_BITS     1024u   /* 单帧最多 bit 数，防异常长脉冲 */
#endif
#ifndef SI3933_DATBUF_SIZE
#define SI3933_DATBUF_SIZE  128u    /* 输出字节缓冲 = MAX_BITS/8 */
#endif

/* 解码参数（运行时可改：采样率/调试开关） */
struct si3933_decode_param
{
    rt_uint32_t sample_us;      /* 活动期 TIM6 采样周期 us，默认 10（100kHz） */
    rt_uint32_t idle_sample_us; /* 空闲期采样周期 us，默认 50；0=禁用降频 */
    rt_uint8_t  debug_edges;    /* 1: 打印每次高电平脉宽与判决 bit */
};

/* bit0/bit1 高电平判决规则（运行时可改，宏仅作默认值） */
struct si3933_rule
{
    rt_uint32_t bit0_min_us;    /* 高电平 bit0_min..bit0_max -> bit 0 */
    rt_uint32_t bit0_max_us;
    rt_uint32_t bit1_min_us;    /* 高电平 bit1_min..bit1_max -> bit 1 */
    rt_uint32_t bit1_max_us;
    rt_uint32_t idle_us;        /* 高/低电平持续 > idle_us -> 空闲、帧结束 */
    rt_uint32_t min_bits;       /* 有效帧最少 bit 数 */
};

/* 解码统计 */
struct si3933_decode_stat
{
    rt_uint32_t frames;         /* 输出的有效帧数 */
    rt_uint32_t bits;           /* 判决出的 bit 总数 */
    rt_uint32_t bytes;          /* 累计输出字节数 */
    rt_uint32_t dropped;        /* bits < MIN_BITS 丢弃的帧数 */
    rt_uint32_t edges;          /* 捕获边沿总数 */
    rt_uint32_t overflow;       /* 环形缓冲溢出次数 */
    rt_uint32_t awake;          /* 空闲->活动提频次数 */
    rt_uint32_t sleep;          /* 活动->空闲降频次数 */
};

#ifdef __cplusplus
extern "C" {
#endif

/* 启动/停止解码线程（幂等） */
rt_err_t si3933_decoder_start(void);
rt_err_t si3933_decoder_stop(void);

/* 读取/设置解码参数与统计 */
void si3933_decoder_get_param(struct si3933_decode_param *out);
void si3933_decoder_set_param(const struct si3933_decode_param *in);
void si3933_decoder_get_stat(struct si3933_decode_stat *out);
void si3933_decoder_reset_stat(void);

/* 复位当前累积的 bit 缓冲 */
void si3933_decoder_reset(void);

/* 判决规则：读取 / 设置（0=成功，-1=参数非法） / 恢复编译期默认值 */
void si3933_decoder_get_rule(struct si3933_rule *out);
int  si3933_decoder_set_rule(const struct si3933_rule *in);
void si3933_decoder_reset_rule(void);

/* 高电平门限自动学习（Otsu 双峰自适应，默认开启）：
 * 独立统计真实高电平脉宽，自动推导 bit0/bit1 门限与 idle，收敛后解码稳定正确。 */
void      si3933_decoder_set_auto_learn(rt_bool_t on);
rt_bool_t si3933_decoder_get_auto_learn(void);
void      si3933_decoder_learn_reset(void);   /* 清空学习直方图/收敛状态 */
void      si3933_decoder_learn_now(void);     /* 立即用已有样本执行一轮学习 */
void      si3933_decoder_get_learn_info(rt_uint32_t *samples, rt_uint32_t *rounds,
                                        rt_bool_t *learned, rt_uint32_t *skips);

/* 用户可重写：一帧数据输出时回调（默认 ulog 打印），data[0]=bitNum, data[1..]=字节 */
rt_weak void si3933_on_frame(const rt_uint8_t *data, rt_size_t len);

/* 自动初始化入口 */
int si3933_decoder_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_SI3933_H__ */
