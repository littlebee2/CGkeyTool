/*
 * SI3933 DAT 解码线程实现（TIM6+DWT 时间采集 + 极简高电平脉宽判别）
 *
 * 输入：SI3933_DAT_PIN = GET_PIN(E, 1)（drv_si3933.h 定义）
 *
 * 采集架构（对齐 cmt2300a_device.c，与 EXTI1 共存）：
 *   PE1 -> EXTI1，与 cmt2300a 的 CH1_DOUT(PA1 -> EXTI1) 冲突；STM32F4 同一
 *   EXTI 线只能映射到一个端口。故本线程不占用 EXTI1，改用 TIM6 周期采样中断：
 *     ISR 首条指令读 DWT->CYCCNT 打时间戳（~5.95ns @168MHz），电平变化即把
 *     (ts, level) 推入环形缓冲；解码线程离线按高电平持续时间判决 bit。
 *
 * 解码逻辑（极简高电平脉宽判别，阈值运行时可配）：
 *   只检测高电平持续时间（下降沿时 = 本沿 ts - 上一上升沿 ts）：
 *     - bit0_min..bit0_max (默认 30..80us)   -> bit 0
 *     - bit1_min..bit1_max (默认 85..180us)  -> bit 1
 *     - 其余宽度忽略
 *   无论高电平还是低电平持续超过 idle_us(默认 200us) 即视为进入空闲/帧结束，
 *   将累积的 bits 按 MSB 先组装输出；有效帧至少 min_bits(默认 5) 个 bit，
 *   不足则丢弃。
 *   阈值上电取 app_si3933.h 的宏默认值，运行时可用
 *     msh「si3933_dec rule ...」或 NDJSON「{"cmd":"set_rule",...}」修改，
 *   无需重新编译烧录。
 *
 * 空闲降频（省 CPU）：
 *   空闲时 TIM6 以 idle_sample_us（默认 50us，20kHz）低频采样；一旦 ISR 检测
 *   到边沿立即提频到 sample_us（默认 10us，100kHz）保证帧内分辨率；解码线程
 *   在缓冲读空且长时间无新边沿后切回低频。
 */
#include "app_si3933.h"
#include "drv_si3933.h"
#include "uart1_json.h"

#define LOG_TAG     "si3933.dec"
#define LOG_LVL     LOG_LVL_DBG
#include <ulog.h>

/* 边沿缓冲：环形容量须为 2 的幂 */
#define SI3933_MAX_EDGES    1024u
#define SI3933_RING_MASK    (SI3933_MAX_EDGES - 1u)

struct si3933_edge
{
    rt_uint32_t ts;         /* DWT->CYCCNT 计数（cycles） */
    rt_uint8_t  level;      /* 跳变后的电平 0/1 */
};

static struct si3933_decode_param s_param =
{
    .sample_us      = 10u,  /* 活动期 TIM6 采样周期 10us -> 100kHz */
    .idle_sample_us = 50u,  /* 空闲期采样周期 50us -> 20kHz；0=禁用降频 */
    .debug_edges    = 0u,
};

/* 运行时判决规则：上电取宏默认值，可由 msh「si3933_dec rule」或 NDJSON
 * 「set_rule」修改；解码线程只读，配置侧写时关中断保证整体一致。 */
static struct si3933_rule s_rule =
{
    .bit0_min_us = SI3933_BIT0_MIN_US,
    .bit0_max_us = SI3933_BIT0_MAX_US,
    .bit1_min_us = SI3933_BIT1_MIN_US,
    .bit1_max_us = SI3933_BIT1_MAX_US,
    .idle_us     = SI3933_IDLE_US,
    .min_bits    = SI3933_MIN_BITS,
};

/* ---------------- 自动学习高电平门限 ----------------
 * 独立于 s_rule 统计所有高电平脉宽直方图，用一维 Otsu 求两簇最佳分割阈值，
 * 由各簇均值/标准差推导 bit0/bit1 窗口与 idle，EMA 平滑收敛。
 * 初始门限即使错误，只要收到足够真实脉宽即可自动收敛到正确门限。 */
#define SI3933_LEARN_BIN_US       2u      /* 直方图分辨率 2us */
#define SI3933_LEARN_BINS         256u    /* 覆盖 0..512us */
#define SI3933_LEARN_MIN_US       12u     /* 有效高电平下限 */
#define SI3933_LEARN_MAX_US       (SI3933_LEARN_BINS * SI3933_LEARN_BIN_US)
#define SI3933_LEARN_MIN_SAMPLES  48u     /* 触发学习的最小样本数 */
#define SI3933_LEARN_MIN_SEP_US   24u     /* 两簇中心最小间隔 */
#define SI3933_LEARN_PERIOD       64u     /* 每积累多少高电平脉冲学习一次 */
#define SI3933_LEARN_SIGMA        3u      /* 窗口覆盖 ±3σ */
#define SI3933_LEARN_EMA_Q        4       /* EMA: new=(3*old+cur)/4 */
#define SI3933_LEARN_DEADBAND_US  6u      /* 稳定死区：门限变化小于此值不重写参数 */
#define SI3933_LEARN_STABLE_ROUNDS 4u     /* 连续多少轮落在死区内视为已稳定 */
#define SI3933_LEARN_PERIOD_STABLE 256u   /* 稳定后降低学习评估频率（常规 64） */
/* 判决分界偏向 bit0 一侧：split = m0 + (m1-m0)*35%。
 * 帧尾连续发射时 bit1 高电平脉宽会收窄，若分界取两簇中点(50%)，收窄的 bit1
 * 会落回 bit0 区间被判成 0（实测 33/33 处误码均为帧尾单向 1->0）。分界压低
 * 到 35% 给 bit1 留足向下容差，bit0 稳定不会反判为 1。 */
#define SI3933_LEARN_SPLIT_PCT    35u

static rt_uint16_t s_hist[SI3933_LEARN_BINS];
static rt_uint32_t s_hist_total;
static rt_uint32_t s_learn_pulses;
static rt_uint32_t s_learn_rounds;
static rt_uint32_t s_learn_skips;         /* 连续稳定（未改参数）轮数 */
static rt_bool_t   s_auto_learn = RT_TRUE;
static rt_bool_t   s_learned = RT_FALSE;
static rt_uint32_t s_learn_m0, s_learn_m1, s_learn_s0, s_learn_s1; /* EMA 后的两簇均值/标准差(us) */

/* 无符号绝对差 / 最大值 */
static rt_uint32_t si3933_udiff(rt_uint32_t a, rt_uint32_t b)
{
    return (a > b) ? (a - b) : (b - a);
}
static rt_uint32_t si3933_umax(rt_uint32_t a, rt_uint32_t b)
{
    return (a > b) ? a : b;
}

static struct si3933_decode_stat s_stat;
static rt_thread_t               s_dec_tid = RT_NULL;
static volatile rt_bool_t        s_running = RT_FALSE;

/* 环形缓冲（ISR 写 / 线程读，单生产者单消费者） */
static struct si3933_edge s_ring[SI3933_MAX_EDGES];
static volatile rt_uint16_t s_wr = 0u;
static volatile rt_uint16_t s_rd = 0u;
static rt_uint8_t s_last_level = HIGH_LEVEL;        /* ISR 专用：边沿检测 */

/* 空闲降频状态（ISR 写 / 线程读） */
static volatile rt_uint32_t s_last_edge_tick = 0u;
static volatile rt_bool_t   s_fast_mode = RT_TRUE;

/* 解码状态（线程专用，与 ISR 解耦避免竞态） */
static rt_uint8_t  s_bits[SI3933_MAX_BITS];
static rt_uint16_t s_nbits = 0u;
static rt_uint32_t s_prev_edge_tick = 0u;   /* 线程已处理的上一条边沿 ts(cycles) */
static rt_uint8_t  s_prev_level = HIGH_LEVEL;
static rt_bool_t   s_have_prev = RT_FALSE;

/* ---------------- DWT 周期计数器（幂等） ---------------- */
static void si3933_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    /* 只在首次使能时清零：DWT->CYCCNT 与 cmt2300 共享，运行中清零会打乱对方时间戳 */
    if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk))
    {
        DWT->CYCCNT = 0u;
        DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

rt_inline rt_uint32_t us_to_cyc(rt_uint32_t us)
{
    return us * (SystemCoreClock / 1000000u);
}

/* ---------------- TIM6 周期采样中断（纯寄存器，不依赖 HAL_TIM） ----------------
 * TIM6 挂在 APB1：当 PPRE1 != /1 时定时器时钟 = 2 * PCLK1。
 */
static rt_uint32_t si3933_tim6_clk_hz(void)
{
    rt_uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    rt_uint32_t apb1_div = (ppre1 < 4u) ? 1u : (1u << (ppre1 - 3u));
    rt_uint32_t pclk1 = SystemCoreClock / apb1_div;
    return (ppre1 == 0u) ? pclk1 : (pclk1 * 2u);
}

/* 仅重设溢出周期（PSC 固定、ARR 随采样周期变），供提频/降频运行时调用 */
static void si3933_sample_timer_set_period(rt_uint32_t sample_us)
{
    rt_uint32_t clk = si3933_tim6_clk_hz();
    rt_uint64_t ticks = (rt_uint64_t)clk * sample_us / 1000000u;
    rt_uint32_t psc = (rt_uint32_t)(ticks / 65536u);
    rt_uint32_t arr = (rt_uint32_t)(ticks / (psc + 1u)) - 1u;
    if (arr == 0u) arr = 1u;

    TIM6->PSC  = (rt_uint16_t)psc;
    TIM6->ARR  = (rt_uint16_t)arr;
    TIM6->EGR  = TIM_EGR_UG;
}

static void si3933_sample_timer_init(rt_uint32_t sample_us)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    TIM6->CR1  = 0u;
    TIM6->SR   = 0u;
    si3933_sample_timer_set_period(sample_us);
    TIM6->SR   = 0u;
    TIM6->DIER = TIM_DIER_UIE;
    TIM6->CR1  = TIM_CR1_URS | TIM_CR1_CEN;

    NVIC_SetPriority(TIM6_DAC_IRQn, 4u);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

static void si3933_sample_timer_stop(void)
{
    TIM6->CR1  = 0u;
    TIM6->DIER = 0u;
    NVIC_DisableIRQ(TIM6_DAC_IRQn);
}

/* ISR 入队（极速内联） */
rt_inline void edge_push(rt_uint32_t ts, rt_uint8_t lv)
{
    rt_uint16_t w = s_wr;
    rt_uint16_t n = (rt_uint16_t)((w + 1u) & SI3933_RING_MASK);
    if (n != s_rd)
    {
        s_ring[w & SI3933_RING_MASK].ts    = ts;
        s_ring[w & SI3933_RING_MASK].level = lv;
        s_wr = n;
        s_stat.edges++;
    }
    else
    {
        s_stat.overflow++;
    }
}

/* TIM6 与 DAC 共用向量（F4）；ISR 第一条有效指令读 DWT->CYCCNT 打时间戳。 */
void TIM6_DAC_IRQHandler(void)
{
    rt_interrupt_enter();
    if (TIM6->SR & TIM_SR_UIF)
    {
        TIM6->SR &= ~TIM_SR_UIF;
        {
            rt_uint32_t ts = DWT->CYCCNT;
            rt_uint8_t  lv = SI3933_DAT();
            if (lv != s_last_level)
            {
                s_last_level = lv;
                s_last_edge_tick = ts;
                edge_push(ts, lv);
                /* 空闲低频期间捕获到边沿 -> 立即提频到活动采样率 */
                if (!s_fast_mode)
                {
                    s_fast_mode = RT_TRUE;
                    si3933_sample_timer_set_period(s_param.sample_us);
                    TIM6->SR &= ~TIM_SR_UIF;
                    s_stat.awake++;
                }
            }
        }
    }
    rt_interrupt_leave();
}

/* ---------------- 参数/统计接口 ---------------- */
void si3933_decoder_get_param(struct si3933_decode_param *out)
{
    if (out != RT_NULL) *out = s_param;
}

void si3933_decoder_set_param(const struct si3933_decode_param *in)
{
    if (in == RT_NULL) return;
    if (in->sample_us >= 2u && in->sample_us <= 500u)
        s_param.sample_us = in->sample_us;
    s_param.idle_sample_us = (in->idle_sample_us == 0u) ? 0u :
        ((in->idle_sample_us >= 2u && in->idle_sample_us <= 500u) ? in->idle_sample_us
                                                                  : s_param.idle_sample_us);
    s_param.debug_edges = in->debug_edges ? 1u : 0u;

    /* 关闭降频(idle_sample_us=0)时立即常驻高频，避免首个边沿仍经历一次提频切换 */
    if (s_param.idle_sample_us == 0u) s_fast_mode = RT_TRUE;

    if (s_running)
    {
        si3933_sample_timer_set_period(s_fast_mode ? s_param.sample_us :
                                       (s_param.idle_sample_us ? s_param.idle_sample_us : s_param.sample_us));
        TIM6->SR &= ~TIM_SR_UIF;
    }
}

void si3933_decoder_get_stat(struct si3933_decode_stat *out)
{
    if (out != RT_NULL) *out = s_stat;
}

void si3933_decoder_reset_stat(void)
{
    rt_memset(&s_stat, 0, sizeof(s_stat));
}

void si3933_decoder_reset(void)
{
    s_nbits = 0u;
    s_have_prev = RT_FALSE;
    s_prev_edge_tick = 0u;
}

/* ---------------- 运行时判决规则 ---------------- */
static int si3933_rule_valid(const struct si3933_rule *r)
{
    if (r == RT_NULL) return 0;
    if (r->bit0_min_us < 1u || r->bit0_min_us > r->bit0_max_us) return 0;
    if (r->bit1_min_us < 1u || r->bit1_min_us > r->bit1_max_us) return 0;
    if (r->bit0_max_us >= r->bit1_min_us) return 0;     /* 两个区间不得重叠 */
    if (r->bit0_max_us > 100000u || r->bit1_max_us > 100000u) return 0;
    if (r->idle_us <= r->bit1_max_us) return 0;          /* 空闲阈值须大于 bit1 上限 */
    if (r->idle_us > 100000u) return 0;
    if (r->min_bits < 1u || r->min_bits > SI3933_MAX_BITS) return 0;
    return 1;
}

void si3933_decoder_get_rule(struct si3933_rule *out)
{
    if (out != RT_NULL) *out = s_rule;
}

int si3933_decoder_set_rule(const struct si3933_rule *in)
{
    rt_base_t level;

    if (!si3933_rule_valid(in)) return -1;
    level = rt_hw_interrupt_disable();
    s_rule = *in;
    rt_hw_interrupt_enable(level);
    return 0;
}

void si3933_decoder_reset_rule(void)
{
    struct si3933_rule d =
    {
        .bit0_min_us = SI3933_BIT0_MIN_US,
        .bit0_max_us = SI3933_BIT0_MAX_US,
        .bit1_min_us = SI3933_BIT1_MIN_US,
        .bit1_max_us = SI3933_BIT1_MAX_US,
        .idle_us     = SI3933_IDLE_US,
        .min_bits    = SI3933_MIN_BITS,
    };
    (void)si3933_decoder_set_rule(&d);
}

/* 整数平方根（牛顿迭代，输入 <= 2^32） */
static rt_uint32_t si3933_isqrt(rt_uint32_t x)
{
    rt_uint32_t r = x, t;
    if (x == 0u) return 0u;
    t = r + 1u;
    while (t < r)
    {
        r = t;
        t = (r + x / r) >> 1;
    }
    return r;
}

/* 清空学习状态 */
void si3933_decoder_learn_reset(void)
{
    rt_memset(s_hist, 0, sizeof(s_hist));
    s_hist_total = 0u;
    s_learn_pulses = 0u;
    s_learn_rounds = 0u;
    s_learn_skips = 0u;
    s_learned = RT_FALSE;
    s_learn_m0 = s_learn_m1 = s_learn_s0 = s_learn_s1 = 0u;
}

void si3933_decoder_set_auto_learn(rt_bool_t on)
{
    s_auto_learn = on ? RT_TRUE : RT_FALSE;
    if (!s_auto_learn) si3933_decoder_learn_reset();
}
rt_bool_t si3933_decoder_get_auto_learn(void) { return s_auto_learn; }

void si3933_decoder_get_learn_info(rt_uint32_t *samples, rt_uint32_t *rounds,
                                   rt_bool_t *learned, rt_uint32_t *skips)
{
    if (samples) *samples = s_hist_total;
    if (rounds)  *rounds  = s_learn_rounds;
    if (learned) *learned = s_learned;
    if (skips)   *skips   = s_learn_skips;
}

/* 一维 Otsu 双峰分割 + 两簇统计 -> 推导并平滑应用 s_rule。
 * 调用者：解码线程（非 ISR），可被 learn_now 主动触发。 */
static void si3933_learn_step(rt_bool_t force)
{
    rt_uint32_t w = 0u;
    rt_uint64_t sw = 0u, sww = 0u;              /* 全直方图 计数 / Σi / Σi² */
    rt_uint32_t w0, w1;
    rt_uint64_t sw0, sw1;
    rt_uint32_t i, lo, hi, best_t = 0u;
    rt_uint64_t best_score = 0u, score, num;
    rt_uint32_t denom;
    rt_uint32_t m0, s0, m1, s1, mean, var;
    rt_uint32_t min_w, split;
    struct si3933_rule r;

    if (s_hist_total < SI3933_LEARN_MIN_SAMPLES) return;

    lo = SI3933_LEARN_MIN_US / SI3933_LEARN_BIN_US;
    hi = SI3933_LEARN_BINS - 1u;
    for (i = 0u; i < SI3933_LEARN_BINS; i++)
    {
        rt_uint32_t h = s_hist[i];
        w  += h;
        sw += (rt_uint64_t)h * i;
        sww += (rt_uint64_t)h * i * i;
    }
    if (w == 0u) return;
    min_w = w / 8u;
    if (min_w < 2u) min_w = 2u;

    /* 遍历分割点 t，最大化类间方差 (w0*w1*(mu0-mu1)^2) */
    w0 = 0u; sw0 = 0u;
    for (i = 0u; i < hi; i++)
    {
        w0  += s_hist[i];
        sw0 += (rt_uint64_t)s_hist[i] * i;
        w1  = w - w0;
        sw1 = sw - sw0;
        if (w0 < min_w || w1 < min_w) continue;
        num = (rt_uint64_t)w0 * sw1 - (rt_uint64_t)w1 * sw0;
        num *= num;
        denom = w0 * w1;
        score = num / denom;
        if (score > best_score)
        {
            best_score = score;
            best_t = i;
        }
    }
    if (best_score == 0u) return;

    /* 计算低簇(<=best_t)、高簇(>best_t)的均值与标准差（us） */
    w0 = 0u; sw0 = 0u;
    for (i = 0u; i <= best_t; i++) { w0 += s_hist[i]; sw0 += (rt_uint64_t)s_hist[i] * i; }
    w1 = w - w0; sw1 = sw - sw0;
    if (w0 < min_w || w1 < min_w) return;

    {
        rt_uint64_t sww0 = 0u;
        for (i = 0u; i <= best_t; i++) sww0 += (rt_uint64_t)s_hist[i] * i * i;
        mean = sw0 / w0;
        var  = (rt_uint32_t)(sww0 / w0);
        var  = (var > mean * mean) ? (var - mean * mean) : 0u;
        m0 = (mean * SI3933_LEARN_BIN_US) + SI3933_LEARN_BIN_US / 2u;
        s0 = si3933_isqrt(var) * SI3933_LEARN_BIN_US;
    }
    {
        rt_uint64_t sww1 = 0u;
        for (i = best_t + 1u; i < SI3933_LEARN_BINS; i++) sww1 += (rt_uint64_t)s_hist[i] * i * i;
        mean = sw1 / w1;
        var  = (rt_uint32_t)(sww1 / w1);
        var  = (var > mean * mean) ? (var - mean * mean) : 0u;
        m1 = (mean * SI3933_LEARN_BIN_US) + SI3933_LEARN_BIN_US / 2u;
        s1 = si3933_isqrt(var) * SI3933_LEARN_BIN_US;
    }
    if (m1 <= m0 || (m1 - m0) < SI3933_LEARN_MIN_SEP_US) return;  /* 非双峰，不学 */

    /* EMA 平滑收敛：抑制单次噪声、避免门限来回跳 */
    if (!s_learned)
    {
        s_learn_m0 = m0; s_learn_s0 = s0;
        s_learn_m1 = m1; s_learn_s1 = s1;
    }
    else
    {
        s_learn_m0 = (s_learn_m0 * (SI3933_LEARN_EMA_Q - 1) + m0) / SI3933_LEARN_EMA_Q;
        s_learn_s0 = (s_learn_s0 * (SI3933_LEARN_EMA_Q - 1) + s0) / SI3933_LEARN_EMA_Q;
        s_learn_m1 = (s_learn_m1 * (SI3933_LEARN_EMA_Q - 1) + m1) / SI3933_LEARN_EMA_Q;
        s_learn_s1 = (s_learn_s1 * (SI3933_LEARN_EMA_Q - 1) + s1) / SI3933_LEARN_EMA_Q;
    }
    m0 = s_learn_m0; s0 = s_learn_s0;
    m1 = s_learn_m1; s1 = s_learn_s1;

    /* 两簇均值推导门限：外沿用 ±3σ，分界点偏向 bit0 一侧（35%）并仅留 1us 死区。
     * 帧尾连续发射时 bit1 高电平收窄，分界偏 bit0 可把收窄的 bit1 仍判为 1，
     * 消除实测中「仅帧尾单向 1->0」误码；bit0 稳定，不会反向误判。 */
    si3933_decoder_get_rule(&r);
    {
        struct si3933_rule cur = r;   /* 当前生效门限，用于稳定死区比较 */
        rt_uint32_t max_diff;

        split = m0 + (m1 - m0) * SI3933_LEARN_SPLIT_PCT / 100u;
        r.bit0_min_us = (m0 > SI3933_LEARN_SIGMA * s0 + SI3933_LEARN_MIN_US)
                        ? (m0 - SI3933_LEARN_SIGMA * s0) : SI3933_LEARN_MIN_US;
        r.bit0_max_us = (split > 1u) ? (split - 1u) : 1u;
        r.bit1_min_us = split;
        r.bit1_max_us = m1 + SI3933_LEARN_SIGMA * s1;
        r.idle_us = r.bit1_max_us + (r.bit1_min_us - r.bit0_max_us) + 16u;
        if (r.idle_us > 100000u) r.idle_us = 100000u;

        /* 稳定死区：已收敛且新门限与当前相差不大时，不重写参数、不刷日志，
         * 只衰减直方图以保持对真实漂移的跟踪能力，避免稳定后频繁改动。 */
        max_diff = si3933_udiff(r.bit0_min_us, cur.bit0_min_us);
        max_diff = si3933_umax(max_diff, si3933_udiff(r.bit0_max_us, cur.bit0_max_us));
        max_diff = si3933_umax(max_diff, si3933_udiff(r.bit1_min_us, cur.bit1_min_us));
        max_diff = si3933_umax(max_diff, si3933_udiff(r.bit1_max_us, cur.bit1_max_us));
        max_diff = si3933_umax(max_diff, si3933_udiff(r.idle_us, cur.idle_us));
        if (!force && s_learned && max_diff < SI3933_LEARN_DEADBAND_US)
        {
            s_learn_skips++;
            /* 直方图减半衰减：逐步淡忘早期错误样本，跟踪漂移 */
            for (i = 0u; i < SI3933_LEARN_BINS; i++) s_hist[i] >>= 1;
            s_hist_total >>= 1;
            return;
        }

        if (si3933_decoder_set_rule(&r) == 0)
        {
            s_learned = RT_TRUE;
            s_learn_skips = 0u;
            s_learn_rounds++;
            LOG_I("auto-learn #%d: bit0=%d..%dus bit1=%d..%dus idle>%dus (m0=%d s0=%d m1=%d s1=%d)",
                  (int)s_learn_rounds, (int)r.bit0_min_us, (int)r.bit0_max_us,
                  (int)r.bit1_min_us, (int)r.bit1_max_us, (int)r.idle_us,
                  (int)m0, (int)s0, (int)m1, (int)s1);
        }
    }
    /* 直方图减半衰减：逐步淡忘早期错误样本，跟踪漂移 */
    for (i = 0u; i < SI3933_LEARN_BINS; i++) s_hist[i] >>= 1;
    s_hist_total >>= 1;
}

/* 采集一条高电平脉宽到学习直方图；积累足够脉冲触发一次学习 */
static void si3933_learn_feed(rt_uint32_t dur_us)
{
    rt_uint32_t bin;
    if (!s_auto_learn) return;
    if (dur_us < SI3933_LEARN_MIN_US || dur_us >= SI3933_LEARN_MAX_US) return;
    bin = dur_us / SI3933_LEARN_BIN_US;
    if (s_hist[bin] < 0xFFFFu) s_hist[bin]++;
    s_hist_total++;
    s_learn_pulses++;
    /* 连续多轮落在死区内视为已稳定，降低评估频率；一旦漂移超死区会立即恢复写入 */
    {
        rt_uint32_t period = (s_learn_skips >= SI3933_LEARN_STABLE_ROUNDS)
                             ? SI3933_LEARN_PERIOD_STABLE : SI3933_LEARN_PERIOD;
        if (s_learn_pulses >= period)
        {
            s_learn_pulses = 0u;
            si3933_learn_step(RT_FALSE);
        }
    }
}

void si3933_decoder_learn_now(void)
{
    si3933_learn_step(RT_TRUE);
}

static void si3933_rule_log(void)
{
    LOG_I("rule: bit0=%d..%dus bit1=%d..%dus idle>%dus min_bits=%d",
          (int)s_rule.bit0_min_us, (int)s_rule.bit0_max_us,
          (int)s_rule.bit1_min_us, (int)s_rule.bit1_max_us,
          (int)s_rule.idle_us, (int)s_rule.min_bits);
}

/* ---------------- 帧输出 ---------------- */
/* 用户弱回调：整帧一次性输出。data[0]=bitNum（不输出），data[1..]=MSB 先组装的字节。
 * 同时经 USART1 NDJSON 主动上报上位机：{"ev":"lf","bits":N,"data":"HEX"}，
 * data 为不带空格/前缀的连续十六进制串；console 侧仍保留 ulog 可读打印。 */
rt_weak void si3933_on_frame(const rt_uint8_t *data, rt_size_t len)
{
    char hex[SI3933_DATBUF_SIZE * 3u + 16u];      /* 带空格，供 ulog 可读打印 */
    char hex_json[SI3933_DATBUF_SIZE * 2u + 4u];  /* 连续 HEX，供 JSON 上报 */
    rt_size_t i, pos = 0u, jpos = 0u;

    if (len <= 1u) return;                  /* data[0] 是 bitNum，无数据字节则不输出 */
    for (i = 1u; i < len &&
                (pos + 4u) < sizeof(hex) &&
                (jpos + 3u) < sizeof(hex_json); i++)   /* 跳过 data[0]=bitNum */
    {
        pos  += (rt_size_t)rt_snprintf(hex + pos, sizeof(hex) - pos, "%02X ", data[i]);
        jpos += (rt_size_t)rt_snprintf(hex_json + jpos, sizeof(hex_json) - jpos, "%02X", data[i]);
    }
    if (pos > 0u) hex[pos - 1u] = '\0';     /* 去掉末尾空格 */
    else          hex[0] = '\0';
    hex_json[jpos] = '\0';

    LOG_I("LF report(bits=%d): %s", (int)data[0], hex);
    uart1_json_report_lf((int)data[0], hex_json);
}

/* 把当前累积的 bits 组装输出；不足 MIN_BITS 丢弃 */
static void si3933_frame_emit(void)
{
    rt_uint16_t nbytes;
    rt_uint8_t  out[SI3933_DATBUF_SIZE + 1u];
    rt_uint16_t i;

    if (s_nbits >= s_rule.min_bits)
    {
        nbytes = (rt_uint16_t)((s_nbits + 7u) / 8u);
        if (nbytes > SI3933_DATBUF_SIZE) nbytes = SI3933_DATBUF_SIZE;
        rt_memset(out, 0, sizeof(out));
        out[0] = (rt_uint8_t)s_nbits;
        for (i = 0u; i < s_nbits && (i / 8u) < SI3933_DATBUF_SIZE; i++)
        {
            if (s_bits[i])
                out[1u + (i / 8u)] |= (rt_uint8_t)(1u << (7u - (i % 8u)));
        }
        si3933_on_frame(out, (rt_size_t)nbytes + 1u);
        s_stat.frames++;
        s_stat.bytes += (rt_size_t)nbytes + 1u;
    }
    else
    {
        s_stat.dropped++;
    }
    s_nbits = 0u;
}

/* ---------------- 边沿判决 ----------------
 * 每条边沿的 level 是「跳变后」电平，因此上一段电平 = s_prev_level，
 * 其持续时间 dur_us = 本沿 ts - 上沿 ts。仅当上一段为高电平时判 bit。
 * 无论高/低电平，持续时间 > IDLE_US 即进入空闲、输出之前累积的数据。
 */
static void si3933_edge_process(rt_uint32_t ts_cyc, rt_uint8_t level)
{
    rt_uint32_t dur_us;
    rt_uint8_t  prev_level;

    if (!s_have_prev)
    {
        s_have_prev = RT_TRUE;
        s_prev_edge_tick = ts_cyc;
        s_prev_level = level;
        return;
    }

    dur_us = (rt_uint32_t)((ts_cyc - s_prev_edge_tick) / (SystemCoreClock / 1000000u));
    prev_level = s_prev_level;
    s_prev_edge_tick = ts_cyc;
    s_prev_level = level;

    /* 自动学习：在任何门限判决之前采集真实高电平脉宽（即使当前 idle 偏小
     * 导致误判，也能采集到真实 bit1 脉宽，保证"一开始错、后面一定对"） */
    if (prev_level == HIGH_LEVEL)
        si3933_learn_feed(dur_us);

    /* 高/低电平任一持续 > idle_us -> 空闲，输出之前累积的帧 */
    if (dur_us > s_rule.idle_us)
    {
        if (s_nbits > 0u) si3933_frame_emit();
        return;
    }

    /* 只检测高电平时间 */
    if (prev_level == HIGH_LEVEL)
    {
        rt_int8_t bit = -1;
        if (dur_us >= s_rule.bit0_min_us && dur_us <= s_rule.bit0_max_us)
            bit = 0;
        else if (dur_us >= s_rule.bit1_min_us && dur_us <= s_rule.bit1_max_us)
            bit = 1;

        if (s_param.debug_edges)
            LOG_D("high=%dus -> %s", (int)dur_us,
                  bit < 0 ? "ignore" : (bit ? "1" : "0"));

        if (bit >= 0 && s_nbits < SI3933_MAX_BITS)
        {
            s_bits[s_nbits++] = (rt_uint8_t)bit;
            s_stat.bits++;
        }
    }
}

/* ---------------- 解码线程 ---------------- */
static void si3933_decode_thread_entry(void *parameter)
{
    si3933_dwt_init();
    s_wr = s_rd = 0u;
    s_last_level = SI3933_DAT() ? HIGH_LEVEL : LOW_LEVEL;
    s_prev_level = s_last_level;
    s_have_prev = RT_FALSE;
    s_nbits = 0u;
    s_last_edge_tick = DWT->CYCCNT;
    s_fast_mode = (s_param.idle_sample_us == 0u) ? RT_TRUE : RT_FALSE;
    si3933_sample_timer_init(s_fast_mode ? s_param.sample_us : s_param.idle_sample_us);

    while (s_running)
    {
        /* 1) 从环形缓冲取出边沿，逐条驱动高电平脉宽判决 */
        while (s_running && s_rd != s_wr)
        {
            rt_uint16_t r = s_rd;
            struct si3933_edge e = s_ring[r & SI3933_RING_MASK];
            s_rd = (rt_uint16_t)((r + 1u) & SI3933_RING_MASK);
            si3933_edge_process(e.ts, e.level);
        }

        /* 2) 进入空闲后不再有新边沿时，把最后一帧吐出 */
        if (s_nbits > 0u && s_have_prev &&
            (rt_uint32_t)(DWT->CYCCNT - s_prev_edge_tick) > us_to_cyc(s_rule.idle_us))
        {
            si3933_frame_emit();
        }

        /* 3) 空闲降频：缓冲已空且连续 4ms 无新边沿 -> 切回低频 */
        if (s_rd == s_wr && s_fast_mode && s_param.idle_sample_us > 0u &&
            (rt_uint32_t)(DWT->CYCCNT - s_last_edge_tick) > us_to_cyc(4000u))
        {
            s_fast_mode = RT_FALSE;
            si3933_sample_timer_set_period(s_param.idle_sample_us);
            TIM6->SR &= ~TIM_SR_UIF;
            s_stat.sleep++;
        }

        rt_thread_mdelay(1u);
    }

    si3933_sample_timer_stop();
    LOG_I("decode thread stopped");
}

rt_err_t si3933_decoder_start(void)
{
    if (s_running) return RT_EOK;
    si3933_gpio_init();                 /* 确保 PE1 已设为输入 */
    s_running = RT_TRUE;
    s_dec_tid = rt_thread_create("si3933_dec", si3933_decode_thread_entry, RT_NULL,
                                 4096u, 5u, 5u);
    if (s_dec_tid == RT_NULL)
    {
        s_running = RT_FALSE;
        return -RT_ENOMEM;
    }
    return rt_thread_startup(s_dec_tid);
}

rt_err_t si3933_decoder_stop(void)
{
    s_running = RT_FALSE;
    return RT_EOK;
}

/* ---------------- 调试命令 ---------------- */
static void si3933_dec(int argc, char **argv)
{
    if (argc < 2)
    {
        si3933_rule_log();
        LOG_I("param: sample=%dus idle=%dus debug=%d",
              (int)s_param.sample_us, (int)s_param.idle_sample_us, s_param.debug_edges);
        LOG_I("stat : frames=%d bits=%d bytes=%d dropped=%d edges=%d overflow=%d awake=%d sleep=%d",
              (int)s_stat.frames, (int)s_stat.bits, (int)s_stat.bytes,
              (int)s_stat.dropped, (int)s_stat.edges, (int)s_stat.overflow,
              (int)s_stat.awake, (int)s_stat.sleep);
        LOG_I("learn : auto=%d learned=%d samples=%d rounds=%d skips=%d",
              (int)s_auto_learn, (int)s_learned, (int)s_hist_total, (int)s_learn_rounds,
              (int)s_learn_skips);
        LOG_I("usage: si3933_dec [start|stop|reset|resetstat|debug <0|1>|rate <us>|idle <us>|auto <0|1>|learn [now|reset]|rule ...]");
        return;
    }
    if (rt_strcmp(argv[1], "start") == 0)      { si3933_decoder_start(); }
    else if (rt_strcmp(argv[1], "stop") == 0)  { si3933_decoder_stop(); }
    else if (rt_strcmp(argv[1], "reset") == 0) { si3933_decoder_reset(); LOG_I("decoder reset"); }
    else if (rt_strcmp(argv[1], "resetstat") == 0) { si3933_decoder_reset_stat(); LOG_I("stat reset"); }
    else if (rt_strcmp(argv[1], "auto") == 0 && argc >= 3)
    {
        si3933_decoder_set_auto_learn(atoi(argv[2]) ? RT_TRUE : RT_FALSE);
        LOG_I("auto-learn = %d", (int)s_auto_learn);
    }
    else if (rt_strcmp(argv[1], "learn") == 0)
    {
        if (argc >= 3 && rt_strcmp(argv[2], "reset") == 0)
        {
            si3933_decoder_learn_reset();
            LOG_I("learn reset");
        }
        else
        {
            si3933_decoder_learn_now();
            si3933_rule_log();
        }
    }
    else if (rt_strcmp(argv[1], "debug") == 0 && argc >= 3)
    {
        s_param.debug_edges = (rt_uint8_t)atoi(argv[2]) ? 1u : 0u;
        LOG_I("debug_edges = %d", s_param.debug_edges);
    }
    else if (rt_strcmp(argv[1], "rate") == 0 && argc >= 3)
    {
        rt_uint32_t su = (rt_uint32_t)atoi(argv[2]);
        if (su >= 2u && su <= 500u)
        {
            s_param.sample_us = su;
            if (s_fast_mode) si3933_sample_timer_set_period(s_param.sample_us);
            LOG_I("sample_us = %d", (int)s_param.sample_us);
        }
        else LOG_W("rate range: 2..500 us");
    }
    else if (rt_strcmp(argv[1], "idle") == 0 && argc >= 3)
    {
        rt_uint32_t iu = (rt_uint32_t)atoi(argv[2]);
        if (iu == 0u || (iu >= 2u && iu <= 500u))
        {
            s_param.idle_sample_us = iu;
            if (!s_fast_mode)
            {
                si3933_sample_timer_set_period(iu ? iu : s_param.sample_us);
                TIM6->SR &= ~TIM_SR_UIF;
            }
            LOG_I("idle_sample_us = %d (0=disable)", (int)iu);
        }
        else LOG_W("idle range: 0 or 2..500 us");
    }
    else if (rt_strcmp(argv[1], "rule") == 0)
    {
        struct si3933_rule r;
        int changed = 0;

        si3933_decoder_get_rule(&r);
        if (argc == 2)
        {
            si3933_rule_log();
            LOG_I("  rule <b0min> <b0max> <b1min> <b1max> <idle> [minbits]");
            LOG_I("  rule bit0 <min> <max> | bit1 <min> <max> | idle <us> | minbits <n> | default");
            return;
        }
        if (rt_strcmp(argv[2], "default") == 0)
        {
            si3933_decoder_reset_rule();
            si3933_rule_log();
            return;
        }
        else if (argc >= 7)   /* 全量设置：rule b0min b0max b1min b1max idle [minbits] */
        {
            r.bit0_min_us = (rt_uint32_t)atoi(argv[2]);
            r.bit0_max_us = (rt_uint32_t)atoi(argv[3]);
            r.bit1_min_us = (rt_uint32_t)atoi(argv[4]);
            r.bit1_max_us = (rt_uint32_t)atoi(argv[5]);
            r.idle_us     = (rt_uint32_t)atoi(argv[6]);
            if (argc >= 8) r.min_bits = (rt_uint32_t)atoi(argv[7]);
            changed = 1;
        }
        else if (rt_strcmp(argv[2], "bit0") == 0 && argc >= 5)
        {
            r.bit0_min_us = (rt_uint32_t)atoi(argv[3]);
            r.bit0_max_us = (rt_uint32_t)atoi(argv[4]);
            changed = 1;
        }
        else if (rt_strcmp(argv[2], "bit1") == 0 && argc >= 5)
        {
            r.bit1_min_us = (rt_uint32_t)atoi(argv[3]);
            r.bit1_max_us = (rt_uint32_t)atoi(argv[4]);
            changed = 1;
        }
        else if (rt_strcmp(argv[2], "idle") == 0 && argc >= 4)
        {
            r.idle_us = (rt_uint32_t)atoi(argv[3]);
            changed = 1;
        }
        else if (rt_strcmp(argv[2], "minbits") == 0 && argc >= 4)
        {
            r.min_bits = (rt_uint32_t)atoi(argv[3]);
            changed = 1;
        }
        else
        {
            LOG_W("bad rule args");
            return;
        }

        if (changed)
        {
            if (si3933_decoder_set_rule(&r) != 0)
                LOG_W("invalid rule: need 0<b0min<=b0max<b1min<=b1max<idle<=100000, 1<=minbits<=%d",
                      (int)SI3933_MAX_BITS);
            else
                si3933_rule_log();
        }
    }
    else
    {
        LOG_W("unknown command: %s", argv[1]);
    }
}
MSH_CMD_EXPORT(si3933_dec, SI3933 DAT decoder control);

int si3933_decoder_init(void)
{
    rt_err_t ret = si3933_decoder_start();
    if (ret != RT_EOK)
    {
        LOG_E("start decode thread failed: %d", (int)ret);
        return -1;
    }
    LOG_I("started on PE1 (SI3933_DAT_PIN), TIM6 sample=%dus idle=%dus, rule via 'si3933_dec rule'",
          (int)s_param.sample_us, (int)s_param.idle_sample_us);
    si3933_rule_log();
    return 0;
}
INIT_APP_EXPORT(si3933_decoder_init);
