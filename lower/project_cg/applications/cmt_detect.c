/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_detect.c - 近距离遥控钥匙载波频率与规律编码检测（两阶段）
 *
 * 第一阶段（RSSI 快采识别，不采 DOUT）：
 *   按同载波频段分组逐组写 RFPDK 完整 6-bank -> 短窗快采 RSSI ->
 *   识别出 2 组 RSSI > -45dBm 的候选频率后立即进入第二阶段。
 *
 * 第二阶段（细扫描 + 规律编码判定，只扫一次）：
 *   对这 2 组候选频率，分别按 2.5kHz/步向上扫 FH_CHANNEL 0..16，
 *   每点驻留 2s 采 RSSI + DOUT 边沿脉宽；
 *   若连续 8 次相邻脉宽满足 1x/2x/0.5x（±20% 容差，兼容 NRZ 与曼彻斯特），
 *   即判为「规律编码」，上报结果并退出该组；两组都扫完即结束。
 *
 * 边沿来源：重写 cmt2300a_device.c 的弱符号 cmt_on_edge()，
 *   解码线程每轮把 DOUT 边沿脉宽送进来，本模块只做统计，不直接抢边沿缓冲。
 * DOUT 守望（cmt_watch / det_watch / ev=rf_watch）已删除。
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <finsh.h>
#include <stdlib.h>
#include "cmt2300a_device.h"
#include "cmt_detect.h"
#include "cmt_detect_banks.h"
#include "cmt_baud.h"
#include "cmt_fastscan.h"
#include "uart1_json.h"

/* ============================================================
 * 频段表：每个频段挂 1~2 套完整 RFPDK 6-bank 配置。
 * 315M 挂 ASK+FSK；433.29M / 434.42M 各挂 ASK+FSK 双解调试配；
 * 其余 433 附近频点挂各自 FSK 配置。每频点 frequency bank 基准即
 * 该频点，FREQ_CHNL 只能在其上正向微调，故 lo=base, hi=base+40kHz。
 * 390/868.35/915M 待填 RFPDK 参数后加入。
 * ============================================================ */
static struct cmt_band_cfg g_bands[CMT_DETECT_BAND_NUM] = {
    {
        .name = "315M", .base_hz = 315000000u,
        .lo_hz = 315000000u, .hi_hz = 317000000u,
        .profile_num = 2u,
        .profiles = { &g_bank_315_ask, &g_bank_315_fsk },
    },
    {
        .name = "390M", .base_hz = 390000000u,
        .lo_hz = 390000000u, .hi_hz = 392000000u,
        .profile_num = 0u, .profiles = { RT_NULL, RT_NULL },
    },
    {
        .name = "433.29M", .base_hz = 433290000u,
        .lo_hz = 433290000u, .hi_hz = 433330000u,
        .profile_num = 2u,
        .profiles = { &g_bank_43329_ask, &g_bank_43329_fsk },
    },
    {
        .name = "433.368M", .base_hz = 433368000u,
        .lo_hz = 433368000u, .hi_hz = 433408000u,
        .profile_num = 1u,
        .profiles = { &g_bank_433368_70fsk, RT_NULL },
    },
    {
        .name = "433.388M", .base_hz = 433388000u,
        .lo_hz = 433388000u, .hi_hz = 433428000u,
        .profile_num = 1u,
        .profiles = { &g_bank_433388_fsk, RT_NULL },
    },
    {
        .name = "433.650M", .base_hz = 433650000u,
        .lo_hz = 433650000u, .hi_hz = 433690000u,
        .profile_num = 1u,
        .profiles = { &g_bank_433650_60fsk, RT_NULL },
    },
    {
        .name = "433.66M", .base_hz = 433660000u,
        .lo_hz = 433660000u, .hi_hz = 433700000u,
        .profile_num = 1u,
        .profiles = { &g_bank_43366_70fsk, RT_NULL },
    },
    {
        .name = "433.90M", .base_hz = 433900000u,
        .lo_hz = 433900000u, .hi_hz = 433940000u,
        .profile_num = 1u,
        .profiles = { &g_bank_43390_70fsk, RT_NULL },
    },
    {
        .name = "433.92M", .base_hz = 433920000u,
        .lo_hz = 433920000u, .hi_hz = 433960000u,
        .profile_num = 1u,
        .profiles = { &g_bank_43392_60fsk, RT_NULL },
    },
    {
        .name = "433.93M", .base_hz = 433930000u,
        .lo_hz = 433930000u, .hi_hz = 433970000u,
        .profile_num = 1u,
        .profiles = { &g_bank_43393_ask, RT_NULL },
    },
    {
        .name = "434.160M", .base_hz = 434160000u,
        .lo_hz = 434160000u, .hi_hz = 434200000u,
        .profile_num = 1u,
        .profiles = { &g_bank_434160_60fsk, RT_NULL },
    },
    {
        .name = "434.20M", .base_hz = 434200000u,
        .lo_hz = 434200000u, .hi_hz = 434240000u,
        .profile_num = 1u,
        .profiles = { &g_bank_43420_70fsk, RT_NULL },
    },
    {
        .name = "434.34M", .base_hz = 434340000u,
        .lo_hz = 434340000u, .hi_hz = 434380000u,
        .profile_num = 1u,
        .profiles = { &g_bank_43434_60fsk, RT_NULL },
    },
    {
        .name = "434.42M", .base_hz = 434420000u,
        .lo_hz = 434420000u, .hi_hz = 434460000u,
        .profile_num = 2u,
        .profiles = { &g_bank_43442_ask, &g_bank_434420_60fsk },
    },
    {
        .name = "434.426M", .base_hz = 434426000u,
        .lo_hz = 434426000u, .hi_hz = 434466000u,
        .profile_num = 1u,
        .profiles = { &g_bank_4344260_60fsk, RT_NULL },
    },
    {
        .name = "434.445M", .base_hz = 434445000u,
        .lo_hz = 434445000u, .hi_hz = 434485000u,
        .profile_num = 1u,
        .profiles = { &g_bank_4344450_60fsk, RT_NULL },
    },
    {
        .name = "434.468M", .base_hz = 434468000u,
        .lo_hz = 434468000u, .hi_hz = 434508000u,
        .profile_num = 1u,
        .profiles = { &g_bank_434468_70fsk, RT_NULL },
    },
    {
        .name = "434.500M", .base_hz = 434500000u,
        .lo_hz = 434500000u, .hi_hz = 434540000u,
        .profile_num = 1u,
        .profiles = { &g_bank_434500_70fsk, RT_NULL },
    },
    {
        .name = "868.35M", .base_hz = 868350000u,
        .lo_hz = 868350000u, .hi_hz = 870350000u,
        .profile_num = 0u, .profiles = { RT_NULL, RT_NULL },
    },
    {
        .name = "915M", .base_hz = 915000000u,
        .lo_hz = 915000000u, .hi_hz = 917000000u,
        .profile_num = 0u, .profiles = { RT_NULL, RT_NULL },
    },
};

/* ------------------------------------------------------------------
 * 常见频率细变频锁定参数
 * ------------------------------------------------------------------
 * 只扫 4 组常见频率，每组分配 g_dwell_ms(默认 3000ms) 细变频；
 * 任一点 RSSI > g_rssi_thr(默认 -30dBm) 即锁定该组并切下一组；
 * 凑满 g_target_groups(默认 2) 组即结束；未凑满则排除锁定组继续下一轮。 */
#define DET_RSSI_THR_DEFAULT    CMT_DETECT_LOCK_THR_DEF
#define DET_RSSI_THR_MIN        (-120)
#define DET_RSSI_THR_MAX        (0)
#define DET_DWELL_DEFAULT_MS    CMT_DETECT_GROUP_MS_DEF
#define DET_DWELL_MIN_MS        100u
#define DET_DWELL_MAX_MS        5000u
#define DET_TARGET_DEFAULT      CMT_DETECT_TARGET_DEF
#define DET_TARGET_MAX          CMT_DETECT_TARGET_MAX
#define DET_COMMON_GROUP_NUM    4u
/* 常见频率顺序：433.92M / 433.660M / 434.200M / 315.00M */
static const rt_int32_t g_common_bands[DET_COMMON_GROUP_NUM] = {
    8, 6, 11, 0
};

#define DET_EXACT_SPAN_HZ        100000u /* span<=100kHz 视为精确 RFPDK 频点，定点驻留不跳频 */
#define DET_COARSE_OFS           4u      /* 粗扫步进 = OFS * 2.5kHz = 10kHz */
#define DET_FINE_OFS             1u      /* 精扫步进 = 2.5kHz */
#define DET_COARSE_WAIT_MS       6u      /* 跳频点驻留采样窗口(ms) */
#define DET_FINE_WAIT_MS         6u
#define DET_SAMPLE_CNT           200u    /* RSSI 统计数组上限：驻留窗内等间隔抽取的点数 */
#define DET_REFINE_STEPS         16u     /* 细扫点数：FH_CHANNEL 0..16 => 0..40kHz(2.5kHz/步) */
#define DET_RSSI_VALID_MIN_DBM  (-120)  /* AN144: 校准后 RSSI 有效下限 */
#define DET_RSSI_VALID_MAX_DBM  (20)    /* AN144: 校准后 RSSI 有效上限 */
#define DET_RSSI_SPAN_MAX_DBM   (100)   /* 分位起伏硬上限 */
#define DET_RSSI_MIN_SAMPLES    (5u)
#define DET_SPAN_TRIM_PCT       (10u)   /* 起伏统计剔除首尾各 10% 离群样本 */
#define DET_BAUD_MIN_US          10u     /* 滤掉毛刺脉宽 */
#define DET_BAUD_MAX_US          20000u  /* 滤掉帧间隔 */

/* 稳定性判据（第一阶段 RSSI 快采） */
#define DET_HIT_STREAK_MIN      3u      /* 连续超门限采样次数下限 */
#define DET_SNR_MIN_DBM         8       /* 峰值高出本频段底噪的最小幅度(dB) */
#define DET_NOISE_MIN_SAMPLES   5u      /* 估计底噪所需的最少「低于门限」样本数 */
#define DET_DEDUP_HZ            2500u   /* 同频判定容差(Hz) */

/* 同载波频段分组：433.x 基准点相距 6~40kHz，小于接收中频带宽；
 * 相距 <=45kHz 的频段划为一组，组内各用自己的 bank 快采，只取最强者，
 * 避免 433.650M / 434.160M 用错 bank 抢走 433.66M / 434.20M 的载波。 */
#define DET_BAND_MERGE_HZ       45000u
#define DET_GROUP_MAX           8u

/* 第一阶段快采窗口参数 */
#define DET_SCAN_WIN_MS         15u     /* 单批驻留(ms)，命中即提前返回 */
#define DET_SCAN_MAX_MS         45u     /* 单频点累计驻留上限(ms) */
#define DET_FAST_SAMPLES        64u     /* 快采底噪中位数样本上限 */
#define DET_RSSI_SETTLE_MS      4u      /* 换频后等 AGC/AFC 稳定 */
#define DET_FH_STEP_HZ          2500u   /* FH_CHANNEL 一步 = 2.5kHz */

/* ------------------------------------------------------------------
 * 规律编码判据（第二阶段）
 * ------------------------------------------------------------------
 * 按原始边沿顺序逐对比较相邻脉宽：
 *   当前是前一个的 1x(NRZ 等宽)、2x 或 0.5x（曼彻斯特 T/2 与 T 交替，
 *   ±DET_MANCH_TOL_PCT 容差）即算满足一次；
 *   连续满足 DET_LOCK_PAIRS(8) 次即判为规律编码，退出当前候选组。
 * 长按突发的段间静默（> gap_thr）跳过不参与配对、也不打断连续计数，
 * 使 2s 窗内多个短突发也能累加满足 8 次。 */
#define DET_MANCH_TOL_PCT        20u
#define DET_BURST_GAP_FACTOR     4u
#define DET_BURST_GAP_MIN_US     600u
#define DET_BURST_GAP_MAX_US     100000u
#define DET_LOCK_PAIRS           8u
#define DET_STREAM_MAX           4096u   /* 2s 窗累计边沿上限，周期 drain 防溢出 */

#define DET_EDGE_MAX             256u
#define DET_EDGE_MASK            (DET_EDGE_MAX - 1u)

struct det_edge {
    rt_uint32_t width_us;
    rt_uint8_t  rising;
};

/* 单个频点的快采结果（第一阶段用，只回答「有没有载波」） */
struct det_probe {
    rt_int32_t  peak;        /* 峰值 RSSI (dBm)，无有效读数时 -128 */
    rt_int32_t  peak_run;    /* 「连续超门限段内」的峰值：排除孤立噪声尖峰 */
    rt_int32_t  noise;       /* 底噪中位数 (dBm)，样本不足时 = peak */
    rt_int32_t  snr;         /* peak_run - noise (dB)，无法估计时 0 */
    rt_uint32_t streak;      /* 最长连续超门限采样次数 */
    rt_uint16_t n_below;     /* 低于门限的样本数（用于判断底噪是否可估） */
};

struct det_win {
    rt_uint32_t settle_ms;   /* 换频后丢弃残留读数的静默时间 */
    rt_uint32_t win_ms;      /* 单批采样时长 */
    rt_uint32_t max_ms;      /* 累计采样上限 */
};
static const struct det_win DET_WIN_NORMAL = { DET_RSSI_SETTLE_MS, DET_SCAN_WIN_MS, DET_SCAN_MAX_MS };
static const struct det_win DET_WIN_COARSE = { 2u, DET_COARSE_WAIT_MS, DET_COARSE_WAIT_MS };

/* cmt_on_edge 回调推入的边沿缓冲（解码线程写、检测线程读，SPSC） */
static struct det_edge      g_det_edges[CMT_CH_NUM][DET_EDGE_MAX];
static volatile rt_uint16_t g_det_wr[CMT_CH_NUM];
static volatile rt_uint16_t g_det_rd[CMT_CH_NUM];

/* 2s 细扫窗内周期 drain 出的脉宽序列（静态，避免占线程栈） */
static rt_uint32_t          g_stream_widths[DET_STREAM_MAX];
static rt_uint32_t          g_stream_sorted[DET_STREAM_MAX];

static rt_sem_t           g_start_sem;
static volatile rt_bool_t g_busy = RT_FALSE;
static volatile rt_bool_t g_report_none = RT_TRUE;
static volatile rt_int32_t g_rssi_thr = DET_RSSI_THR_DEFAULT;
static volatile rt_uint32_t g_dwell_ms = DET_DWELL_DEFAULT_MS;
static volatile rt_int32_t g_target_groups = DET_TARGET_DEFAULT;
/* 最近一次手动配置到通道的频点（供独立波特率识别上报使用） */
static volatile rt_uint32_t g_applied_freq = 0u;
static volatile rt_int32_t  g_applied_band = -1;
static volatile rt_uint16_t g_applied_chnl = 0u;
static rt_int32_t         g_ch = 0;
static rt_int32_t         g_band_req = -1;
static rt_int32_t         g_rounds = 1;
static rt_int32_t         g_mode = 0;      /* 0=常见频率细变频锁定 1=手动选中频点细分 */
static rt_int32_t         g_profile = -1;
static rt_int32_t         g_loop = 0;      /* 1=不限轮数持续轮询直到 cmt_detect_stop() */
static volatile rt_bool_t g_stop = RT_FALSE;

/* 同频去重表：第二阶段结果按 2.5kHz 容差去重 */
#define DET_HIST_MAX 16u
static struct {
    rt_uint32_t freq;
    rt_int32_t  rssi;
    rt_bool_t   used;
} g_hist[DET_HIST_MAX];
static rt_uint32_t g_hist_next = 0u;

/* 宽频段粗扫记住上次峰值 FH 通道，下一轮先复核 */
static rt_uint16_t g_band_hint[CMT_DETECT_BAND_NUM];

static void det_edge_clear(rt_int32_t ch)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return;
    g_det_rd[ch] = g_det_wr[ch];
}

static void det_edge_clear_all(void)
{
    rt_uint8_t c;
    for (c = 0u; c < CMT_CH_NUM; c++) det_edge_clear((rt_int32_t)c);
}

static rt_uint16_t det_edge_count(rt_int32_t ch)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return 0u;
    return (rt_uint16_t)((g_det_wr[ch] - g_det_rd[ch]) & DET_EDGE_MASK);
}

/* 强实现 cmt2300a_device.c 的弱符号：按通道记录 DOUT 相邻边沿脉宽 */
void cmt_on_edge(rt_uint8_t ch, rt_uint8_t rising, rt_uint32_t width_us,
                 const struct cmt_decode_param *param)
{
    rt_uint16_t w, n;

    (void)param;
    if (ch >= CMT_CH_NUM) return;
    /* 独立波特率识别的只读钩子：未开启时立即返回，不影响现有扫描 */
    cmt_baud_on_edge(ch, width_us);
    w = g_det_wr[ch];
    n = (w + 1u) & DET_EDGE_MASK;

    if (n != g_det_rd[ch]) {
        g_det_edges[ch][w].width_us = width_us;
        g_det_edges[ch][w].rising   = rising;
        g_det_wr[ch] = n;
    }
}

/* 从环形边沿缓冲 drain 到静态脉宽数组（返回本次累计总数） */
static rt_uint16_t det_edge_drain(rt_int32_t ch, rt_uint16_t *total)
{
    rt_uint16_t n = *total;
    while (det_edge_count(ch) > 0u && n < DET_STREAM_MAX) {
        g_stream_widths[n++] = g_det_edges[ch][g_det_rd[ch]].width_us;
        g_det_rd[ch] = (rt_uint16_t)((g_det_rd[ch] + 1u) & DET_EDGE_MASK);
    }
    *total = n;
    return n;
}

/* 读瞬时 RSSI(dBm) = CUS_RSSI_DBM - 128 */
static rt_err_t det_read_rssi(rt_int32_t ch, int *dbm)
{
    rt_uint8_t v = 0u;
    rt_err_t ret = cmt2300a_read_reg((rt_uint8_t)ch, CMT2300_CUS_RSSI_DBM, &v);
    int d;

    if (ret != RT_EOK) return ret;
    d = (int)v - 128;
    if (d < DET_RSSI_VALID_MIN_DBM || d > DET_RSSI_VALID_MAX_DBM) return -RT_ERROR;
    if (dbm) *dbm = d;
    return RT_EOK;
}

/* 等待芯片状态机进入 expect（超时返回 RT_FALSE）。
 * 前若干次紧轮询不睡眠：CMT2300A 的 STBY/RX 切换通常 <1ms，
 * 若每次都 mdelay(1) 会让每个频点凭空多出 1~2ms 的「不采 RSSI」空窗，
 * 短突发恰好落进空窗就漏检。 */
static rt_bool_t det_wait_status(rt_int32_t ch, rt_uint8_t expect, rt_uint32_t timeout_ms)
{
    rt_uint32_t t;
    for (t = 0u; t < timeout_ms; t++) {
        rt_uint8_t sta = 0;
        if (cmt2300a_read_reg((rt_uint8_t)ch, CMT2300_CUS_MODE_STA, &sta) == RT_EOK &&
            (sta & CMT2300_MASK_CHIP_MODE_STA) == expect) {
            return RT_TRUE;
        }
        if (t < 8u) continue;
        rt_thread_mdelay(1u);
    }
    return RT_FALSE;
}

static void det_go_stby(rt_int32_t ch)
{
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_MODE_CTL, CMT2300_GO_STBY);
    det_wait_status(ch, CMT2300_STA_STBY, 20u);
}

static void det_go_rx(rt_int32_t ch)
{
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_MODE_CTL, CMT2300_GO_RX);
    det_wait_status(ch, CMT2300_STA_RX, 20u);
}

static void cmt_clear_irq_reg(rt_int32_t ch)
{
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_INT_CLR1, 0xFFu);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_INT_CLR2, 0xFFu);
}

/* 每通道最近一次写入的 6-bank 内容缓存（差分写） */
static rt_uint8_t g_bank_cache[CMT_CH_NUM][CMT_BANK_SET_TOTAL];
static rt_bool_t  g_bank_cache_valid[CMT_CH_NUM];

/* 整组写 6 个 bank + 设频点 + 进 RX（AN197 流程：STBY -> 配置 -> GO_RX）
 * RFPDK 的 6 个 bank 在 V1_BANK 连续地址 0x00..0x5F，
 * 逐寄存器带地址写（CMT2300A 寄存器区不支持地址自增）。 */
static rt_err_t det_apply_bank(rt_int32_t ch, const struct cmt_bank_set *bs,
                               rt_uint8_t ofs, rt_uint16_t channel)
{
    rt_uint8_t blob[CMT_BANK_SET_TOTAL];
    rt_uint32_t off = 0u;
    rt_uint8_t i;

    if (ch < 0 || ch >= (int)CMT_CH_NUM || bs == RT_NULL) return -RT_EINVAL;

    for (i = 0u; i < CMT_BANK_SET_CMT_SIZE; i++) blob[off++] = bs->cmt[i];
    for (i = 0u; i < CMT_BANK_SET_SYS_SIZE; i++) blob[off++] = bs->sys[i];
    for (i = 0u; i < CMT_BANK_SET_FREQ_SIZE; i++) blob[off++] = bs->freq[i];
    for (i = 0u; i < CMT_BANK_SET_RATE_SIZE; i++) blob[off++] = bs->rate[i];
    for (i = 0u; i < CMT_BANK_SET_BB_SIZE; i++) blob[off++] = bs->bb[i];
    for (i = 0u; i < CMT_BANK_SET_TX_SIZE; i++) blob[off++] = bs->tx[i];

    if ((rt_uint32_t)CMT2300_CMT_BANK_ADDR + off > 0x60u) return -RT_ERROR;

    det_go_stby(ch);

    if (!g_bank_cache_valid[ch] ||
        rt_memcmp(g_bank_cache[ch], blob, off) != 0) {
        if (cmt2300a_write_burst((rt_uint8_t)ch, CMT2300_CMT_BANK_ADDR,
                                 blob, off) != RT_EOK) {
            return -RT_ERROR;
        }
        rt_memcpy(g_bank_cache[ch], blob, off);
        g_bank_cache_valid[ch] = RT_TRUE;
    }

    /* 写完整组 sys bank 后再清 CUS_SYS11 bit4:3 RSSI_DET_SEL=0：连续检测 */
    {
        rt_uint8_t sys11 = bs->sys[0x16u - CMT2300_SYSTEM_BANK_ADDR];
        sys11 &= (rt_uint8_t)~CMT2300_MASK_RSSI_DET_SEL;
        cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_SYS11, sys11);
    }

    /* 保持 DIRECT 模式（DATA_MODE=00）以便 DOUT 输出解调码流 */
    {
        rt_uint8_t pkt1 = bs->bb[0];   /* CUS_PKT1 = 0x38 = bb[0] */
        pkt1 &= (rt_uint8_t)~CMT2300_MASK_DATA_MODE;
        cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_PKT1, pkt1);
    }

    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_OFS, ofs);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_CHNL, (rt_uint8_t)channel);
    cmt_clear_irq_reg(ch);
    det_go_rx(ch);
    rt_thread_mdelay(3u);
    return RT_EOK;
}

/* 同 bank 内轻量切频：只改 FH_CHANNEL，不重写 bank、不清中断、不固定延时 3ms。
 * AN197 要求 FH_OFS/FH_CHNL 在 STBY 下设置，故保留 STBY -> GO_RX；
 * 换频空窗由原 ~5~10ms 压到 ~1~2ms，避免短突发落在空窗里被漏掉。
 * 仅用于已由 det_apply_bank 完整初始化过的同一套 bank 内步进。 */
static void det_tune_freq(rt_int32_t ch, rt_uint8_t ofs, rt_uint16_t channel)
{
    det_go_stby(ch);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_OFS, ofs);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_CHNL, (rt_uint8_t)channel);
    det_go_rx(ch);
}

/* 冒泡排序（统计用） */
static void sort_u32(rt_uint32_t *a, rt_uint16_t n)
{
    rt_uint16_t i, j;
    for (i = 0u; i < n; i++) {
        for (j = (rt_uint16_t)(i + 1u); j < n; j++) {
            if (a[i] > a[j]) {
                rt_uint32_t t = a[i];
                a[i] = a[j];
                a[j] = t;
            }
        }
    }
}

/* 第一阶段快采：分批累计采 RSSI，产出「峰值 / 底噪 / 连续命中次数」 */
static void det_fast_probe(rt_int32_t ch, rt_uint32_t win_ms, rt_uint32_t max_ms,
                           struct det_probe *p)
{
    rt_uint32_t below[DET_FAST_SAMPLES];
    rt_uint16_t n_below = 0u;
    rt_uint32_t t = 0u, streak = 0u;
    int peak = -128;

    rt_memset(p, 0, sizeof *p);
    p->peak     = -128;
    p->peak_run = -128;
    p->noise    = -128;

    while (t < max_ms) {
        rt_uint32_t i;
        for (i = 0u; i < win_ms && t < max_ms; i++, t++) {
            int v = -128;
            if (det_read_rssi(ch, &v) == RT_EOK) {
                if (v > peak) peak = v;
                if (v >= g_rssi_thr) {
                    streak++;
                    if (streak > p->streak) p->streak = streak;
                    if (streak >= 2u && v > p->peak_run) p->peak_run = v;
                } else {
                    streak = 0u;
                    if (n_below < DET_FAST_SAMPLES)
                        below[n_below++] = (rt_uint32_t)(v + 128);
                }
            }
            rt_thread_mdelay(1u);
        }
        if (p->peak_run >= g_rssi_thr && p->streak >= DET_HIT_STREAK_MIN) break;
    }

    p->peak    = peak;
    p->n_below = n_below;
    if (n_below >= DET_NOISE_MIN_SAMPLES) {
        sort_u32(below, n_below);
        p->noise = (rt_int32_t)below[n_below / 2u] - 128;
        /* 无连续超门限段时 peak_run 仍是哨兵 -128，不能拿它算 SNR，
         * 否则显示 -29 这类误导性负数；此时用「峰值 - 底噪」表示相对余量 */
        p->snr   = (p->peak_run > -127) ? (p->peak_run - p->noise)
                                        : (peak - p->noise);
    } else {
        p->noise = peak;
        p->snr   = 0;
    }
}

/* 在给定 OFS 下把频率设到 base + channel * OFS * 2.5kHz 并快采 RSSI */
static void det_probe_chnl(rt_int32_t ch, rt_uint8_t ofs, rt_uint16_t channel,
                           const struct det_win *w, struct det_probe *p)
{
    det_go_stby(ch);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_OFS, ofs);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_CHNL, (rt_uint8_t)channel);
    cmt_clear_irq_reg(ch);
    det_go_rx(ch);
    rt_thread_mdelay(w->settle_ms);

    det_fast_probe(ch, w->win_ms, w->max_ms, p);
}

/* 第一阶段命中判据：连续稳定段峰值 >= 门限 + 连续越限 >=3 次 + 底噪余量 >=8dB */
static rt_bool_t det_probe_hit(const struct det_probe *p)
{
    if (p->peak_run < g_rssi_thr) return RT_FALSE;
    if (p->streak < DET_HIT_STREAK_MIN) return RT_FALSE;
    if (p->n_below >= DET_NOISE_MIN_SAMPLES && p->snr < DET_SNR_MIN_DBM) return RT_FALSE;
    return RT_TRUE;
}

static rt_bool_t det_probe_better(const struct det_probe *a, const struct det_probe *b)
{
    if (a->peak_run != b->peak_run) return a->peak_run > b->peak_run;
    if (a->snr != b->snr) return a->snr > b->snr;
    return a->peak > b->peak;
}

/* ---------------- 规律编码判据 ---------------- */

static rt_uint32_t det_rel_diff_pct(rt_uint32_t a, rt_uint32_t b)
{
    rt_uint32_t hi, lo;
    if (a >= b) { hi = a; lo = b; }
    else        { hi = b; lo = a; }
    if (lo == 0u) return 100000u;
    return (rt_uint32_t)(((rt_uint64_t)(hi - lo) * 100u) / lo);
}

/* 相邻两个脉宽是否满足 1x(NRZ) / 2x、0.5x(曼彻斯特 T/2 与 T 交替)，±20% */
static rt_bool_t det_pair_ok(rt_uint32_t prev, rt_uint32_t cur)
{
    rt_uint32_t e = det_rel_diff_pct(cur, prev);
    rt_uint32_t e2 = det_rel_diff_pct(cur, prev * 2u);
    rt_uint32_t eh = det_rel_diff_pct(cur * 2u, prev);
    if (e2 < e) e = e2;
    if (eh < e) e = eh;
    return (e <= DET_MANCH_TOL_PCT) ? RT_TRUE : RT_FALSE;
}

/* 分析已采集脉宽，填充 edges/jitter_pct/width_us/baud/max_run。
 * 连续 DET_LOCK_PAIRS 次满足 det_pair_ok 即认为存在「规律编码」。 */
static void det_analyze_widths(const rt_uint32_t *src, rt_uint16_t n_src,
                               struct cmt_detect_result *r)
{
    rt_uint32_t *w = g_stream_widths;
    rt_uint32_t *sorted = g_stream_sorted;
    rt_uint16_t n = 0u, i, kept = 0u;
    rt_uint32_t typ, gap_thr;
    rt_uint32_t run = 0u, max_run = 0u, bad = 0u, pairs = 0u, med;

    r->baud = 0u;
    r->width_us = 0u;
    r->jitter_pct = 100u;
    r->edges = 0u;
    r->max_run = 0u;
    if (n_src == 0u) return;

    for (i = 0u; i < n_src; i++) {
        if (src[i] >= DET_BAUD_MIN_US && src[i] <= DET_BAUD_MAX_US)
            w[n++] = src[i];
    }
    r->edges = n;
    if (n < 2u) return;

    /* 25% 分位作为典型码元宽度，不受少数大间隔影响 */
    for (i = 0u; i < n; i++) sorted[i] = w[i];
    sort_u32(sorted, n);
    typ = sorted[n / 4u];
    if (typ < DET_BAUD_MIN_US) typ = DET_BAUD_MIN_US;
    gap_thr = typ * DET_BURST_GAP_FACTOR;
    if (gap_thr < DET_BURST_GAP_MIN_US) gap_thr = DET_BURST_GAP_MIN_US;
    if (gap_thr > DET_BURST_GAP_MAX_US) gap_thr = DET_BURST_GAP_MAX_US;

    /* 跳过突发/帧间隔，但不打断连续计数 */
    for (i = 0u; i < n; i++) {
        if (w[i] > gap_thr) continue;
        sorted[kept++] = w[i];
    }
    if (kept < 2u) {
        r->width_us = sorted[0];
        return;
    }

    for (i = 1u; i < kept; i++) {
        pairs++;
        if (det_pair_ok(sorted[i - 1u], sorted[i])) {
            run++;
            if (run > max_run) max_run = run;
        } else {
            bad++;
            run = 0u;
        }
    }
    r->max_run = (rt_uint16_t)(max_run > 65535u ? 65535u : max_run);
    r->jitter_pct = (rt_uint32_t)((bad * 100u + (pairs - 1u)) / pairs);

    sort_u32(sorted, kept);
    med = sorted[kept / 2u];
    r->width_us = med;
    if (med > 0u) r->baud = 1000000u / med;
}

/* 分析 RSSI 分位起伏 + 双峰特征 */
static void det_analyze_rssi(rt_uint32_t *rssi_u, rt_uint16_t n_ok,
                             struct cmt_detect_result *r)
{
    rt_uint16_t i;
    rt_uint32_t lo, hi, gap = 0u, split = 0u, total;
    rt_uint32_t low_n, high_n, low_span, high_span;

    if (n_ok >= DET_RSSI_MIN_SAMPLES) {
        sort_u32(rssi_u, n_ok);
        lo = n_ok / DET_SPAN_TRIM_PCT;
        hi = n_ok - 1u - lo;
        r->rssi_max  = (rt_int32_t)rssi_u[hi] - 128;
        r->rssi_min  = (rt_int32_t)rssi_u[lo] - 128;
        r->rssi_span = (rt_int32_t)(rssi_u[hi] - rssi_u[lo]);
        if (r->rssi_span > DET_RSSI_SPAN_MAX_DBM) r->rssi_span = 0;

        total = hi - lo + 1u;
        split = lo;
        for (i = (rt_uint16_t)(lo + 1u); i <= hi; i++) {
            rt_uint32_t d = rssi_u[i] - rssi_u[i - 1u];
            if (d > gap) { gap = d; split = i; }
        }
        low_n  = split - lo;
        high_n = hi - split + 1u;
        low_span  = (split > lo) ? (rssi_u[split - 1u] - rssi_u[lo]) : 0u;
        high_span = (hi >= split) ? (rssi_u[hi] - rssi_u[split]) : 0u;
        r->rssi_gap = (rt_int32_t)gap;
        r->low_pct  = (rt_uint8_t)((low_n * 100u) / total);
        if (gap >= 6u &&
            low_n * 100u  >= 10u * total &&
            high_n * 100u >= 10u * total &&
            low_span  <= 8u &&
            high_span <= 8u) {
            r->bimodal = 1u;
        }
    } else {
        r->rssi_max  = -128;
        r->rssi_min  = -128;
        r->rssi_span = 0;
    }
}

static rt_uint32_t det_rssi_step(rt_uint32_t dwell_ms)
{
    rt_uint32_t step = (dwell_ms + DET_SAMPLE_CNT - 1u) / DET_SAMPLE_CNT;
    return step ? step : 1u;
}

/* 第二阶段采样：驻留 dwell_ms 采 RSSI + 周期 drain DOUT 边沿（每 10ms），
 * 完成后统一分析。DOUT 捕获仅在此窗口内开启。 */
static void det_sample(rt_int32_t ch, rt_uint32_t dwell_ms, struct cmt_detect_result *r)
{
    rt_uint32_t rssi_u[DET_SAMPLE_CNT];
    rt_uint16_t n_ok = 0u, total_edges = 0u;
    rt_uint32_t s, step = det_rssi_step(dwell_ms);
    int peak = -128;

    r->rssi_gap = 0;
    r->low_pct = 0u;
    r->bimodal = 0u;
    r->conf = 0u;
    r->ask_score = 0u;
    r->fsk_score = 0u;
    r->why = "none";

    det_edge_clear(ch);
    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_TRUE);
    for (s = 0u; s < dwell_ms; s++) {
        int dbm;
        if ((s % step) == 0u && det_read_rssi(ch, &dbm) == RT_EOK &&
            n_ok < DET_SAMPLE_CNT) {
            rssi_u[n_ok++] = (rt_uint32_t)(dbm + 128);
            if (dbm > peak) peak = dbm;
        }
        if ((s % 10u) == 0u) det_edge_drain(ch, &total_edges);
        rt_thread_mdelay(1u);
    }
    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);
    det_edge_drain(ch, &total_edges);

    det_analyze_rssi(rssi_u, n_ok, r);
    det_analyze_widths(g_stream_widths, total_edges, r);
    r->rssi_dbm = peak;
    r->regular = (r->max_run >= DET_LOCK_PAIRS && r->baud > 0u) ? 1u : 0u;
}

/* 规律编码评分：连续 8 对满足 1x/2x/0.5x 才得分 */
static rt_uint32_t det_score(const struct cmt_detect_result *r)
{
    if (r->max_run < DET_LOCK_PAIRS || r->baud == 0u) return 0u;
    return (100u - r->jitter_pct) + (r->max_run > 64u ? 64u : r->max_run);
}

/* 分级取证判别调制（保留 DOUT 码流分析能力） */
static const char *det_classify(struct cmt_detect_result *r,
                                const char *bank_mod, rt_uint32_t score)
{
    r->conf = 0u;
    r->why = "no_evidence";

    if (r->bimodal) {
        r->conf = (rt_uint8_t)(75u + (rt_uint32_t)(r->rssi_gap > 15 ? 15 : r->rssi_gap));
        if (r->conf > 95u) r->conf = 95u;
        r->why = "rssi_bimodal";
        return "OOK";
    }
    if (r->ask_score > 0u && r->fsk_score == 0u) {
        r->conf = 85u; r->why = "ask_bank_only"; return "OOK";
    }
    if (r->fsk_score > 0u && r->ask_score == 0u) {
        r->conf = 85u; r->why = "fsk_bank_only"; return "FSK";
    }
    if (r->ask_score > 0u && r->fsk_score > 0u) {
        if (r->ask_score > r->fsk_score + 20u) {
            r->conf = 70u; r->why = "ask_score_win"; return "OOK";
        }
        if (r->fsk_score > r->ask_score + 20u) {
            r->conf = 70u; r->why = "fsk_score_win"; return "FSK";
        }
    }
    if (r->rssi_span >= 8) {
        r->conf = 55u; r->why = "wide_span"; return "OOK";
    }
    if (score > 0u && r->rssi_span <= 4) {
        r->conf = 65u; r->why = "flat_envelope"; return "FSK";
    }
    if (score > 0u) {
        r->conf = 45u; r->why = "stable_stream"; return "FSK";
    }
    if (r->edges == 0u) {
        r->conf = 50u; r->why = "carrier_only"; return "CW";
    }
    if (bank_mod && bank_mod[0] == 'A' && r->edges >= 8u) {
        r->conf = 40u; r->why = "ask_bank_hint"; return "OOK";
    }
    r->conf = 20u;
    r->why = "insufficient";
    return "UNKNOWN";
}

/* 同频去重（2.5kHz 容差，同频只有更强才再报一次） */
static rt_bool_t det_hist_allow(rt_uint32_t freq, rt_int32_t rssi)
{
    rt_uint32_t i;
    rt_int32_t diff;

    for (i = 0u; i < DET_HIST_MAX; i++) {
        if (!g_hist[i].used) continue;
        diff = (rt_int32_t)freq - (rt_int32_t)g_hist[i].freq;
        if (diff < 0) diff = -diff;
        if ((rt_uint32_t)diff <= DET_DEDUP_HZ) {
            if (rssi > g_hist[i].rssi) {
                g_hist[i].rssi = rssi;
                return RT_TRUE;
            }
            return RT_FALSE;
        }
    }
    for (i = 0u; i < DET_HIST_MAX; i++) {
        if (!g_hist[i].used) break;
    }
    if (i == DET_HIST_MAX) {
        i = g_hist_next;
        g_hist_next = (g_hist_next + 1u) % DET_HIST_MAX;
    }
    g_hist[i].used = RT_TRUE;
    g_hist[i].freq = freq;
    g_hist[i].rssi = rssi;
    return RT_TRUE;
}

static void det_session_reset(void)
{
    rt_uint32_t i;
    for (i = 0u; i < DET_HIST_MAX; i++) {
        g_hist[i].used = RT_FALSE;
        g_hist[i].freq = 0u;
        g_hist[i].rssi = -128;
    }
    g_hist_next = 0u;
    for (i = 0u; i < CMT_DETECT_BAND_NUM; i++) g_band_hint[i] = 0xFFFFu;
}

/* 上报一条第二阶段结果 ev=rf */
static void det_report_result(const struct cmt_detect_result *r,
                              const char *mod_str, const char *bank_str)
{
    char line[384];
    int  mod_is_none = (mod_str == RT_NULL) || (mod_str[0] == 'N');

    if (!mod_is_none && !det_hist_allow(r->freq_hz, r->rssi_dbm)) return;

    rt_snprintf(line, sizeof line,
        "{\"ev\":\"rf\",\"stage\":%u,\"slot\":%u,\"band\":\"%s\",\"freq\":%u,"
        "\"rssi\":%d,\"mod\":\"%s\",\"bank\":\"%s\",\"width\":%u,"
        "\"jitter\":%u,\"edges\":%u,\"max_run\":%u,\"regular\":%u,\"locked\":%u,"
        "\"span\":%d,\"chnl\":%u,\"gap\":%d,\"low\":%u,\"ask\":%u,\"fsk\":%u,"
        "\"conf\":%u,\"snr\":%d,\"streak\":%u,\"why\":\"%s\"}",
        (unsigned)r->stage, (unsigned)r->slot,
        r->band, (unsigned)r->freq_hz, (int)r->rssi_dbm,
        mod_str ? mod_str : "NONE", bank_str ? bank_str : "",
        (unsigned)r->width_us, (unsigned)r->jitter_pct, (unsigned)r->edges,
        (unsigned)r->max_run, (unsigned)r->regular, (unsigned)r->locked,
        (int)r->rssi_span, (unsigned)r->chnl, (int)r->rssi_gap,
        (unsigned)r->low_pct, (unsigned)r->ask_score, (unsigned)r->fsk_score,
        (unsigned)r->conf, (int)r->snr, (unsigned)r->streak,
        r->why ? r->why : "");
    uart1_json_send(line);
}

/* ---------------- 常见频率：每组 3s 细变频 + > 门限锁定 ---------------- */

/* 单组细变频：在 group_ms 内按 2.5kHz/步扫 FH_CHANNEL 0..16（0~+40kHz），
 * 任一点 RSSI > g_rssi_thr 即锁定该组并立即返回，结果写入 out。
 * 双 bank 频段（如 315M）后半程切第二套 bank，总时长仍严格等于 group_ms。
 *
 * 短突发抗漏改造（不改变 3s/17 点 ≈176ms/点口径）：
 *  ① 换频空窗压缩：同 bank 内用 det_tune_freq() 轻量切频，省去每点
 *     SYS11/PKT1 重写、清中断与固定 3ms 延时；空窗 ~5~10ms -> ~1~2ms。
 *  ② RSSI 采样加密：去掉每次采样后的 mdelay(1)，改为连续软件 SPI 读
 *     （每 32 次 yield 一次让出同优先级），采样周期从 1~2ms 降到 ~0.1~0.3ms，
 *     176ms 窗口可读 600~1000+ 次，12ms 级短突发可采到数十次。
 *  ③ 连续 2 次超门限即提前结束本点等待并锁定，不再空等满 176ms。 */
static rt_bool_t det_tune_group(rt_int32_t ch, rt_int32_t round, rt_int32_t slot,
                                rt_int32_t band_idx, rt_uint32_t group_ms,
                                rt_int32_t locked_cnt,
                                struct cmt_detect_result *out,
                                rt_int32_t *group_peak)
{
    const struct cmt_band_cfg *b = &g_bands[band_idx];
    const struct cmt_bank_set *bs, *cur_bs = RT_NULL;
    rt_uint32_t per_ms = group_ms / (DET_REFINE_STEPS + 1u);
    rt_uint32_t c, samples;
    rt_tick_t t0;
    int peak, hit_streak, best = -128;
    char line[288];

    if (group_peak) *group_peak = -128;
    if (b->profile_num == 0u || !b->profiles[0]) return RT_FALSE;
    if (per_ms < 5u) per_ms = 5u;

    /* 细变频阶段关 DOUT 捕获，避免噪声边沿灌入缓冲；锁定后才采码流 */
    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);

    for (c = 0u; c <= DET_REFINE_STEPS && !g_stop; c++) {
        /* 双 bank 频段：前 9 点用 profiles[0]，后 8 点用 profiles[1] */
        bs = b->profiles[0];
        if (b->profile_num > 1u && c > (DET_REFINE_STEPS / 2u) && b->profiles[1])
            bs = b->profiles[1];

        if (bs != cur_bs) {
            det_apply_bank(ch, bs, DET_FINE_OFS, (rt_uint16_t)c);
            cur_bs = bs;
        } else {
            det_tune_freq(ch, DET_FINE_OFS, (rt_uint16_t)c);
        }
        det_edge_clear(ch);
        peak = -128;
        hit_streak = 0;
        samples = 0u;
        t0 = rt_tick_get();
        while ((rt_tick_get() - t0) < per_ms && !g_stop) {
            int v = -128;
            if (det_read_rssi(ch, &v) == RT_EOK) {
                samples++;
                if (v > peak) peak = v;
                if (v > g_rssi_thr) {
                    if (++hit_streak >= 2) break;   /* 连续两次超门限，立即锁定 */
                } else {
                    hit_streak = 0;
                }
            }
            if ((samples & 31u) == 0u) rt_thread_yield();
        }

        rt_snprintf(line, sizeof line,
            "{\"ev\":\"rf_tune\",\"round\":%d,\"slot\":%d,\"band\":\"%s\","
            "\"band_idx\":%d,\"chnl\":%u,\"freq\":%u,\"rssi\":%d,"
            "\"thr\":%d,\"locked\":0,\"locked_groups\":%d,\"target\":%d,"
            "\"ms\":%u,\"samples\":%u,\"bank\":\"%s\"}",
            (int)round, (int)slot, b->name, (int)band_idx, (unsigned)c,
            (unsigned)(b->base_hz + (rt_uint32_t)c * CMT_FREQ_STEP_HZ * DET_FINE_OFS),
            peak, (int)g_rssi_thr, (int)locked_cnt, (int)g_target_groups,
            (unsigned)per_ms, (unsigned)samples, bs && bs->mod_name ? bs->mod_name : "");
        uart1_json_send(line);
        if (peak > best) best = peak;

        if (peak > g_rssi_thr) {
            /* 锁定：在该频点采 200ms 码流信息（DOUT 由 det_sample 自行开关），
             * 然后立即切下一组 */
            struct cmt_detect_result r;
            const char *mod_str, *bank_name = bs && bs->mod_name ? bs->mod_name : "";
            rt_memset(&r, 0, sizeof r);
            det_sample(ch, 200u, &r);
            r.found   = RT_TRUE;
            r.locked  = 1u;
            r.stage   = 2;
            r.slot    = (rt_uint8_t)slot;
            r.band_idx = band_idx;
            rt_snprintf(r.band, sizeof r.band, "%s", b->name);
            r.chnl     = (rt_uint16_t)c;
            r.freq_hz  = b->base_hz + (rt_uint32_t)c * CMT_FREQ_STEP_HZ * DET_FINE_OFS;
            if (peak > r.rssi_dbm) r.rssi_dbm = peak;
            r.rssi_max = peak;
            r.why      = "rssi_lock";
            mod_str    = det_classify(&r, bank_name, det_score(&r));
            if (out) *out = r;
            if (group_peak) *group_peak = best;
            det_report_result(&r, mod_str, bank_name);
            return RT_TRUE;
        }
    }
    if (group_peak) *group_peak = best;
    return RT_FALSE;
}

/* 手动细分选中频点：快采 17 点定位峰值，再按 dwell 驻留判规律编码 */
static void det_refine_band(rt_int32_t ch, rt_int32_t idx, rt_int32_t profile,
                            rt_int32_t *found)
{
    const struct cmt_band_cfg *b = &g_bands[idx];
    const struct cmt_bank_set *bs;
    struct cmt_detect_result r;
    struct det_probe best, cur;
    rt_uint32_t offset_hz;
    rt_uint16_t c, best_ch = 0u;
    char line[224];

    if (b->profile_num == 0u || !b->profiles[0]) return;
    if (profile < 0 || profile >= (int)b->profile_num) profile = 0;
    bs = b->profiles[profile];
    if (!bs) return;

    det_apply_bank(ch, bs, DET_FINE_OFS, 0u);

    rt_memset(&best, 0, sizeof best);
    best.peak     = -128;
    best.peak_run = -128;
    for (c = 0u; c <= DET_REFINE_STEPS; c++) {
        det_probe_chnl(ch, DET_FINE_OFS, c, &DET_WIN_NORMAL, &cur);
        if (det_probe_better(&cur, &best)) {
            best    = cur;
            best_ch = c;
        }
    }

    offset_hz = (rt_uint32_t)best_ch * CMT_FREQ_STEP_HZ * DET_FINE_OFS;
    rt_snprintf(line, sizeof line,
        "{\"ev\":\"rf_refine\",\"band\":\"%s\",\"base\":%u,\"chnl\":%u,"
        "\"offset\":%u,\"freq\":%u,\"rssi\":%d,\"snr\":%d,\"streak\":%u,"
        "\"steps\":%u,\"hit\":%d,\"thr\":%d}",
        b->name, (unsigned)b->base_hz, (unsigned)best_ch, (unsigned)offset_hz,
        (unsigned)(b->base_hz + offset_hz), (int)best.peak_run, (int)best.snr,
        (unsigned)best.streak, (unsigned)DET_REFINE_STEPS,
        det_probe_hit(&best) ? 1 : 0, (int)g_rssi_thr);
    uart1_json_send(line);

    if (det_probe_hit(&best)) {
        const char *mod_str, *bank_name = bs && bs->mod_name ? bs->mod_name : "";
        rt_memset(&r, 0, sizeof r);
        det_sample(ch, (rt_uint32_t)g_dwell_ms, &r);
        r.found    = RT_TRUE;
        r.stage    = 2;
        r.band_idx = idx;
        rt_snprintf(r.band, sizeof r.band, "%s", b->name);
        r.freq_hz  = b->base_hz + offset_hz;
        r.chnl     = best_ch;
        mod_str    = det_classify(&r, bank_name, det_score(&r));
        det_report_result(&r, mod_str, bank_name);
        (*found)++;
        det_apply_bank(ch, bs, DET_FINE_OFS, best_ch);
    } else {
        rt_memset(&r, 0, sizeof r);
        r.band_idx = idx;
        rt_snprintf(r.band, sizeof r.band, "%s", b->name);
        r.freq_hz  = b->base_hz + offset_hz;
        r.rssi_dbm = best.peak;
        r.streak   = best.streak;
        r.snr      = best.snr;
        r.chnl     = best_ch;
        r.found    = RT_FALSE;
        det_report_result(&r, "NONE", bs->mod_name);
    }
}

/* 后台扫描线程：固定 4 组常见频率，每组 3s 细变频，> 门限即锁定切下一组；
 * 一轮未凑满 target 组就排除已锁定组继续下一轮，直到凑满或 cmt_stop。 */
static void det_thread_entry(void *param)
{
    rt_int32_t ch, band_req, rounds, r, mode, prof, slot, target;
    rt_int32_t locked_cnt = 0, scanned = 0;
    rt_bool_t locked[DET_COMMON_GROUP_NUM];
    struct cmt_detect_result r_lock;
    rt_uint32_t loop;
    char line[256];

    (void)param;

    while (1) {
        if (rt_sem_take(g_start_sem, RT_WAITING_FOREVER) != RT_EOK) continue;

        ch = g_ch;
        band_req = g_band_req;
        rounds = g_rounds > 0 ? g_rounds : 1;
        mode = g_mode;
        prof = g_profile;
        loop = (rt_uint32_t)(g_loop > 0 ? 1 : 0);
        target = g_target_groups;
        if (target < 1) target = 1;
        if (target > (rt_int32_t)DET_COMMON_GROUP_NUM) target = (rt_int32_t)DET_COMMON_GROUP_NUM;
        locked_cnt = 0;
        scanned = 0;
        rt_memset(locked, 0, sizeof locked);
        rt_memset(&r_lock, 0, sizeof r_lock);
        g_stop = RT_FALSE;
        det_edge_clear_all();
        cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);

        rt_snprintf(line, sizeof line,
            "{\"ev\":\"rf_start\",\"target\":%d,\"thr\":%d,\"group_ms\":%u,"
            "\"rounds\":%d,\"loop\":%u,\"groups\":[%d,%d,%d,%d]}",
            (int)target, (int)g_rssi_thr, (unsigned)g_dwell_ms,
            (int)rounds, (unsigned)loop,
            (int)g_common_bands[0], (int)g_common_bands[1],
            (int)g_common_bands[2], (int)g_common_bands[3]);
        uart1_json_send(line);

        if (mode == 1) {
            /* 手动选中频点细分 */
            if (band_req >= 0 && band_req < (int)CMT_DETECT_BAND_NUM &&
                g_bands[band_req].profile_num > 0u && g_bands[band_req].profiles[0]) {
                det_refine_band(ch, band_req, prof, &locked_cnt);
                scanned = 1;
            }
        } else {
            for (r = 0; (loop || r < rounds) && !g_stop && locked_cnt < target; r++) {
                rt_tick_t t0 = rt_tick_get();
                rt_bool_t group_locked[DET_COMMON_GROUP_NUM];
                rt_int32_t peaks[DET_COMMON_GROUP_NUM];
                char slots[32];
                int k, off = 0, round_locked = 0;

                rt_memset(group_locked, 0, sizeof group_locked);
                for (k = 0; k < (rt_int32_t)DET_COMMON_GROUP_NUM; k++) peaks[k] = -128;
                for (slot = 0; slot < (rt_int32_t)DET_COMMON_GROUP_NUM &&
                               !g_stop && locked_cnt < target; slot++) {
                    rt_int32_t bidx = g_common_bands[slot];
                    if (locked[slot]) continue;    /* 排除已锁定组 */
                    if (band_req >= 0 && bidx != band_req) continue;

                    if (det_tune_group(ch, r + 1, slot, bidx, g_dwell_ms,
                                       locked_cnt, &r_lock, &peaks[slot])) {
                        locked[slot] = RT_TRUE;
                        group_locked[slot] = RT_TRUE;
                        locked_cnt++;
                        round_locked++;
                        scanned++;
                    }
                }

                /* 每轮汇报：本轮锁定组、累计锁定组、耗时 */
                slots[0] = '[';
                off = 1;
                for (k = 0; k < (rt_int32_t)DET_COMMON_GROUP_NUM; k++) {
                    if (group_locked[k])
                        off += rt_snprintf(slots + off, sizeof slots - (rt_size_t)off,
                                           "%s%d", off > 1 ? "," : "", k + 1);
                }
                rt_snprintf(slots + off, sizeof slots - (rt_size_t)off, "]");
                rt_snprintf(line, sizeof line,
                    "{\"ev\":\"rf_round\",\"round\":%d,\"locked_groups\":%d,"
                    "\"target\":%d,\"round_locked\":%d,\"slots\":\"%s\","
                    "\"ms\":%d,\"thr\":%d,\"peaks\":[%d,%d,%d,%d],\"stopped\":%d}",
                    (int)(r + 1), (int)locked_cnt, (int)target,
                    (int)round_locked, slots,
                    (int)((rt_tick_get() - t0) * 1000 / RT_TICK_PER_SECOND),
                    (int)g_rssi_thr,
                    (int)peaks[0], (int)peaks[1], (int)peaks[2], (int)peaks[3],
                    g_stop ? 1 : 0);
                uart1_json_send(line);
            }
        }

        cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);
        rt_snprintf(line, sizeof line,
            "{\"ev\":\"rf_done\",\"locked\":%d,\"target\":%d,"
            "\"scanned\":%d,\"thr\":%d,\"group_ms\":%u,"
            "\"mode\":%d,\"stopped\":%d}",
            (int)locked_cnt, (int)target, (int)scanned,
            (int)g_rssi_thr, (unsigned)g_dwell_ms,
            (int)mode, g_stop ? 1 : 0);
        uart1_json_send(line);
        g_busy = RT_FALSE;
    }
}

int cmt_detect_start(int ch, int band_idx, int rounds, int loop)
{
    if (!g_start_sem || g_busy || cmt_baud_is_on() || cmt_fastscan_is_on()) return -RT_EBUSY;
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (band_idx >= (int)CMT_DETECT_BAND_NUM) return -RT_EINVAL;

    g_ch = ch;
    g_band_req = band_idx;
    g_rounds = rounds > 0 ? rounds : 1;
    g_loop = loop > 0 ? 1 : 0;
    g_mode = 0;
    det_session_reset();
    g_busy = RT_TRUE;
    rt_sem_release(g_start_sem);
    return RT_EOK;
}

int cmt_detect_stop(void)
{
    g_stop = RT_TRUE;
    return RT_EOK;
}

int cmt_detect_refine(int ch, int band_idx, int profile)
{
    if (!g_start_sem || g_busy || cmt_baud_is_on() || cmt_fastscan_is_on()) return -RT_EBUSY;
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (band_idx < 0 || band_idx >= (int)CMT_DETECT_BAND_NUM) return -RT_EINVAL;
    if (g_bands[band_idx].profile_num == 0u || !g_bands[band_idx].profiles[0])
        return -RT_EINVAL;

    g_ch = ch;
    g_band_req = band_idx;
    g_profile = profile;
    g_rounds = 1;
    g_mode = 1;
    g_busy = RT_TRUE;
    rt_sem_release(g_start_sem);
    return RT_EOK;
}

int cmt_detect_busy(void)
{
    return g_busy ? 1 : 0;
}

int cmt_detect_get_ch_num(void)
{
    return (int)CMT_CH_NUM;
}

/* 按调制选择 bank：
 * mod<=0 时按 profile 索引原样返回（默认 0）；
 * mod>0 (1=OOK/ASK,2=FSK) 时优先在该 band 的 profiles 中找同调制的一套；
 * 若该 band 没有对应调制，则把目标 band 的 Frequency Bank 与全表中同调制、
 * 频点最接近的 bank 的其余 5 个 bank 拼成一份合成 bank（同频点 ASK/FSK 的
 * Frequency Bank 相同，仅 CMT/DataRate/Tx 不同），保证任意频点都能二选一。
 * 结果指针返回；合成结果写入 *synth_bank，*synth=1 表示合成。 */
static const struct cmt_bank_set *det_pick_bank(int band_idx, int profile, int mod,
                                                struct cmt_bank_set *synth_bank,
                                                int *actual_mod, int *synth)
{
    const struct cmt_band_cfg *b = &g_bands[band_idx];
    const struct cmt_bank_set *bs = RT_NULL;
    int p;

    if (synth) *synth = 0;
    if (mod <= 0) {
        p = (profile < 0) ? 0 : profile;
        if (p >= (int)b->profile_num || !b->profiles[p]) return RT_NULL;
        bs = b->profiles[p];
        if (actual_mod) *actual_mod = (int)bs->mod;
        return bs;
    }
    for (p = 0; p < (int)b->profile_num; p++) {
        if (b->profiles[p] && b->profiles[p]->mod == (rt_uint8_t)mod) {
            if (actual_mod) *actual_mod = mod;
            return b->profiles[p];
        }
    }
    /* 该频段无对应调制：找全表同调制、频点最接近的 bank 作调制参数模板 */
    {
        const struct cmt_bank_set *ref = RT_NULL;
        rt_int32_t best_err = -1;
        int i, j;
        for (i = 0; i < (int)CMT_DETECT_BAND_NUM; i++) {
            const struct cmt_band_cfg *rb = &g_bands[i];
            for (j = 0; j < (int)rb->profile_num; j++) {
                const struct cmt_bank_set *rbs = rb->profiles[j];
                rt_int32_t err;
                if (!rbs || rbs->mod != (rt_uint8_t)mod) continue;
                err = (rb->base_hz >= b->base_hz)
                      ? (rt_int32_t)(rb->base_hz - b->base_hz)
                      : (rt_int32_t)(b->base_hz - rb->base_hz);
                if (best_err < 0 || err < best_err) {
                    best_err = err;
                    ref = rbs;
                }
            }
        }
        if (!ref || !b->profiles[0]) return RT_NULL;
        rt_memcpy(synth_bank, ref, sizeof *synth_bank);
        rt_memcpy(synth_bank->freq, b->profiles[0]->freq,
                  sizeof synth_bank->freq);
        synth_bank->mod = (rt_uint8_t)mod;
        synth_bank->mod_name = (mod == 1) ? "ASK" : "FSK";
        if (actual_mod) *actual_mod = mod;
        if (synth) *synth = 1;
        return synth_bank;
    }
}

int cmt_detect_apply_band(int ch, int band_idx, int profile, int mod,
                          int *actual_mod, int *synth)
{
    const struct cmt_band_cfg *b;
    const struct cmt_bank_set *bs;
    struct cmt_bank_set synth_bank;
    rt_err_t ret;

    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (band_idx < 0 || band_idx >= (int)CMT_DETECT_BAND_NUM) return -RT_EINVAL;
    if (g_busy || cmt_baud_is_on() || cmt_fastscan_is_on()) return -RT_EBUSY;
    b = &g_bands[band_idx];
    if (b->profile_num == 0u || !b->profiles[0]) return -RT_EINVAL;
    bs = det_pick_bank(band_idx, profile, mod, &synth_bank,
                       actual_mod, synth);
    if (!bs) return -RT_EINVAL;

    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);
    ret = det_apply_bank(ch, bs, DET_FINE_OFS, 0u);
    if (ret == RT_EOK) {
        g_applied_freq = b->base_hz;
        g_applied_band = band_idx;
        g_applied_chnl = 0u;
    }
    return ret;
}

/* 按指定频率自动匹配最接近的 RFPDK bank + FH_CHANNEL 微调并驻留 RX。
 * 注意：CMT2300A 的 FREQ_CHNL 只能在 bank 基准频点之上正向步进 2.5kHz（0..16），
 * 因此遍历全部已填 bank 的可达频点，取与目标频率误差最小的一组。 */
int cmt_detect_apply_freq(int ch, rt_uint32_t freq_hz, int profile, int mod,
                          rt_uint32_t *actual_hz, int *band_idx,
                          rt_uint16_t *chnl, int *actual_mod, int *synth)
{
    const rt_uint32_t step = CMT_FREQ_STEP_HZ * DET_FINE_OFS;
    rt_int32_t best_err = -1;
    rt_int32_t best_band = -1;
    rt_uint16_t best_chnl = 0u;
    rt_uint32_t best_freq = 0u;
    rt_err_t ret;

    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (freq_hz < 300000000u || freq_hz > 950000000u) return -RT_EINVAL;
    if (g_busy || cmt_baud_is_on() || cmt_fastscan_is_on()) return -RT_EBUSY;

    for (rt_int32_t i = 0; i < (int)CMT_DETECT_BAND_NUM; i++) {
        const struct cmt_band_cfg *b = &g_bands[i];
        rt_uint32_t c;
        if (b->profile_num == 0u || !b->profiles[0]) continue;
        for (c = 0u; c <= 16u; c++) {
            rt_uint32_t f = b->base_hz + c * step;
            rt_int32_t err = (f >= freq_hz) ? (rt_int32_t)(f - freq_hz)
                                            : (rt_int32_t)(freq_hz - f);
            if (best_err < 0 || err < best_err) {
                best_err = err;
                best_band = i;
                best_chnl = (rt_uint16_t)c;
                best_freq = f;
            }
        }
    }
    if (best_band < 0 || best_err > 25000) return -RT_EINVAL;

    {
        struct cmt_bank_set synth_bank;
        const struct cmt_bank_set *bs = det_pick_bank(best_band, profile, mod,
                                                      &synth_bank, actual_mod, synth);
        if (!bs) return -RT_EINVAL;
        cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);
        ret = det_apply_bank(ch, bs, DET_FINE_OFS, best_chnl);
    }
    if (ret != RT_EOK) return ret;

    g_applied_freq = best_freq;
    g_applied_band = best_band;
    g_applied_chnl = best_chnl;
    if (actual_hz) *actual_hz = best_freq;
    if (band_idx)  *band_idx  = best_band;
    if (chnl)      *chnl      = best_chnl;
    return RT_EOK;
}

rt_uint32_t cmt_detect_get_applied_freq(void)
{
    return g_applied_freq;
}

int cmt_detect_get_applied_band(void)
{
    return (int)g_applied_band;
}

rt_uint16_t cmt_detect_get_applied_chnl(void)
{
    return g_applied_chnl;
}

/* 供独立波特率识别模块复用的底层频段配置 helper（不参与现有扫描流程）：
 * fast=0 走完整 6-bank 写；fast=1 表示同一 bank 内只改 FH_CHANNEL。 */
int cmt_detect_tune_band(int ch, int band_idx, int profile,
                         rt_uint16_t chnl, int fast)
{
    const struct cmt_band_cfg *b;
    const struct cmt_bank_set *bs;

    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (band_idx < 0 || band_idx >= (int)CMT_DETECT_BAND_NUM) return -RT_EINVAL;
    b = &g_bands[band_idx];
    if (b->profile_num == 0u || !b->profiles[0]) return -RT_EINVAL;
    if (profile < 0 || profile >= (int)b->profile_num) return -RT_EINVAL;
    bs = b->profiles[profile];
    if (!bs) return -RT_EINVAL;

    if (fast) det_tune_freq(ch, DET_FINE_OFS, chnl);
    return det_apply_bank(ch, bs, DET_FINE_OFS, chnl);
}

int cmt_detect_read_rssi(int ch, int *dbm)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM || !dbm) return -RT_EINVAL;
    return det_read_rssi(ch, dbm);
}

int cmt_detect_edge_reset(int ch)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    det_edge_clear(ch);
    return RT_EOK;
}

int cmt_detect_edge_drain(int ch, rt_uint32_t *widths, rt_uint8_t *levels, int max)
{
    rt_int32_t n = 0;
    if (ch < 0 || ch >= (int)CMT_CH_NUM || !widths || max <= 0) return -RT_EINVAL;
    while (det_edge_count(ch) > 0u && n < max) {
        struct det_edge *e = &g_det_edges[ch][g_det_rd[ch]];
        widths[n] = e->width_us;
        if (levels) levels[n] = e->rising;
        g_det_rd[ch] = (rt_uint16_t)((g_det_rd[ch] + 1u) & DET_EDGE_MASK);
        n++;
    }
    return n;
}

int cmt_detect_probe_rssi(int ch, rt_uint32_t ms, int *peak, int *avg, int *min)
{
    rt_uint32_t t, n = 0u;
    rt_int32_t sum = 0;
    int p = -128, q = 127, v;

    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (ms > 2000u) ms = 2000u;
    if (ms == 0u) ms = 1u;
    for (t = 0u; t < ms; t++) {
        v = -128;
        if (det_read_rssi(ch, &v) != RT_EOK) {
            rt_thread_mdelay(1u);
            continue;
        }
        if (v > p) p = v;
        if (v < q) q = v;
        sum += v;
        n++;
        rt_thread_mdelay(1u);
    }
    if (n == 0u) return -RT_ERROR;
    if (peak) *peak = p;
    if (min)  *min  = q;
    if (avg)  *avg  = (int)(sum / (rt_int32_t)n);
    return RT_EOK;
}

int cmt_detect_get_threshold(void)
{
    return (int)g_rssi_thr;
}

int cmt_detect_set_threshold(int dbm)
{
    if (dbm < DET_RSSI_THR_MIN || dbm > DET_RSSI_THR_MAX) return -RT_EINVAL;
    g_rssi_thr = (rt_int32_t)dbm;
    return RT_EOK;
}

int cmt_detect_get_dwell(void)
{
    return (int)g_dwell_ms;
}

int cmt_detect_set_dwell(int ms)
{
    if (ms < (int)DET_DWELL_MIN_MS || ms > (int)DET_DWELL_MAX_MS) return -RT_EINVAL;
    g_dwell_ms = (rt_uint32_t)ms;
    return RT_EOK;
}

int cmt_detect_get_target(void)
{
    return (int)g_target_groups;
}

int cmt_detect_set_target(int n)
{
    if (n < 1 || n > (int)DET_TARGET_MAX) return -RT_EINVAL;
    g_target_groups = (rt_int32_t)n;
    return RT_EOK;
}

const struct cmt_band_cfg *cmt_detect_get_band(int idx)
{
    if (idx < 0 || idx >= (int)CMT_DETECT_BAND_NUM) return RT_NULL;
    return &g_bands[idx];
}

void cmt_detect_dump_bands(void)
{
    rt_kprintf("CMT detect bands (%u), channels=%d, lock_thr=%d dBm, group_ms=%d, target=%d:\n",
               (unsigned)CMT_DETECT_BAND_NUM, (int)CMT_CH_NUM,
               cmt_detect_get_threshold(), cmt_detect_get_dwell(),
               cmt_detect_get_target());
    for (rt_uint32_t i = 0u; i < CMT_DETECT_BAND_NUM; i++) {
        rt_kprintf("  [%u] %-8s base=%uHz scan=%u..%uHz profiles=%d [",
                   (unsigned)i, g_bands[i].name,
                   (unsigned)g_bands[i].base_hz,
                   (unsigned)g_bands[i].lo_hz,
                   (unsigned)g_bands[i].hi_hz,
                   (int)g_bands[i].profile_num);
        for (int p = 0; p < (int)g_bands[i].profile_num; p++) {
            rt_kprintf("%s%s", p ? "," : "",
                       g_bands[i].profiles[p] ? g_bands[i].profiles[p]->mod_name : "?");
        }
        rt_kprintf("]\n");
    }
}

int cmt_detect_init(void)
{
    rt_thread_t tid;
    rt_uint32_t i;

    g_start_sem = rt_sem_create("cmt_det", 0, RT_IPC_FLAG_FIFO);
    if (!g_start_sem) return -RT_ERROR;

    for (i = 0u; i < CMT_DETECT_BAND_NUM; i++) g_band_hint[i] = 0xFFFFu;

    tid = rt_thread_create("cmt_det", det_thread_entry, RT_NULL,
                           6144u, 16u, 10u);
    if (!tid) return -RT_ERROR;
    rt_thread_startup(tid);
    return RT_EOK;
}
INIT_APP_EXPORT(cmt_detect_init);

/* ------------------------------------------------------------------ */
/* msh 命令                                                             */
/* ------------------------------------------------------------------ */
static void cmt_scan(int argc, char **argv)
{
    int ch = 0, band = -1, rounds = 1, loop = 0;
    int ret;

    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) band = atoi(argv[2]);
    if (argc > 3) rounds = atoi(argv[3]);
    if (argc > 4) loop = atoi(argv[4]);
    ret = cmt_detect_start(ch, band, rounds, loop);
    if (ret == RT_EOK) {
    rt_kprintf("cmt_scan started (ch=%d, band=%d, rounds=%d, loop=%d, thr=%d, group_ms=%d, target=%d)\n",
               ch, band, rounds, loop, cmt_detect_get_threshold(),
               cmt_detect_get_dwell(), cmt_detect_get_target());
    } else {
        rt_kprintf("cmt_scan failed: %d\n", ret);
    }
}
MSH_CMD_EXPORT(cmt_scan, common-band tune scan: cmt_scan [ch] [band|-1] [rounds] [loop]);

static void cmt_stop(int argc, char **argv)
{
    (void)argc; (void)argv;
    cmt_detect_stop();
    rt_kprintf("cmt_scan stop requested\n");
}
MSH_CMD_EXPORT(cmt_stop, stop continuous RF scan loop);

static void cmt_refine(int argc, char **argv)
{
    int ch = 0, band = 0, profile = -1;
    int ret;

    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) band = atoi(argv[2]);
    if (argc > 3) profile = atoi(argv[3]);
    ret = cmt_detect_refine(ch, band, profile);
    if (ret == RT_EOK) {
        rt_kprintf("cmt_refine started (ch=%d, band=%d, profile=%d, dwell=%dms)\n",
                   ch, band, profile, cmt_detect_get_dwell());
    } else {
        rt_kprintf("cmt_refine failed: %d\n", ret);
    }
}
MSH_CMD_EXPORT(cmt_refine, refine selected band: cmt_refine [ch] [band_idx] [profile]);

static void cmt_bands(int argc, char **argv)
{
    (void)argc; (void)argv;
    cmt_detect_dump_bands();
}
MSH_CMD_EXPORT(cmt_bands, show key band table and RFPDK bank status);

static void cmt_rssi(int argc, char **argv)
{
    int ch = 0, dbm = -128, ms = 0;
    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) ms = atoi(argv[2]);
    if (ms > 0) {
        int peak = -128, avg = -128, min = -128;
        if (cmt_detect_probe_rssi(ch, (rt_uint32_t)ms, &peak, &avg, &min) == RT_EOK)
            rt_kprintf("CMT%d RSSI(%dms) peak=%d avg=%d min=%d dBm, thr=%d dBm\n",
                       ch, ms, peak, avg, min, cmt_detect_get_threshold());
    } else if (cmt_detect_read_rssi(ch, &dbm) == RT_EOK) {
        rt_kprintf("CMT%d RSSI = %d dBm (thr=%d)\n", ch, dbm, cmt_detect_get_threshold());
    }
}
MSH_CMD_EXPORT(cmt_rssi, read CMT2300A RSSI: cmt_rssi [ch] [ms>0 for peak/avg/min]);

static void cmt_thr(int argc, char **argv)
{
    if (argc > 1) {
        int dbm = atoi(argv[1]);
        if (cmt_detect_set_threshold(dbm) != RT_EOK)
            rt_kprintf("cmt_thr: out of range [%d..%d]\n",
                       DET_RSSI_THR_MIN, DET_RSSI_THR_MAX);
    }
    rt_kprintf("lock threshold = %d dBm (need %d groups)\n",
               cmt_detect_get_threshold(), cmt_detect_get_target());
}
MSH_CMD_EXPORT(cmt_thr, get/set lock RSSI threshold in dBm: cmt_thr [-120..0]);

static void cmt_dwell(int argc, char **argv)
{
    if (argc > 1) {
        int ms = atoi(argv[1]);
        if (cmt_detect_set_dwell(ms) != RT_EOK)
            rt_kprintf("cmt_dwell: out of range [%u..%u]ms\n",
                       (unsigned)DET_DWELL_MIN_MS, (unsigned)DET_DWELL_MAX_MS);
    }
    rt_kprintf("group tune time = %dms (default %ums)\n",
               cmt_detect_get_dwell(), (unsigned)DET_DWELL_DEFAULT_MS);
}
MSH_CMD_EXPORT(cmt_dwell, get/set per-group tune time ms: cmt_dwell [100..5000]);

static void cmt_target(int argc, char **argv)
{
    if (argc > 1) {
        int n = atoi(argv[1]);
        if (cmt_detect_set_target(n) != RT_EOK)
            rt_kprintf("cmt_target: out of range [1..%d]\n", (int)DET_TARGET_MAX);
    }
    rt_kprintf("target locked groups = %d (default %d)\n",
               cmt_detect_get_target(), (int)DET_TARGET_DEFAULT);
}
MSH_CMD_EXPORT(cmt_target, get/set target locked groups: cmt_target [1..4]);

static void cmt_apply(int argc, char **argv)
{
    int ch = 0, band = 0, profile = -1;
    int ret;
    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) band = atoi(argv[2]);
    if (argc > 3) profile = atoi(argv[3]);
    ret = cmt_detect_apply_band(ch, band, profile, 0, RT_NULL, RT_NULL);
    if (ret == RT_EOK) {
        const struct cmt_band_cfg *b = cmt_detect_get_band(band);
        rt_kprintf("cmt_apply: ch=%d band=%d [%s] profile=%d ok\n",
                   ch, band, b ? b->name : "?", profile < 0 ? 0 : profile);
    } else {
        rt_kprintf("cmt_apply failed: %d\n", ret);
    }
}
MSH_CMD_EXPORT(cmt_apply, apply band config to channel: cmt_apply [ch] [band_idx] [profile]);
