/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_detect.c - 近距离遥控钥匙载波频率与调制信号检测
 *
 * 扫描流程（后台线程，非阻塞）：
 *   逐频段写 RFPDK 完整 6-bank -> 进 RX -> 快速跳频粗扫 RSSI 找峰 ->
 *   峰值附近精扫定频点 -> 用该频段各套解调配置(ASK/FSK)分别试解 ->
 *   按 DOUT 码流稳定性判别调制 -> NDJSON 主动上报。
 *
 * 边沿来源：重写 cmt2300a_device.c 的弱符号 cmt_on_edge()，
 *   解码线程每轮把 DOUT 边沿脉宽送进来，本模块只做统计，不直接抢边沿缓冲。
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <finsh.h>
#include <stdlib.h>
#include "cmt2300a_device.h"
#include "cmt_detect.h"
#include "cmt_detect_banks.h"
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

/* 检测参数（近距离：信号强，门限可放宽）
 * RSSI 门限运行时可调，默认 -95dBm（-100~-90dBm 区间中点），
 * 可用 cmt_thr 命令 / {"cmd":"cmt_thr","thr":-90} 在线调整。 */
#define DET_RSSI_THR_DEFAULT    (-95)   /* 峰值高于此值认为发现载波 */
#define DET_RSSI_THR_MIN        (-120)  /* 允许设置的最低门限 */
#define DET_RSSI_THR_MAX        (0)     /* 允许设置的最高门限 */
#define DET_EXACT_SPAN_HZ        100000u /* span<=100kHz 视为精确 RFPDK 频点，定点驻留不跳频 */
#define DET_COARSE_OFS           4u      /* 粗扫步进 = OFS * 2.5kHz = 10kHz */
#define DET_FINE_OFS             1u      /* 精扫步进 = 2.5kHz */
#define DET_COARSE_WAIT_MS       6u      /* 跳频点驻留采样窗口(ms)，取 RSSI 峰值 */
#define DET_FINE_WAIT_MS         6u
/* 每频点驻留时间默认 200ms（覆盖钥匙突发发射），运行时可调，不再受采样数组长度限制。
 * 主控在上位机：cmt_scan / cmt_refine / cmt_watch 请求里的 dwell 字段为准（默认200ms）；
 * 固件 g_dwell_ms 只是「请求未带 dwell」时（如 msh 手动命令）的兜底值，
 * 仍可用 cmt_dwell 命令 / {"cmd":"cmt_dwell","dwell":N} 在线调整。
 * 驻留窗可以任意长：RSSI 仅用于统计，在窗内等间隔抽最多 DET_SAMPLE_CNT 个点；
 * DOUT 边沿由 PIN 中断在整个驻留窗内持续累积，窗口越长越不易漏突发钥匙。 */
#define DET_DWELL_DEFAULT_MS     200u    /* 默认驻留(ms)，扫描/细分/守望共用 */
#define DET_DWELL_MIN_MS         1u      /* 最短驻留(ms) */
#define DET_DWELL_MAX_MS         5000u   /* 最长驻留(ms)，可设到 5s/点 */
#define DET_SAMPLE_CNT           200u    /* RSSI 统计数组上限：驻留窗内等间隔抽取的点数 */
#define DET_REFINE_STEPS         16u     /* 细分点数：FH_CHANNEL 0..16 => 0..40kHz(2.5kHz/步) */
#define DET_OOK_SPAN_DBM         8       /* RSSI 起伏 >= 此值(dB)视为 OOK/ASK 幅度键控特征（弱证据） */
#define DET_BIMODAL_GAP_DBM      6       /* RSSI 双峰最小间距(dB)，OOK 强特征 */
#define DET_BIMODAL_MIN_PCT      10u     /* 双峰每簇最少样本占比(%) */
#define DET_BIMODAL_CLUSTER_DBM  8u      /* 双峰簇内最大跨度(dB)，排除噪声斜坡 */
#define DET_FSK_SPAN_DBM         4       /* 恒包络起伏上限(dB)，低于此值支持 FSK */
#define DET_RSSI_VALID_MIN_DBM  (-120)  /* AN144: 校准后 RSSI 有效下限，低于此值视为无效读数 */
#define DET_RSSI_VALID_MAX_DBM  (20)    /* AN144: 校准后 RSSI 有效上限 */
#define DET_RSSI_SPAN_MAX_DBM   (100)   /* 分位起伏硬上限：超过视为异常读数，不参与 OOK 判别 */
#define DET_RSSI_MIN_SAMPLES    (5u)    /* 计算起伏所需最少有效样本数 */
#define DET_SPAN_TRIM_PCT       (10u)   /* 起伏统计剔除首尾各 10% 离群样本 */
#define DET_BAUD_MIN_US          10u     /* 滤掉毛刺脉宽 */
#define DET_BAUD_MAX_US          20000u  /* 滤掉帧间隔 */

#define DET_EDGE_MAX             256u
#define DET_EDGE_MASK            (DET_EDGE_MAX - 1u)

struct det_edge {
    rt_uint32_t width_us;
    rt_uint8_t  rising;
};

/* cmt_on_edge 回调推入的边沿缓冲（解码线程写、检测线程读，SPSC）。
 * 按通道分开，避免 1~3 路同时有信号时码流串扰。 */
static struct det_edge      g_det_edges[CMT_CH_NUM][DET_EDGE_MAX];
static volatile rt_uint16_t g_det_wr[CMT_CH_NUM];
static volatile rt_uint16_t g_det_rd[CMT_CH_NUM];

static rt_sem_t           g_start_sem;
static volatile rt_bool_t g_busy = RT_FALSE;
static volatile rt_bool_t g_report_none = RT_TRUE;
static volatile rt_int32_t g_rssi_thr = DET_RSSI_THR_DEFAULT;  /* 运行时 RSSI 门限(dBm) */
static volatile rt_uint32_t g_dwell_ms = DET_DWELL_DEFAULT_MS; /* 运行时每频点驻留(ms) */
static rt_int32_t         g_ch = 0;
static rt_int32_t         g_band_req = -1;
static rt_int32_t         g_rounds = 1;
static rt_int32_t         g_mode = 0;      /* 0=频段扫描 1=选中频点细分 2=三通道守望 */
static rt_int32_t         g_profile = -1;  /* 细分时使用的解调配置 idx */
static rt_int32_t         g_watch_b[CMT_CH_NUM] = { -1, -1, -1 }; /* 三通道守望各自的频段 idx */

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
    w = g_det_wr[ch];
    n = (w + 1u) & DET_EDGE_MASK;

    if (n != g_det_rd[ch]) {
        g_det_edges[ch][w].width_us = width_us;
        g_det_edges[ch][w].rising   = rising;
        g_det_wr[ch] = n;
    }
}

/* 读瞬时 RSSI(dBm) = CUS_RSSI_DBM - 128 */
static rt_err_t det_read_rssi(rt_int32_t ch, int *dbm)
{
    rt_uint8_t v = 0u;
    rt_err_t ret = cmt2300a_read_reg((rt_uint8_t)ch, CMT2300_CUS_RSSI_DBM, &v);
    int d;

    if (ret != RT_EOK) return ret;
    d = (int)v - 128;
    /* AN144: 校准后 RSSI 在 -128~20dBm 单调递增。寄存器 0(-128dBm) 或
     * 接近下限的低码值，多为芯片刚进 RX / PLL 未锁定时的无效读数，
     * 若计入 max-min 会造出 100dB+ 的假起伏并误判 OOK。 */
    if (d < DET_RSSI_VALID_MIN_DBM || d > DET_RSSI_VALID_MAX_DBM) return -RT_ERROR;
    if (dbm) *dbm = d;
    return RT_EOK;
}

/* 等待芯片状态机进入 expect（超时返回 RT_FALSE） */
static rt_bool_t det_wait_status(rt_int32_t ch, rt_uint8_t expect, rt_uint32_t timeout_ms)
{
    rt_uint32_t t;
    for (t = 0u; t < timeout_ms; t++) {
        rt_uint8_t sta = 0;
        if (cmt2300a_read_reg((rt_uint8_t)ch, CMT2300_CUS_MODE_STA, &sta) == RT_EOK &&
            (sta & CMT2300_MASK_CHIP_MODE_STA) == expect) {
            return RT_TRUE;
        }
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

/* 整组写 6 个 bank + 设频点 + 进 RX（AN197 流程：STBY -> 配置 -> GO_RX） */
static rt_err_t det_apply_bank(rt_int32_t ch, const struct cmt_bank_set *bs,
                               rt_uint8_t ofs, rt_uint16_t channel)
{
    rt_uint8_t i;

    det_go_stby(ch);

    for (i = 0u; i < CMT_BANK_SET_CMT_SIZE; i++)
        cmt2300a_write_reg((rt_uint8_t)ch, (rt_uint8_t)(CMT2300_CMT_BANK_ADDR + i),       bs->cmt[i]);
    for (i = 0u; i < CMT_BANK_SET_SYS_SIZE; i++)
        cmt2300a_write_reg((rt_uint8_t)ch, (rt_uint8_t)(CMT2300_SYSTEM_BANK_ADDR + i),    bs->sys[i]);
    for (i = 0u; i < CMT_BANK_SET_FREQ_SIZE; i++)
        cmt2300a_write_reg((rt_uint8_t)ch, (rt_uint8_t)(CMT2300_FREQUENCY_BANK_ADDR + i), bs->freq[i]);
    for (i = 0u; i < CMT_BANK_SET_RATE_SIZE; i++)
        cmt2300a_write_reg((rt_uint8_t)ch, (rt_uint8_t)(CMT2300_DATA_RATE_BANK_ADDR + i), bs->rate[i]);
    for (i = 0u; i < CMT_BANK_SET_BB_SIZE; i++)
        cmt2300a_write_reg((rt_uint8_t)ch, (rt_uint8_t)(CMT2300_BASEBAND_BANK_ADDR + i),  bs->bb[i]);
    for (i = 0u; i < CMT_BANK_SET_TX_SIZE; i++)
        cmt2300a_write_reg((rt_uint8_t)ch, (rt_uint8_t)(CMT2300_TX_BANK_ADDR + i),        bs->tx[i]);

    /* 写完整组 sys bank 后再清 CUS_SYS11(0x16) bit4:3 RSSI_DET_SEL=0：
     * 连续检测，不依赖前导码（顺序必须在整组 sys 写入之后，否则会被覆盖） */
    {
        rt_uint8_t sys11 = bs->sys[0x16u - CMT2300_SYSTEM_BANK_ADDR];
        sys11 &= (rt_uint8_t)~CMT2300_MASK_RSSI_DET_SEL;
        cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_SYS11, sys11);
    }

    /* 保持 DIRECT 模式（DATA_MODE=00）以便 DOUT 直接输出解调码流 */
    {
        rt_uint8_t pkt1 = bs->bb[0];   /* CUS_PKT1 = 0x38 = bb[0] */
        pkt1 &= (rt_uint8_t)~CMT2300_MASK_DATA_MODE;
        cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_PKT1, pkt1);
    }

    /* AN197：FH_CHANNEL/FH_OFFSET 只在 STBY 下设置，再 GO_RX 锁定 */
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_OFS, ofs);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_CHNL, (rt_uint8_t)channel);
    cmt_clear_irq_reg(ch);
    det_go_rx(ch);
    rt_thread_mdelay(3u);
    return RT_EOK;
}

/* 在给定 OFS 下把频率设到 base + channel * OFS * 2.5kHz，
 * 按 AN197：STBY -> 设 FH_OFS/FH_CHNL -> GO_RX -> 驻留采样 RSSI 取峰值 */
static int det_probe_channel(rt_int32_t ch, rt_uint8_t ofs, rt_uint16_t channel,
                             rt_uint32_t wait_ms)
{
    int dbm = -128;
    rt_uint32_t t;

    det_go_stby(ch);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_OFS, ofs);
    cmt2300a_write_reg((rt_uint8_t)ch, CMT2300_CUS_FREQ_CHNL, (rt_uint8_t)channel);
    cmt_clear_irq_reg(ch);
    det_go_rx(ch);

    /* 驻留采样 RSSI 取峰值：钥匙是突发信号，单次读容易错过 */
    for (t = 0u; t < wait_ms; t++) {
        int v = -128;
        det_read_rssi(ch, &v);
        if (v > dbm) dbm = v;
        rt_thread_mdelay(1u);
    }
    return dbm;
}

/* 冒泡排序（仅统计用，脉宽数组 <= 256） */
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

/* 分析已采集的 RSSI 序列 + 该通道 DOUT 边沿，填充 r 的统计字段。
 * 采样与分析分离，使三通道守望能在同一驻留窗内并行采 RSSI，再逐路分析。 */
static void det_analyze(rt_int32_t ch, rt_uint32_t *rssi_u, rt_uint16_t n_ok,
                        struct cmt_detect_result *r)
{
    rt_uint32_t widths[DET_EDGE_MAX];
    rt_uint16_t n = 0u;
    rt_uint16_t i;
    rt_uint32_t med, lo, hi;
    rt_uint32_t gap = 0u, split = 0u, total, low_n, high_n, low_span, high_span;
    rt_uint64_t sum = 0;
    rt_uint32_t dev_sum = 0;

    /* 分位起伏：排序后剔除首尾各 10% 离群样本，避免芯片未锁定时偶发的
     * 极低 RSSI 码值把 max-min 撑到 100dB+ 造成假 OOK；真实 OOK 的
     * 有载波/无载波各占约半数样本，不会被剔除掉。 */
    if (n_ok >= DET_RSSI_MIN_SAMPLES) {
        sort_u32(rssi_u, (rt_uint16_t)n_ok);
        lo = n_ok / DET_SPAN_TRIM_PCT;
        hi = n_ok - 1u - lo;
        r->rssi_max  = (rt_int32_t)rssi_u[hi] - 128;
        r->rssi_min  = (rt_int32_t)rssi_u[lo] - 128;
        r->rssi_span = (rt_int32_t)(rssi_u[hi] - rssi_u[lo]);
        if (r->rssi_span > DET_RSSI_SPAN_MAX_DBM) r->rssi_span = 0;  /* 异常兜底 */

        /* RSSI 双峰检测：排序后最大相邻间隙作为「有载波/无载波」分界。
         * OOK/ASK 幅度键控呈高低双峰且两簇紧致；FSK 恒包络呈单峰；
         * 芯片未锁定/噪声尖峰造成的假起伏是连续斜坡或孤立点，簇内跨度大，
         * 会被下面三个约束挡掉，比单看 p10/p90 span 抗干扰得多。 */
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
        if (gap >= (rt_uint32_t)DET_BIMODAL_GAP_DBM &&
            low_n * 100u  >= DET_BIMODAL_MIN_PCT * total &&
            high_n * 100u >= DET_BIMODAL_MIN_PCT * total &&
            low_span  <= DET_BIMODAL_CLUSTER_DBM &&
            high_span <= DET_BIMODAL_CLUSTER_DBM) {
            r->bimodal = 1u;
        }
    } else {
        r->rssi_max  = -128;
        r->rssi_min  = -128;
        r->rssi_span = 0;
    }
    r->baud = 0u;
    r->width_us = 0u;
    r->jitter_pct = 100u;

    while (det_edge_count(ch) > 0u && n < DET_EDGE_MAX) {
        rt_uint32_t w = g_det_edges[ch][g_det_rd[ch]].width_us;
        g_det_rd[ch] = (rt_uint16_t)((g_det_rd[ch] + 1u) & DET_EDGE_MASK);
        if (w >= DET_BAUD_MIN_US && w <= DET_BAUD_MAX_US) {
            widths[n++] = w;
        }
    }
    r->edges = n;
    if (n < 2u) return;

    sort_u32(widths, n);
    med = widths[n / 2u];
    for (i = 0u; i < n; i++) sum += widths[i];
    for (i = 0u; i < n; i++) {
        rt_int32_t d = (rt_int32_t)widths[i] - (rt_int32_t)med;
        dev_sum += (rt_uint32_t)(d < 0 ? -d : d);
    }
    if (med > 0u) {
        r->jitter_pct = (rt_uint32_t)((dev_sum * 100u) / ((rt_uint64_t)n * med));
        r->baud = 1000000u / med;   /* NRZ: 1 bit ≈ 1 个边沿间隔 */
    }
    r->width_us = med;
}

/* 驻留窗超过 RSSI 统计数组长度时，按 step(ms) 等间隔抽样，
 * 使任意长的驻留都能覆盖整个窗口而不溢出数组。
 * DOUT 边沿由 PIN 中断在整个驻留窗内持续累积，不参与抽样。 */
static rt_uint32_t det_rssi_step(rt_uint32_t dwell_ms)
{
    rt_uint32_t step = (dwell_ms + DET_SAMPLE_CNT - 1u) / DET_SAMPLE_CNT;
    return step ? step : 1u;
}

/* 采集 dwell_ms 的 RSSI 起伏 + 统计 DOUT 脉宽（中位数/抖动/估计波特率）
 * dwell_ms 来自 cmt_detect_get_dwell()，可大于 DET_SAMPLE_CNT。 */
static void det_sample(rt_int32_t ch, rt_uint32_t dwell_ms, struct cmt_detect_result *r)
{
    rt_uint32_t rssi_u[DET_SAMPLE_CNT];
    rt_uint16_t n_ok = 0u;
    rt_uint32_t s, step = det_rssi_step(dwell_ms);

    r->rssi_gap = 0;
    r->low_pct = 0u;
    r->bimodal = 0u;
    r->conf = 0u;
    r->ask_score = 0u;
    r->fsk_score = 0u;
    r->why = "none";

    det_edge_clear(ch);
    for (s = 0u; s < dwell_ms; s++) {
        int dbm;
        if ((s % step) == 0u && det_read_rssi(ch, &dbm) == RT_EOK &&
            n_ok < DET_SAMPLE_CNT) {
            rssi_u[n_ok++] = (rt_uint32_t)(dbm + 128);  /* 偏移成正数以便复用 sort_u32 */
        }
        rt_thread_mdelay(1u);
    }
    det_analyze(ch, rssi_u, n_ok, r);
}

/* 解调质量评分：能解出稳定码流才得分，抖动越小、边沿越多分越高 */
static rt_uint32_t det_score(const struct cmt_detect_result *r)
{
    if (r->edges < 8u || r->jitter_pct >= 35u || r->baud == 0u) return 0u;
    return (100u - r->jitter_pct) + (r->edges > 64u ? 64u : r->edges);
}

/* 分级取证判别调制，并写回置信度与依据（供上位机复核）：
 *   ① RSSI 双峰        —— OOK 强特征，不依赖 bank 数量，置信度最高
 *   ② 双 bank 对照     —— 同频点 ASK/FSK 仅 CMT/DataRate/Tx 不同，
 *                          哪套解出稳定码流即为该调制
 *   ③ 得分差 / 恒包络  —— 两套都有码流时比得分；低起伏 + 稳定码流 = FSK
 *   ④ 弱证据兜底       —— 大 span、ASK-bank 名、无码流 CW
 * 注意：DOUT 脉宽/波特率只能证明「有数字码流」，不能区分 OOK 与 FSK。 */
static const char *det_classify(struct cmt_detect_result *r,
                                const char *bank_mod, rt_uint32_t score)
{
    rt_bool_t ask_only = (r->ask_score > 0u && r->fsk_score == 0u);
    rt_bool_t fsk_only = (r->fsk_score > 0u && r->ask_score == 0u);

    r->conf = 0u;
    r->why = "no_evidence";

    /* ① 幅度双峰：OOK/ASK 的直接物理证据 */
    if (r->bimodal) {
        r->conf = (rt_uint8_t)(75u + (rt_uint32_t)(r->rssi_gap > 15 ? 15 : r->rssi_gap));
        if (r->conf > 95u) r->conf = 95u;
        r->why = "rssi_bimodal";
        return "OOK";
    }
    /* ② 双 bank 对照：只有一套解出稳定码流 */
    if (ask_only) {
        r->conf = 85u; r->why = "ask_bank_only"; return "OOK";
    }
    if (fsk_only) {
        r->conf = 85u; r->why = "fsk_bank_only"; return "FSK";
    }
    /* ③ 两套都有码流：看得分差，再由起伏兜底 */
    if (r->ask_score > 0u && r->fsk_score > 0u) {
        if (r->ask_score > r->fsk_score + 20u) {
            r->conf = 70u; r->why = "ask_score_win"; return "OOK";
        }
        if (r->fsk_score > r->ask_score + 20u) {
            r->conf = 70u; r->why = "fsk_score_win"; return "FSK";
        }
    }
    /* ④ 单 bank 频段 / 特征不足时的弱证据 */
    if (r->rssi_span >= DET_OOK_SPAN_DBM) {
        r->conf = 55u; r->why = "wide_span"; return "OOK";
    }
    if (score > 0u && r->rssi_span <= DET_FSK_SPAN_DBM) {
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

/* 上报一条检测结果。
 * 固件只上报 DOUT 原始脉宽中位数 width（以及 edges/jitter 等观测量），
 * 不上报 baud：码元速率由上位机按 1e6/width 估算，避免两端各推一次、
 * 且上位机可随时改估算口径而无需重新烧固件。内部 r->baud 仅供 det_score 判分。 */
static void det_report_result(const struct cmt_detect_result *r,
                              const char *mod_str, const char *bank_str)
{
    char line[320];
    rt_snprintf(line, sizeof line,
        "{\"ev\":\"rf\",\"band\":\"%s\",\"freq\":%u,\"rssi\":%d,"
        "\"mod\":\"%s\",\"bank\":\"%s\",\"width\":%u,"
        "\"jitter\":%u,\"edges\":%u,\"span\":%d,\"chnl\":%u,"
        "\"gap\":%d,\"low\":%u,\"ask\":%u,\"fsk\":%u,\"conf\":%u,\"why\":\"%s\"}",
        r->band, (unsigned)r->freq_hz, (int)r->rssi_dbm,
        mod_str ? mod_str : "NONE", bank_str ? bank_str : "",
        (unsigned)r->width_us,
        (unsigned)r->jitter_pct, (unsigned)r->edges, (int)r->rssi_span,
        (unsigned)r->chnl, (int)r->rssi_gap, (unsigned)r->low_pct,
        (unsigned)r->ask_score, (unsigned)r->fsk_score,
        (unsigned)r->conf, r->why ? r->why : "");
    uart1_json_send(line);
}

static const struct cmt_bank_set *det_try_profiles(
    rt_int32_t ch, rt_int32_t idx, rt_uint16_t chnl, rt_uint16_t report_chnl,
    rt_int32_t base_dbm, rt_int32_t *found);

/* 扫描单个有效频段 */
static void det_scan_band(rt_int32_t ch, rt_int32_t idx,
                          rt_int32_t *found, rt_int32_t *scanned)
{
    const struct cmt_band_cfg *b = &g_bands[idx];
    const struct cmt_bank_set *scan_bs;
    const rt_uint32_t step_coarse = CMT_FREQ_STEP_HZ * DET_COARSE_OFS;
    rt_uint16_t max_ch, c;
    int best_dbm = -128;
    rt_uint16_t best_coarse_ch = 0u;
    rt_uint16_t best_fine_ch = 0u;
    struct cmt_detect_result r;
    rt_uint32_t dwell = (rt_uint32_t)cmt_detect_get_dwell();

    if (b->profile_num == 0u || !b->profiles[0]) return;

    (*scanned)++;
    scan_bs = b->profiles[0];

    /* 精确 RFPDK 频点（span<=100kHz）：整组写 bank 后定点驻留采样，
     * 不跳频（避免脱离 RFPDK 的 AFC_OVF_TH 失配）；驻留时长运行时可调 */
    if ((b->hi_hz - b->base_hz) <= DET_EXACT_SPAN_HZ) {
        int dbm = -128;
        rt_uint32_t t;
        det_apply_bank(ch, scan_bs, DET_FINE_OFS, 0u);   /* OFS=1, CHNL=0 -> 基础频点 */
        for (t = 0u; t < dwell; t++) {
            int v = -128;
            det_read_rssi(ch, &v);
            if (v > dbm) dbm = v;
            rt_thread_mdelay(1u);
        }
        best_dbm = dbm;
        best_fine_ch = 0u;
    } else {
        /* 宽频段（如 315M）：按 AN197 规范跳频粗扫 + 精扫 */
        if (det_apply_bank(ch, scan_bs, DET_COARSE_OFS, 0u) != RT_EOK) return;

        max_ch = (rt_uint16_t)((b->hi_hz - b->base_hz) / step_coarse);
        if (max_ch > 255u) max_ch = 255u;
        for (c = 0u; c <= max_ch; c++) {
            int dbm = det_probe_channel(ch, DET_COARSE_OFS, c, DET_COARSE_WAIT_MS);
            if (dbm > best_dbm) {
                best_dbm = dbm;
                best_coarse_ch = c;
            }
        }

        if (best_dbm >= g_rssi_thr) {
            /* 精扫：粗扫峰附近 ±4 个 2.5kHz 细步(±10kHz)，避免跨到相邻 RFPDK 频点 */
            rt_int32_t center = (rt_int32_t)best_coarse_ch * (rt_int32_t)DET_COARSE_OFS;
            rt_int32_t lo = center - 4;
            rt_int32_t hi = center + 4;
            rt_int32_t k;
            if (lo < 0) lo = 0;
            if (hi > 255) hi = 255;
            best_dbm = -128;
            best_fine_ch = 0u;
            for (k = lo; k <= hi; k++) {
                int dbm = det_probe_channel(ch, DET_FINE_OFS, (rt_uint16_t)k,
                                            DET_FINE_WAIT_MS);
                if (dbm > best_dbm) {
                    best_dbm = dbm;
                    best_fine_ch = (rt_uint16_t)k;
                }
            }
        }
    }

    if (best_dbm < g_rssi_thr) {
        /* 仅首轮上报无信号帧，便于界面显示"该频段无信号"，多轮时不刷屏 */
        if (!g_report_none) return;
        rt_memset(&r, 0, sizeof r);
        r.found = RT_FALSE;
        r.band_idx = idx;
        rt_snprintf(r.band, sizeof r.band, "%s", b->name);
        r.freq_hz = b->base_hz + (rt_uint32_t)best_fine_ch * CMT_FREQ_STEP_HZ * DET_FINE_OFS;
        r.rssi_dbm = best_dbm;
        r.rssi_max = best_dbm;
        r.rssi_min = -128;
        r.rssi_span = 0;
        det_report_result(&r, "NONE", "");
        return;
    }

    /* 峰值频点逐套 bank 试解调 + 综合取证（扫描/细分统一路径） */
    det_try_profiles(ch, idx, best_fine_ch, 0u, best_dbm, found);
}

/* 在给定频点(ch, chnl)对该频段所有 bank 逐套试解调，综合取证并上报一条 ev=rf。
 * 返回得分最高的 bank，供调用方把芯片驻留在最优接收配置上。
 * 关键改进：
 *   - 双 bank 对照（ASK 分 vs FSK 分）与 RSSI 特征不再依赖单次采样：
 *     RSSI 是物理层观测量，跨 bank 取「双峰 OR、gap/span 取最大」，
 *     避免 best_try 恰好选中没抓到突发的那次而丢失证据；
 *   - 扫描与细分共用此函数，判别能力一致。 */
static const struct cmt_bank_set *det_try_profiles(
    rt_int32_t ch, rt_int32_t idx, rt_uint16_t chnl, rt_uint16_t report_chnl,
    rt_int32_t base_dbm, rt_int32_t *found)
{
    const struct cmt_band_cfg *b = &g_bands[idx];
    struct cmt_detect_result r, best_try;
    const struct cmt_bank_set *best_bs = b->profiles[0];
    const char *best_mod = "NONE";
    rt_uint32_t dwell = (rt_uint32_t)cmt_detect_get_dwell();
    rt_uint32_t best_score = 0u, ask_score = 0u, fsk_score = 0u;
    rt_bool_t any_bimodal = RT_FALSE;
    rt_int32_t max_gap = 0, max_span = 0;
    rt_uint8_t bimodal_low_pct = 0u;
    int p;

    rt_memset(&best_try, 0, sizeof best_try);
    for (p = 0; p < (int)b->profile_num && p < CMT_DETECT_MAX_PROFILES; p++) {
        const struct cmt_bank_set *bs = b->profiles[p];
        rt_uint32_t score;
        if (!bs) continue;

        det_apply_bank(ch, bs, DET_FINE_OFS, chnl);
        rt_memset(&r, 0, sizeof r);
        det_sample(ch, dwell, &r);
        score = det_score(&r);
        /* 同频点 ASK/FSK 两套 bank 分别记分，用于「双 bank 对照」取证 */
        if (bs->mod_name && bs->mod_name[0] == 'A') {
            if (score > ask_score) ask_score = score;
        } else if (bs->mod_name && bs->mod_name[0] == 'F') {
            if (score > fsk_score) fsk_score = score;
        }
        /* 跨 bank 综合 RSSI 物理层特征 */
        if (r.bimodal && !any_bimodal) {
            any_bimodal = RT_TRUE;
            bimodal_low_pct = r.low_pct;
        }
        if (r.rssi_gap > max_gap) max_gap = r.rssi_gap;
        if (r.rssi_span > max_span) max_span = r.rssi_span;

        /* 优先取能解出稳定码流的配置；都不稳定时取 RSSI 起伏最大的一次 */
        if (score > best_score ||
            (score == 0u && r.rssi_span > best_try.rssi_span)) {
            best_score = score;
            best_try = r;
            best_mod = bs->mod_name;
            best_bs = bs;
        }
    }

    r = best_try;
    r.found = RT_TRUE;
    r.band_idx = idx;
    rt_snprintf(r.band, sizeof r.band, "%s", b->name);
    r.freq_hz = b->base_hz + (rt_uint32_t)chnl * CMT_FREQ_STEP_HZ * DET_FINE_OFS;
    r.rssi_dbm = base_dbm;
    r.chnl = report_chnl;
    r.ask_score = ask_score;
    r.fsk_score = fsk_score;
    r.bimodal = any_bimodal ? 1u : 0u;
    r.low_pct = bimodal_low_pct;
    if (max_gap > r.rssi_gap) r.rssi_gap = max_gap;
    if (max_span > r.rssi_span) r.rssi_span = max_span;
    {
        const char *mod_str = det_classify(&r, best_mod, best_score);
        det_report_result(&r, mod_str, best_mod);
    }
    if (found) (*found)++;
    return best_bs;
}

/* 选中频点细分：以 RFPDK 基准频点为起点，按 2.5kHz/步向上逐点驻留
 * cmt_detect_get_dwell() 采 RSSI 峰值，取最强 FH_CHANNEL 作为最精准频点，
 * 在该点整组重配 bank 并驻留 RX（细分结束后芯片保持在该频点）。
 * AN197: FREQ = 基础频点 + 2.5kHz × FH_OFFSET × FH_CHANNEL（无符号，只能向上偏）。 */
static void det_refine_band(rt_int32_t ch, rt_int32_t idx, rt_int32_t profile,
                            rt_int32_t *found)
{
    const struct cmt_band_cfg *b = &g_bands[idx];
    const struct cmt_bank_set *bs;
    struct cmt_detect_result r;
    rt_uint32_t offset_hz;
    rt_uint32_t dwell = (rt_uint32_t)cmt_detect_get_dwell();
    rt_uint16_t c, best_ch = 0u;
    int best_dbm = -128, dbm;
    char line[192];

    if (b->profile_num == 0u || !b->profiles[0]) return;
    if (profile < 0 || profile >= (int)b->profile_num) profile = 0;
    bs = b->profiles[profile];
    if (!bs) return;

    /* 先整组写入选中频段的 RFPDK 6-bank 并进 RX；det_probe_channel 只改
     * FH_OFS/FH_CHNL，不重配 bank，否则会沿用上次扫描残留的频率区。 */
    det_apply_bank(ch, bs, DET_FINE_OFS, 0u);

    for (c = 0u; c <= DET_REFINE_STEPS; c++) {
        dbm = det_probe_channel(ch, DET_FINE_OFS, c, dwell);
        if (dbm > best_dbm) { best_dbm = dbm; best_ch = c; }
    }

    offset_hz = (rt_uint32_t)best_ch * CMT_FREQ_STEP_HZ * DET_FINE_OFS;
    rt_snprintf(line, sizeof line,
        "{\"ev\":\"rf_refine\",\"band\":\"%s\",\"base\":%u,\"chnl\":%u,"
        "\"offset\":%u,\"freq\":%u,\"rssi\":%d,\"steps\":%u,\"dwell\":%u}",
        b->name, (unsigned)b->base_hz, (unsigned)best_ch, (unsigned)offset_hz,
        (unsigned)(b->base_hz + offset_hz), best_dbm,
        (unsigned)DET_REFINE_STEPS, (unsigned)dwell);
    uart1_json_send(line);

    if (best_dbm >= g_rssi_thr) {
        /* 在精准频点对该频段所有 bank 逐套试解调 + 综合取证（与扫描同一路径），
         * 最后把芯片驻留在得分最高的 bank + 精准频点上 */
        const struct cmt_bank_set *best_bs =
            det_try_profiles(ch, idx, best_ch, best_ch, best_dbm, found);
        det_apply_bank(ch, best_bs, DET_FINE_OFS, best_ch);
    } else {
        rt_memset(&r, 0, sizeof r);
        r.band_idx = idx;
        rt_snprintf(r.band, sizeof r.band, "%s", b->name);
        r.freq_hz  = b->base_hz + offset_hz;
        r.rssi_dbm = best_dbm;
        r.chnl     = best_ch;
        r.found    = RT_FALSE;
        det_report_result(&r, "NONE", bs->mod_name);
    }
}

/* 三通道分频点守望 + 码流交叉确认：
 * 通道 0/1/2 分别整组写入 band0/1/2（各自 profiles[0]）并同时驻留 RX，
 * 在同一个驻留窗内并行采三路 RSSI + DOUT 边沿，逐路评分。
 * 交叉确认核心：只有解出稳定码流(score>0)的通道才算真命中；RSSI 强但
 * 无稳定码流的通道是邻道泄漏/失谐干扰，用来拆掉「一串相邻频点都命中」。 */
static void det_watch(int b0, int b1, int b2)
{
    static rt_uint32_t rssi_buf[CMT_CH_NUM][DET_SAMPLE_CNT];
    int bands[CMT_CH_NUM] = { b0, b1, b2 };
    struct cmt_detect_result r[CMT_CH_NUM];
    rt_uint16_t n_ok[CMT_CH_NUM] = { 0u, 0u, 0u };
    const struct cmt_bank_set *bs[CMT_CH_NUM] = { RT_NULL, RT_NULL, RT_NULL };
    rt_uint32_t score[CMT_CH_NUM] = { 0u, 0u, 0u };
    rt_uint32_t dwell = (rt_uint32_t)cmt_detect_get_dwell();
    rt_uint32_t s, step = det_rssi_step(dwell);
    rt_uint16_t k;
    rt_int32_t i;
    rt_int32_t winner = -1, best_carrier = -1;
    rt_uint32_t best_score = 0u;
    int best_dbm = -128;
    char line[320];

    /* 逐路整组写 bank 并进 RX（互不干扰：各路独立 CS/FCS/DOUT） */
    for (i = 0; i < (int)CMT_CH_NUM; i++) {
        const struct cmt_band_cfg *b;
        rt_memset(&r[i], 0, sizeof r[i]);
        if (bands[i] < 0 || bands[i] >= (int)CMT_DETECT_BAND_NUM) continue;
        b = &g_bands[bands[i]];
        if (b->profile_num == 0u || !b->profiles[0]) continue;
        bs[i] = b->profiles[0];
        det_apply_bank(i, bs[i], DET_FINE_OFS, 0u);
    }

    /* 三路均进 RX 后，清空边沿缓冲，开始统一驻留窗 */
    det_edge_clear_all();
    rt_memset(rssi_buf, 0, sizeof rssi_buf);
    for (s = 0u; s < dwell; s++) {
        for (i = 0; i < (int)CMT_CH_NUM; i++) {
            int dbm;
            if (bs[i] && (s % step) == 0u &&
                det_read_rssi(i, &dbm) == RT_EOK &&
                n_ok[i] < DET_SAMPLE_CNT) {
                rssi_buf[i][n_ok[i]++] = (rt_uint32_t)(dbm + 128);
            }
        }
        rt_thread_mdelay(1u);
    }

    /* 逐路分析 RSSI 起伏/双峰 + DOUT 码流，并按码流稳定性交叉确认 */
    for (i = 0; i < (int)CMT_CH_NUM; i++) {
        const struct cmt_band_cfg *b;
        const char *mod_str, *bank_name;
        int peak = -128;

        if (!bs[i]) continue;
        b = &g_bands[bands[i]];
        det_analyze(i, rssi_buf[i], n_ok[i], &r[i]);
        score[i] = det_score(&r[i]);
        r[i].band_idx = bands[i];
        rt_snprintf(r[i].band, sizeof r[i].band, "%s", b->name);
        r[i].freq_hz = b->base_hz;
        r[i].chnl = 0u;
        r[i].found = (r[i].rssi_max >= g_rssi_thr) ? RT_TRUE : RT_FALSE;
        if (n_ok[i] > 0u) {
            peak = -128;
            for (k = 0u; k < n_ok[i]; k++) {
                int d = (int)rssi_buf[i][k] - 128;
                if (d > peak) peak = d;
            }
        }
        r[i].rssi_dbm = peak;
        bank_name = bs[i]->mod_name ? bs[i]->mod_name : "";
        mod_str = (peak >= g_rssi_thr)
                  ? det_classify(&r[i], bank_name, score[i]) : "NONE";

        /* 交叉确认：码流稳定分最高者为真实钥匙；无稳定码流时记最强载波供参考 */
        if (score[i] > best_score) {
            best_score = score[i];
            winner = i;
        }
        if (peak >= g_rssi_thr && peak > best_dbm) {
            best_dbm = peak;
            best_carrier = i;
        }

        rt_snprintf(line, sizeof line,
            "{\"ev\":\"rf_watch\",\"slot\":%d,\"ch\":%d,\"band\":\"%s\","
            "\"band_idx\":%d,\"freq\":%u,\"rssi\":%d,\"span\":%d,"
            "\"mod\":\"%s\",\"bank\":\"%s\",\"width\":%u,\"edges\":%u,"
            "\"jitter\":%u,\"score\":%u,\"stream_ok\":%d,\"conf\":%u,\"why\":\"%s\"}",
            i, i, r[i].band, bands[i], (unsigned)r[i].freq_hz, peak,
            (int)r[i].rssi_span, mod_str, bank_name,
            (unsigned)r[i].width_us, (unsigned)r[i].edges,
            (unsigned)r[i].jitter_pct, (unsigned)score[i],
            score[i] > 0u ? 1 : 0, (unsigned)r[i].conf,
            r[i].why ? r[i].why : "");
        uart1_json_send(line);
    }

    /* 汇总：唯一真命中=winner；若三路都无稳定码流，winner=-1 */
    if (winner >= 0) {
        rt_snprintf(line, sizeof line,
            "{\"ev\":\"rf_watch_done\",\"winner\":%d,\"ch\":%d,"
            "\"band_idx\":%d,\"band\":\"%s\",\"freq\":%u,\"rssi\":%d,"
            "\"score\":%u,\"carrier\":%d,\"dwell\":%u,\"thr\":%d}",
            winner, winner, bands[winner], g_bands[bands[winner]].name,
            (unsigned)g_bands[bands[winner]].base_hz,
            (int)r[winner].rssi_dbm, (unsigned)score[winner],
            best_carrier, (unsigned)dwell, cmt_detect_get_threshold());
    } else {
        rt_snprintf(line, sizeof line,
            "{\"ev\":\"rf_watch_done\",\"winner\":-1,\"ch\":-1,"
            "\"band_idx\":-1,\"band\":\"\",\"freq\":0,\"rssi\":%d,"
            "\"score\":0,\"carrier\":%d,\"dwell\":%u,\"thr\":%d}",
            best_dbm, best_carrier, (unsigned)dwell, cmt_detect_get_threshold());
    }
    uart1_json_send(line);
}

/* 后台扫描线程 */
static void det_thread_entry(void *param)
{
    rt_int32_t ch, band_req, rounds, r, mode, prof;
    rt_int32_t found = 0, scanned = 0, skipped = 0;
    char line[128];

    while (1) {
        if (rt_sem_take(g_start_sem, RT_WAITING_FOREVER) != RT_EOK) continue;

        ch = g_ch;
        band_req = g_band_req;
        rounds = g_rounds > 0 ? g_rounds : 1;
        mode = g_mode;
        prof = g_profile;
        found = 0; scanned = 0; skipped = 0;
        det_edge_clear_all();

        if (mode == 2) {
            /* 三通道分频点守望 + 码流交叉确认 */
            det_watch(g_watch_b[0], g_watch_b[1], g_watch_b[2]);
            scanned = CMT_CH_NUM;
        } else if (mode == 1) {
            /* 选中频点细分找最精准频点 */
            if (band_req >= 0 && band_req < (int)CMT_DETECT_BAND_NUM &&
                g_bands[band_req].profile_num > 0u && g_bands[band_req].profiles[0]) {
                det_refine_band(ch, band_req, prof, &found);
                scanned = 1;
            }
        } else {
        for (r = 0; r < rounds; r++) {
            rt_int32_t round_found = 0;
            g_report_none = (r == 0) ? RT_TRUE : RT_FALSE;
            det_edge_clear_all();
            for (rt_int32_t i = 0; i < (rt_int32_t)CMT_DETECT_BAND_NUM; i++) {
                if (band_req >= 0 && i != band_req) continue;
                if (g_bands[i].profile_num == 0u || !g_bands[i].profiles[0]) {
                    if (r == 0) skipped++;
                    continue;
                }
                det_scan_band(ch, i, &round_found, &scanned);
            }
            found += round_found;
            if (round_found > 0) break;   /* 命中即提前结束 */
        }
        }

        rt_snprintf(line, sizeof line,
            "{\"ev\":\"rf_done\",\"found\":%d,\"scanned\":%d,\"skipped\":%d,\"thr\":%d,\"dwell\":%u,\"mode\":%d}",
            (int)found, (int)scanned, (int)skipped,
            cmt_detect_get_threshold(), (unsigned)cmt_detect_get_dwell(), (int)mode);
        uart1_json_send(line);
        g_busy = RT_FALSE;
    }
}

int cmt_detect_start(int ch, int band_idx, int rounds)
{
    if (!g_start_sem || g_busy) return -RT_EBUSY;
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (band_idx >= (int)CMT_DETECT_BAND_NUM) return -RT_EINVAL;

    g_ch = ch;
    g_band_req = band_idx;
    g_rounds = rounds > 0 ? rounds : 1;
    g_mode = 0;
    g_busy = RT_TRUE;
    rt_sem_release(g_start_sem);
    return RT_EOK;
}

int cmt_detect_refine(int ch, int band_idx, int profile)
{
    if (!g_start_sem || g_busy) return -RT_EBUSY;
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

int cmt_detect_watch(int band0, int band1, int band2)
{
    if (!g_start_sem || g_busy) return -RT_EBUSY;
    if ((band0 >= (int)CMT_DETECT_BAND_NUM) ||
        (band1 >= (int)CMT_DETECT_BAND_NUM) ||
        (band2 >= (int)CMT_DETECT_BAND_NUM)) return -RT_EINVAL;
    /* 至少一路是有效频段 */
    if (band0 < 0 && band1 < 0 && band2 < 0) return -RT_EINVAL;

    g_watch_b[0] = band0;
    g_watch_b[1] = band1;
    g_watch_b[2] = band2;
    g_mode = 2;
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

/* 选中命中频段 -> 配置到指定通道：整组写 6-bank 并驻留 RX */
int cmt_detect_apply_band(int ch, int band_idx, int profile)
{
    const struct cmt_band_cfg *b;
    const struct cmt_bank_set *bs;

    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (band_idx < 0 || band_idx >= (int)CMT_DETECT_BAND_NUM) return -RT_EINVAL;
    if (g_busy) return -RT_EBUSY;
    b = &g_bands[band_idx];
    if (b->profile_num == 0u || !b->profiles[0]) return -RT_EINVAL;
    if (profile < 0) profile = 0;
    if (profile >= (int)b->profile_num) return -RT_EINVAL;
    bs = b->profiles[profile];
    if (!bs) return -RT_EINVAL;

    return det_apply_bank(ch, bs, DET_FINE_OFS, 0u);
}

int cmt_detect_read_rssi(int ch, int *dbm)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM || !dbm) return -RT_EINVAL;
    return det_read_rssi(ch, dbm);
}

/* 连续采样 ms 毫秒 RSSI，返回峰值/均值/谷值，用于实板确认底噪、选门限 */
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
        if (det_read_rssi(ch, &v) != RT_EOK) {   /* 跳过无效读数，不拉偏峰/均/谷 */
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

/* 每频点驻留时间(ms)：默认 200ms，扫描/细分/守望共用，运行时可调。
 * 有效范围 DET_DWELL_MIN_MS..DET_DWELL_MAX_MS(1..5000)，越界返回 -RT_EINVAL 且不修改。 */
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

const struct cmt_band_cfg *cmt_detect_get_band(int idx)
{
    if (idx < 0 || idx >= (int)CMT_DETECT_BAND_NUM) return RT_NULL;
    return &g_bands[idx];
}

void cmt_detect_dump_bands(void)
{
    rt_kprintf("CMT detect bands (%u), channels=%d, thr=%d dBm, dwell=%dms:\n",
               (unsigned)CMT_DETECT_BAND_NUM, (int)CMT_CH_NUM,
               cmt_detect_get_threshold(), cmt_detect_get_dwell());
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

    g_start_sem = rt_sem_create("cmt_det", 0, RT_IPC_FLAG_FIFO);
    if (!g_start_sem) return -RT_ERROR;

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
    int ch = 0, band = -1, rounds = 1;
    int ret;

    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) band = atoi(argv[2]);
    if (argc > 3) rounds = atoi(argv[3]);
    ret = cmt_detect_start(ch, band, rounds);
    if (ret == RT_EOK) {
        rt_kprintf("cmt_scan started (ch=%d, band=%d, rounds=%d)\n", ch, band, rounds);
    } else {
        rt_kprintf("cmt_scan failed: %d\n", ret);
    }
}
MSH_CMD_EXPORT(cmt_scan, scan RF key bands: cmt_scan [ch] [band_idx|-1] [rounds]);

static void cmt_refine(int argc, char **argv)
{
    int ch = 0, band = 0, profile = -1;
    int ret;

    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) band = atoi(argv[2]);
    if (argc > 3) profile = atoi(argv[3]);
    ret = cmt_detect_refine(ch, band, profile);
    if (ret == RT_EOK) {
        rt_kprintf("cmt_refine started (ch=%d, band=%d, profile=%d, "
                   "steps=%u, dwell=%dms)\n",
                   ch, band, profile,
                   (unsigned)DET_REFINE_STEPS, cmt_detect_get_dwell());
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
    rt_kprintf("RSSI threshold = %d dBm (suggest -100..-90)\n",
               cmt_detect_get_threshold());
}
MSH_CMD_EXPORT(cmt_thr, get/set RSSI threshold in dBm: cmt_thr [-100..-90]);

static void cmt_dwell(int argc, char **argv)
{
    if (argc > 1) {
        int ms = atoi(argv[1]);
        if (cmt_detect_set_dwell(ms) != RT_EOK)
            rt_kprintf("cmt_dwell: out of range [%u..%u]ms\n",
                       (unsigned)DET_DWELL_MIN_MS, (unsigned)DET_DWELL_MAX_MS);
    }
    rt_kprintf("per-frequency dwell = %dms (default %ums)\n",
               cmt_detect_get_dwell(), (unsigned)DET_DWELL_DEFAULT_MS);
}
MSH_CMD_EXPORT(cmt_dwell, get/set per-frequency dwell ms: cmt_dwell [1..5000]);

static void cmt_apply(int argc, char **argv)
{
    int ch = 0, band = 0, profile = -1;
    int ret;
    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) band = atoi(argv[2]);
    if (argc > 3) profile = atoi(argv[3]);
    ret = cmt_detect_apply_band(ch, band, profile);
    if (ret == RT_EOK) {
        const struct cmt_band_cfg *b = cmt_detect_get_band(band);
        rt_kprintf("cmt_apply: ch=%d band=%d [%s] profile=%d ok\n",
                   ch, band, b ? b->name : "?", profile < 0 ? 0 : profile);
    } else {
        rt_kprintf("cmt_apply failed: %d\n", ret);
    }
}
MSH_CMD_EXPORT(cmt_apply, apply band config to channel: cmt_apply [ch] [band_idx] [profile]);

static void cmt_watch(int argc, char **argv)
{
    int b0 = -1, b1 = -1, b2 = -1;
    int ret;
    if (argc > 1) b0 = atoi(argv[1]);
    if (argc > 2) b1 = atoi(argv[2]);
    if (argc > 3) b2 = atoi(argv[3]);
    ret = cmt_detect_watch(b0, b1, b2);
    if (ret == RT_EOK)
        rt_kprintf("cmt_watch started (ch0=%d, ch1=%d, ch2=%d, dwell=%dms)\n",
                   b0, b1, b2, cmt_detect_get_dwell());
    else
        rt_kprintf("cmt_watch failed: %d\n", ret);
}
MSH_CMD_EXPORT(cmt_watch, 3-channel watch + stream cross-check: cmt_watch [b0] [b1] [b2]);
