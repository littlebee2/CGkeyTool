/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_baud.c - 独立 Manchester 波形波特率识别（未合并进现有扫描流程）
 *
 * 用法：打开功能后持续按遥控按键。模块在 4 组常见频率上细变频找载波
 * （或驻留指定频段），锁定后打开 DOUT 边沿采集，按曼彻斯特编码特征：
 *   相邻边沿间隔只落在短簇 T/2 与长簇 T(=2*T/2) 两个簇内
 * 反推 bit_us = 2*(T/2) = T，baud = 1000000 / bit_us。
 * 连续两次结果一致才上报 ev=baud，避免偶发噪声误报。
 *
 * 与 cmt_detect 的关系：完全独立命令/线程/事件，只使用其底层频段配置 helper
 * 与 cmt_on_edge() 的一行边沿钩子；两者互斥运行，互不干扰。
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <finsh.h>
#include <stdlib.h>
#include "cmt2300a_device.h"
#include "cmt_detect.h"
#include "cmt_baud.h"
#include "cmt_fastscan.h"
#include "uart1_json.h"

/* 与常见频率细变频锁定保持同一组频点 */
#define BAUD_COMMON_GROUP_NUM    4u
static const int g_baud_common[BAUD_COMMON_GROUP_NUM] = { 8, 6, 11, 0 }; /* 433.92 / 433.66 / 434.20 / 315.00 */
#define BAUD_REFINE_STEPS        16u     /* FH_CHANNEL 0..16 */
#define BAUD_FINE_OFS            1u
#define BAUD_MIN_US              10u     /* 毛刺滤除 */
#define BAUD_MAX_US              20000u  /* 帧间隔滤除 */
#define BAUD_CLUSTER_TOL_PCT     18u     /* 短/长簇容差 ±18% */
#define BAUD_GAP_FACTOR          8u      /* 帧间隔阈值 = 8*T */
#define BAUD_GAP_MIN_US          600u
#define BAUD_GAP_MAX_US          100000u
#define BAUD_INLIER_MIN_PCT      60u     /* 两簇内点率下限 */
#define BAUD_MIN_POINTS_PER_CLUSTER 4u
#define BAUD_MIN_RUN             6u      /* 连续规律相邻间隔数 */
#define BAUD_CONFIRM_TIMES       2u      /* 连续一致次数 */
#define BAUD_CAPTURE_MS          1000u   /* 每次锁定后采 DOUT 波形时长 */
#define BAUD_CAND_NUM            24u     /* 候选短脉宽个数 */
#define BAUD_EDGE_MAX            2048u
#define BAUD_EDGE_MASK           (BAUD_EDGE_MAX - 1u)
#define BAUD_STACK               6144u
#define BAUD_PRIO                17u
#define BAUD_THR_DEF             (-30)
#define BAUD_GROUP_MS_DEF        3000u

/* 常见遥控码元速率（±5% 内给出标准值参考） */
static const rt_uint32_t g_std_baud[] = {
    250u, 500u, 1000u, 1200u, 2000u, 2400u, 4800u, 9600u, 14400u, 19200u, 38400u
};

struct baud_result {
    rt_uint32_t baud;         /* 实测码元速率 bps */
    rt_uint32_t std_baud;     /* 最接近的标准波特率，容差外为 0 */
    rt_uint32_t bit_us;       /* 一个 bit 周期 T (us) */
    rt_uint32_t half_us;      /* 半位宽 T/2 (us) */
    rt_uint32_t short_us;     /* 短簇中位脉宽 */
    rt_uint32_t long_us;      /* 长簇中位脉宽 */
    rt_uint32_t cand_half_us; /* 未认定时给出的候选半位宽 */
    rt_uint16_t edges;        /* 有效脉宽数 */
    rt_uint16_t inlier_pct;   /* 落入短/长簇的比例 % */
    rt_uint16_t pairs;        /* 连续规律相邻间隔数 */
    rt_uint8_t  conf;         /* 置信度 0..99 */
    rt_uint8_t  found;        /* 1=确认曼彻斯特双簇 */
};

/* 边沿环形缓冲：解码线程经 cmt_on_edge 写，波特率线程读（SPSC） */
static struct {
    rt_uint32_t width[BAUD_EDGE_MAX];
    volatile rt_uint16_t wr;
    volatile rt_uint16_t rd;
} g_ring[CMT_CH_NUM];

/* 静态分析工作区，避免占线程栈 */
static rt_uint32_t g_widths[BAUD_EDGE_MAX];
static rt_uint32_t g_sorted[BAUD_EDGE_MAX];

static rt_sem_t           g_start_sem;
static volatile rt_bool_t g_on = RT_FALSE;
static volatile rt_bool_t g_stop = RT_FALSE;
static volatile rt_int32_t g_ch = 0;
static volatile rt_int32_t g_band = -1;   /* -1=自动轮转 4 组常见频率 */
static volatile rt_int32_t g_thr = BAUD_THR_DEF;
static volatile rt_uint32_t g_group_ms = BAUD_GROUP_MS_DEF;
static volatile rt_uint32_t g_last_baud = 0u;

static void baud_edge_clear(rt_int32_t ch)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return;
    g_ring[ch].rd = g_ring[ch].wr;
}

static rt_uint16_t baud_edge_count(rt_int32_t ch)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return 0u;
    return (rt_uint16_t)((g_ring[ch].wr - g_ring[ch].rd) & BAUD_EDGE_MASK);
}

/* 供 cmt_on_edge() 调用的钩子：只有识别开启且通道匹配时才记录 */
void cmt_baud_on_edge(rt_uint8_t ch, rt_uint32_t width_us)
{
    rt_uint16_t w, n;

    if (!g_on || (rt_int32_t)ch != g_ch) return;
    if (ch >= CMT_CH_NUM) return;
    if (width_us < BAUD_MIN_US || width_us > BAUD_MAX_US) return;

    w = g_ring[ch].wr;
    n = (rt_uint16_t)((w + 1u) & BAUD_EDGE_MASK);
    if (n != g_ring[ch].rd) {
        g_ring[ch].width[w] = width_us;
        g_ring[ch].wr = n;
    }
}

/* drain 到静态脉宽数组，累加到 *total */
static void baud_edge_drain(rt_int32_t ch, rt_uint16_t *total)
{
    rt_uint16_t n = *total;
    while (baud_edge_count(ch) > 0u && n < BAUD_EDGE_MAX) {
        g_widths[n++] = g_ring[ch].width[g_ring[ch].rd];
        g_ring[ch].rd = (rt_uint16_t)((g_ring[ch].rd + 1u) & BAUD_EDGE_MASK);
    }
    *total = n;
}

static void baud_sort(rt_uint32_t *a, rt_uint16_t n)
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

/* 在已排序数组中取 [lo,hi] 区间内的中位数与个数（区间连续，O(n)） */
static rt_bool_t baud_range_med(const rt_uint32_t *s, rt_uint16_t n,
                                rt_uint32_t lo, rt_uint32_t hi,
                                rt_uint32_t *med, rt_uint32_t *cnt)
{
    rt_uint16_t b = 0u, e = 0u;
    while (b < n && s[b] < lo) b++;
    e = b;
    while (e < n && s[e] <= hi) e++;
    if (e <= b) return RT_FALSE;
    *cnt = (rt_uint32_t)(e - b);
    *med = s[b + (rt_uint16_t)((e - b) / 2u)];
    return RT_TRUE;
}

static rt_uint32_t baud_std_of(rt_uint32_t bps)
{
    rt_uint32_t i;
    for (i = 0u; i < sizeof(g_std_baud) / sizeof(g_std_baud[0]); i++) {
        rt_uint32_t ref = g_std_baud[i];
        rt_uint32_t diff = (bps > ref) ? (bps - ref) : (ref - bps);
        if (diff * 100u <= ref * 5u) return ref;
    }
    return 0u;
}

/* 曼彻斯特双簇分析：短簇 = T/2，长簇 = T，相邻间隔只应落在两簇内 */
static void baud_analyze(const rt_uint32_t *src, rt_uint16_t n_src,
                         struct baud_result *out)
{
    rt_uint16_t n = 0u, i, step;
    rt_uint32_t h_seed, best_score = 0u;
    rt_uint32_t short_med = 0u, long_med = 0u, short_cnt = 0u, long_cnt = 0u;
    rt_uint16_t inlier = 0u, max_run = 0u, inlier_pct = 0u;
    rt_uint32_t bit_us;

    rt_memset(out, 0, sizeof *out);
    if (n_src < 8u) return;

    /* 原地过滤安全：n 始终 <= i，只删不增 */
    for (i = 0u; i < n_src; i++) {
        if (src[i] >= BAUD_MIN_US && src[i] <= BAUD_MAX_US)
            g_widths[n++] = src[i];
    }
    out->edges = n;
    if (n < 8u) return;

    for (i = 0u; i < n; i++) g_sorted[i] = g_widths[i];
    baud_sort(g_sorted, n);
    h_seed = g_sorted[n / 5u];   /* 20% 分位：接近短簇 T/2 */
    if (h_seed < BAUD_MIN_US) h_seed = BAUD_MIN_US;
    out->cand_half_us = h_seed;

    for (step = 0u; step < BAUD_CAND_NUM; step++) {
        rt_uint32_t h = (rt_uint32_t)(((rt_uint64_t)h_seed * (65u + step * 4u)) / 100u);
        rt_uint32_t sl, sh, ll, lh, gthr, sm, lm, sc, lc;
        rt_uint32_t score, med_ratio;
        rt_uint16_t cnt_in = 0u, cur = 0u, best_cur = 0u;

        if (h < BAUD_MIN_US) continue;
        sl = (h * (100u - BAUD_CLUSTER_TOL_PCT)) / 100u;
        sh = (h * (100u + BAUD_CLUSTER_TOL_PCT)) / 100u;
        ll = (2u * h * (100u - BAUD_CLUSTER_TOL_PCT)) / 100u;
        lh = (2u * h * (100u + BAUD_CLUSTER_TOL_PCT)) / 100u;
        if (!baud_range_med(g_sorted, n, sl, sh, &sm, &sc)) continue;
        if (!baud_range_med(g_sorted, n, ll, lh, &lm, &lc)) continue;
        if (sc < BAUD_MIN_POINTS_PER_CLUSTER || lc < BAUD_MIN_POINTS_PER_CLUSTER) continue;
        if (sm == 0u) continue;
        med_ratio = (lm * 100u) / sm;
        if (med_ratio < 175u || med_ratio > 225u) continue;

        gthr = 2u * h * BAUD_GAP_FACTOR;
        if (gthr < BAUD_GAP_MIN_US) gthr = BAUD_GAP_MIN_US;
        if (gthr > BAUD_GAP_MAX_US) gthr = BAUD_GAP_MAX_US;

        /* 按原始时间顺序统计连续落入双簇的相邻间隔；帧间隔跳过不打断 */
        for (i = 1u; i < n; i++) {
            rt_uint32_t v = g_widths[i];
            if ((v >= sl && v <= sh) || (v >= ll && v <= lh)) {
                cnt_in++;
                cur++;
                if (cur > best_cur) best_cur = cur;
            } else if (v <= gthr) {
                cur = 0u;
            }
        }
        if (cnt_in == 0u) continue;
        score = (rt_uint32_t)cnt_in * 200u / n
                + (best_cur > 40u ? 40u : best_cur) * 3u
                + 20u;
        if (score > best_score) {
            best_score = score;
            short_med = sm; long_med = lm; short_cnt = sc; long_cnt = lc;
            inlier = cnt_in; max_run = best_cur;
        }
    }

    if (best_score == 0u) return;
    inlier_pct = (rt_uint16_t)((inlier * 100u) / (n - 1u));
    out->cand_half_us = short_med;
    out->short_us = short_med;
    out->long_us = long_med;
    out->inlier_pct = inlier_pct;
    out->pairs = max_run;
    if (short_cnt < BAUD_MIN_POINTS_PER_CLUSTER ||
        long_cnt < BAUD_MIN_POINTS_PER_CLUSTER ||
        inlier_pct < BAUD_INLIER_MIN_PCT ||
        max_run < BAUD_MIN_RUN) {
        return;
    }

    /* T = 2*(T/2) = long_med，两者取均值抑制单簇抖动 */
    bit_us = (2u * short_med + long_med) / 2u;
    if (bit_us == 0u) return;
    out->half_us = short_med;
    out->bit_us = bit_us;
    out->baud = 1000000u / bit_us;
    out->std_baud = baud_std_of(out->baud);
    out->conf = (rt_uint8_t)((inlier_pct * 6u / 10u) +
                             (max_run > 40u ? 20u : max_run / 2u) +
                             (out->std_baud ? 10u : 0u));
    if (out->conf > 99u) out->conf = 99u;
    out->found = 1u;
}

static void baud_report(const char *ev, const struct baud_result *f,
                        rt_int32_t band_idx, const char *band_name,
                        rt_uint32_t freq_hz, rt_uint16_t chnl, int rssi)
{
    char line[384];
    rt_snprintf(line, sizeof line,
        "{\"ev\":\"%s\",\"ch\":%d,\"band\":\"%s\",\"band_idx\":%d,"
        "\"freq\":%u,\"chnl\":%u,\"rssi\":%d,\"baud\":%u,\"std\":%u,"
        "\"bit_us\":%u,\"half_us\":%u,\"short_us\":%u,\"long_us\":%u,"
        "\"edges\":%u,\"inlier\":%u,\"pairs\":%u,\"conf\":%u}",
        ev, (int)g_ch, band_name ? band_name : "", (int)band_idx,
        (unsigned)freq_hz, (unsigned)chnl, (int)rssi,
        (unsigned)f->baud, (unsigned)f->std_baud,
        (unsigned)f->bit_us, (unsigned)f->half_us,
        (unsigned)f->short_us, (unsigned)f->long_us,
        (unsigned)f->edges, (unsigned)f->inlier_pct,
        (unsigned)f->pairs, (unsigned)f->conf);
    uart1_json_send(line);
}

/* 细变频中密集读 RSSI，连续 2 次超门限即停在该点 */
static rt_bool_t baud_wait_hit(rt_int32_t ch, rt_uint32_t ms)
{
    rt_tick_t t0 = rt_tick_get();
    rt_uint32_t samples = 0u;
    int streak = 0;

    while ((rt_tick_get() - t0) < ms && !g_stop) {
        int dbm = -128;
        if (cmt_detect_read_rssi(ch, &dbm) == RT_EOK) {
            samples++;
            if (dbm > g_thr) {
                if (++streak >= 2) return RT_TRUE;
            } else {
                streak = 0;
            }
        }
        if ((samples & 31u) == 0u) rt_thread_yield();
    }
    return RT_FALSE;
}

/* 采 DOUT 波形 ms 毫秒并分析（周期 drain 防环形缓冲溢出） */
static void baud_capture_analyze(rt_int32_t ch, rt_uint32_t ms,
                                 struct baud_result *out)
{
    rt_tick_t t0 = rt_tick_get();
    rt_uint16_t total = 0u;

    rt_memset(out, 0, sizeof *out);
    baud_edge_clear(ch);
    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_TRUE);
    while ((rt_tick_get() - t0) < ms && !g_stop) {
        baud_edge_drain(ch, &total);
        if (total >= BAUD_EDGE_MAX - 64u) break;
        rt_thread_mdelay(2u);
    }
    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);
    baud_edge_drain(ch, &total);
    baud_analyze(g_widths, total, out);
}

static void baud_thread_entry(void *parameter)
{
    rt_int32_t ch, band_req;
    rt_uint32_t group_ms;
    rt_bool_t holding = RT_FALSE;
    rt_uint32_t stable_baud = 0u, confirm = 0u;
    rt_tick_t last_probe = 0u, last_keep = 0u;
    rt_int32_t cur_bidx = -1, cur_prof = -1;
    rt_uint32_t cur_freq = 0u;
    rt_uint16_t cur_chnl = 0u;
    int cur_rssi = -128;
    char line[256];

    (void)parameter;
    while (1) {
        rt_sem_take(g_start_sem, RT_WAITING_FOREVER);
        ch = g_ch;
        band_req = g_band;
        group_ms = g_group_ms;
        if (group_ms < 100u) group_ms = BAUD_GROUP_MS_DEF;
        g_stop = RT_FALSE;
        holding = RT_FALSE;
        stable_baud = 0u;
        confirm = 0u;
        cur_bidx = -1;
        cur_prof = -1;
        cur_freq = 0u;
        cur_chnl = 0u;
        cur_rssi = -128;
        baud_edge_clear(ch);

        rt_snprintf(line, sizeof line,
            "{\"ev\":\"baud_start\",\"ch\":%d,\"band\":%d,\"thr\":%d,\"group_ms\":%u}",
            (int)ch, (int)band_req, (int)g_thr, (unsigned)group_ms);
        uart1_json_send(line);

        while (!g_stop) {
            struct baud_result f;
            rt_uint32_t per_ms;

            if (holding) {
                /* 已识别：保持监听，定期上报在线确认，不刷屏 */
                if ((rt_tick_get() - last_keep) >= RT_TICK_PER_SECOND * 5u) {
                    last_keep = rt_tick_get();
                    baud_edge_clear(ch);
                    rt_snprintf(line, sizeof line,
                        "{\"ev\":\"baud_keep\",\"ch\":%d,\"baud\":%u}",
                        (int)ch, (unsigned)g_last_baud);
                    uart1_json_send(line);
                }
                rt_thread_mdelay(200u);
                continue;
            }

            if (band_req == -2) {
                /* 当前通道驻留模式：不换频、不写 bank，直接采 DOUT 波形；
                 * 若已由上位机 cmt_freq 配置过频率，则上报实际频点便于对照 */
                cmt_detect_read_rssi(ch, &cur_rssi);
                baud_capture_analyze(ch, BAUD_CAPTURE_MS, &f);
                cur_bidx = cmt_detect_get_applied_band();
                cur_freq = cmt_detect_get_applied_freq();
                cur_chnl = cmt_detect_get_applied_chnl();
            } else if (band_req >= 0) {
                /* 指定频段模式：保持驻留，反复采集波形 */
                const struct cmt_band_cfg *b = cmt_detect_get_band(band_req);
                if (!b || b->profile_num == 0u || !b->profiles[0]) break;
                if (cur_bidx != band_req || cur_prof != 0) {
                    if (cmt_detect_tune_band(ch, band_req, 0, 0u, 0) != RT_EOK) break;
                    cur_bidx = band_req;
                    cur_prof = 0;
                    cur_freq = b->base_hz;
                    cur_chnl = 0u;
                }
                cmt_detect_read_rssi(ch, &cur_rssi);
                baud_capture_analyze(ch, BAUD_CAPTURE_MS, &f);
            } else {
                /* 自动模式：4 组常见频率细变频，RSSI 超门限即停并采波形 */
                rt_int32_t slot;
                rt_bool_t found_slot = RT_FALSE;

                for (slot = 0; slot < (rt_int32_t)BAUD_COMMON_GROUP_NUM && !g_stop; slot++) {
                    rt_int32_t bidx = g_baud_common[slot];
                    const struct cmt_band_cfg *b = cmt_detect_get_band(bidx);
                    rt_uint32_t c;
                    if (!b || b->profile_num == 0u || !b->profiles[0]) continue;
                    per_ms = group_ms / (BAUD_REFINE_STEPS + 1u);
                    if (per_ms < 5u) per_ms = 5u;

                    for (c = 0u; c <= BAUD_REFINE_STEPS && !g_stop; c++) {
                        rt_int32_t prof = 0;
                        if (b->profile_num > 1u && c > (BAUD_REFINE_STEPS / 2u) &&
                            b->profiles[1]) prof = 1;
                        if (cmt_detect_tune_band(ch, bidx, prof, (rt_uint16_t)c,
                                                 (cur_bidx == bidx && cur_prof == prof)) != RT_EOK)
                            break;
                        cur_bidx = bidx;
                        cur_prof = prof;
                        cur_chnl = (rt_uint16_t)c;
                        cur_freq = b->base_hz + c * CMT_FREQ_STEP_HZ * BAUD_FINE_OFS;
                        cmt_detect_read_rssi(ch, &cur_rssi);

                        if ((rt_tick_get() - last_probe) >= RT_TICK_PER_SECOND / 2u) {
                            last_probe = rt_tick_get();
                            rt_snprintf(line, sizeof line,
                                "{\"ev\":\"baud_probe\",\"ch\":%d,\"band\":\"%s\","
                                "\"band_idx\":%d,\"freq\":%u,\"chnl\":%u,\"rssi\":%d,"
                                "\"edges\":%u,\"cand_half_us\":%u}",
                                (int)ch, b->name, (int)bidx, (unsigned)cur_freq,
                                (unsigned)c, (int)cur_rssi,
                                (unsigned)baud_edge_count(ch), 0u);
                            uart1_json_send(line);
                        }

                        if (baud_wait_hit(ch, per_ms)) {
                            cmt_detect_read_rssi(ch, &cur_rssi);
                            baud_capture_analyze(ch, BAUD_CAPTURE_MS, &f);
                            found_slot = RT_TRUE;
                            break;
                        }
                    }
                    if (found_slot || g_stop) break;
                }
                if (!found_slot) {
                    rt_thread_mdelay(50u);
                    continue;
                }
            }

            /* 连续 BAUD_CONFIRM_TIMES 次偏差 <=5% 才认定波特率 */
            if (f.found) {
                rt_bool_t same = RT_FALSE;
                if (stable_baud > 0u) {
                    rt_uint32_t a = f.baud > stable_baud ? f.baud : stable_baud;
                    rt_uint32_t b2 = f.baud > stable_baud ? stable_baud : f.baud;
                    if (b2 > 0u && (a - b2) * 100u <= b2 * 5u) same = RT_TRUE;
                }
                if (same) confirm++;
                else { stable_baud = f.baud; confirm = 1u; }

                if (confirm >= BAUD_CONFIRM_TIMES) {
                    const struct cmt_band_cfg *b = cmt_detect_get_band(cur_bidx);
                    const char *bname = b ? b->name : (band_req == -2 ? "current" : "");
                    g_last_baud = f.baud;
                    baud_report("baud", &f, cur_bidx, bname,
                                cur_freq, cur_chnl, cur_rssi);
                    holding = RT_TRUE;
                    last_keep = rt_tick_get();
                    continue;
                }
            } else {
                confirm = 0u;
                stable_baud = 0u;
            }
            if ((rt_tick_get() - last_probe) >= RT_TICK_PER_SECOND / 2u) {
                const struct cmt_band_cfg *b = cmt_detect_get_band(cur_bidx);
                const char *bname = b ? b->name : (band_req == -2 ? "current" : "");
                last_probe = rt_tick_get();
                rt_snprintf(line, sizeof line,
                    "{\"ev\":\"baud_probe\",\"ch\":%d,\"band\":\"%s\","
                    "\"band_idx\":%d,\"freq\":%u,\"chnl\":%u,\"rssi\":%d,"
                    "\"edges\":%u,\"cand_half_us\":%u}",
                    (int)ch, bname, (int)cur_bidx,
                    (unsigned)cur_freq, (unsigned)cur_chnl, (int)cur_rssi,
                    (unsigned)f.edges, (unsigned)f.cand_half_us);
                uart1_json_send(line);
            }
        }

        cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);
        baud_edge_clear(ch);
        rt_snprintf(line, sizeof line,
            "{\"ev\":\"baud_done\",\"ch\":%d,\"baud\":%u,\"stopped\":%d}",
            (int)ch, (unsigned)g_last_baud, g_stop ? 1 : 0);
        uart1_json_send(line);
        g_on = RT_FALSE;
    }
}

int cmt_baud_start(int ch, int band, int thr, int group_ms)
{
    if (!g_start_sem) return -RT_ERROR;
    if (g_on || cmt_detect_busy() || cmt_fastscan_is_on()) return -RT_EBUSY;
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    /* band: -1=自动 4 组常见频率, -2=当前通道驻留(不换频), >=0=指定频段 */
    if (band < -2 || band >= (int)CMT_DETECT_BAND_NUM) return -RT_EINVAL;
    if (thr < -120 || thr > 0) return -RT_EINVAL;
    if (group_ms < 100 || group_ms > 5000) return -RT_EINVAL;
    if (band >= 0) {
        const struct cmt_band_cfg *b = cmt_detect_get_band(band);
        if (!b || b->profile_num == 0u || !b->profiles[0]) return -RT_EINVAL;
    }

    g_ch = ch;
    g_band = band;
    g_thr = thr;
    g_group_ms = (rt_uint32_t)group_ms;
    g_stop = RT_FALSE;
    g_on = RT_TRUE;
    rt_sem_release(g_start_sem);
    return RT_EOK;
}

int cmt_baud_stop(void)
{
    if (!g_on) return RT_EOK;
    g_stop = RT_TRUE;
    return RT_EOK;
}

int cmt_baud_is_on(void)
{
    return g_on ? 1 : 0;
}

int cmt_baud_get_last(void)
{
    return (int)g_last_baud;
}

int cmt_baud_init(void)
{
    rt_thread_t tid;
    rt_uint8_t c;

    g_start_sem = rt_sem_create("cmt_baud", 0, RT_IPC_FLAG_FIFO);
    if (!g_start_sem) return -RT_ERROR;
    for (c = 0u; c < CMT_CH_NUM; c++) {
        g_ring[c].wr = 0u;
        g_ring[c].rd = 0u;
    }
    tid = rt_thread_create("cmt_baud", baud_thread_entry, RT_NULL,
                           BAUD_STACK, BAUD_PRIO, 10u);
    if (!tid) return -RT_ERROR;
    rt_thread_startup(tid);
    return RT_EOK;
}
INIT_APP_EXPORT(cmt_baud_init);

/* ------------------------------------------------------------------ */
/* msh 命令                                                             */
/* ------------------------------------------------------------------ */
static void cmt_baud_msh(int argc, char **argv)
{
    int on = 1, ch = 0, band = -1, thr = BAUD_THR_DEF, group_ms = BAUD_GROUP_MS_DEF;
    int ret;

    if (argc > 1) on = atoi(argv[1]);
    if (argc > 2) ch = atoi(argv[2]);
    if (argc > 3) band = atoi(argv[3]);
    if (argc > 4) thr = atoi(argv[4]);
    if (argc > 5) group_ms = atoi(argv[5]);

    if (!on) {
        cmt_baud_stop();
        rt_kprintf("cmt_baud: stop requested\n");
        return;
    }
    ret = cmt_baud_start(ch, band, thr, group_ms);
    if (ret == RT_EOK)
        rt_kprintf("cmt_baud started (ch=%d, band=%d, thr=%d, group_ms=%d)\n",
                   ch, band, thr, group_ms);
    else
        rt_kprintf("cmt_baud failed: %d\n", ret);
}
MSH_CMD_EXPORT(cmt_baud_msh, independent Manchester baud finder: cmt_baud_msh [0|1] [ch] [band|-1] [thr] [group_ms]);
