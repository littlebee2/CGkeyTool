/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_fastscan.c - 快速全频段扫频 + 命中后双 bank 试解调 + 波形上报
 *
 * 遍历频段表全部已填 RFPDK bank 的频段，每频段按 2.5kHz/步短驻留快采 RSSI，
 * 不开 DOUT、纯找载波，数秒内扫完全频段。
 * 命中频段的峰值点上，对该频段每套 profile（ASK/FSK）各做一段 DOUT 试解调：
 * 整组写 6-bank → 开 DOUT 捕获 → 驻留采边沿脉宽与电平 → 关 DOUT → 判码流得分。
 * 交叉比较 ask_score / fsk_score 定调制（OOK/FSK/CW/UNKNOWN），并把胜出 bank
 * 的 DOUT 电平波形(脉宽+电平)随 fs_band 上报，供上位机画出真实方波。
 * 只使用 cmt_detect 暴露的底层 helper（tune_band / read_rssi / edge_reset /
 * edge_drain / get_band），
 * 与 cmt_detect / cmt_baud 完全独立命令/线程/事件，三者互斥运行。
 *
 * UART1 NDJSON 主动事件：
 *   ev=fs_start : 启动参数（ch/thr/step_ms/chnl_max/bands）
 *   ev=fs_band  : 单个频段峰值 + 命中后的调制判别与波形（band/idx/freq/rssi/
 *                 chnl/hit/thr/mod/conf/why/ask/fsk/width/baud/jitter/edges/pw/lv）
 *   ev=fs_hit   : 峰值 > 门限的命中频段（band/idx/freq/rssi/chnl/streak/thr）
 *   ev=fs_done  : 扫频结束（bands/hits/ms/thr/step_ms/stopped）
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

#define FS_THR_DEF          (-60)
#define FS_THR_MIN          (-120)
#define FS_THR_MAX          (0)
#define FS_STEP_MS_DEF      6u
#define FS_STEP_MS_MIN      2u
#define FS_STEP_MS_MAX      50u
#define FS_CHNL_MAX_DEF     16u
#define FS_SETTLE_MS        2u      /* 换频后等 AGC/AFC 稳定 */
#define FS_HIT_STREAK_MIN   2u      /* 连续超门限次数下限，滤单次噪声尖峰 */
#define FS_TRIAL_MS         120u    /* 命中后每套 bank 的 DOUT 试解调驻留窗(ms) */
#define FS_WAVE_MAX         512u    /* 一套 bank 采到的边沿上限（120ms 内） */
#define FS_WAVE_KEEP        64u     /* 上报波形的边沿点数（太多会撑爆 NDJSON 行） */
#define FS_LOCK_PAIRS       8u      /* 连续规律脉宽对数下限，与 det_classify 一致 */
#define FS_MANCH_TOL_PCT    20u     /* 1x/2x/0.5x 脉宽容差 % */
#define FS_BAUD_MIN_US      10u     /* 滤毛刺脉宽 */
#define FS_BAUD_MAX_US      20000u  /* 滤帧间隔 */
#define FS_BURST_GAP_FACTOR 4u
#define FS_BURST_GAP_MIN_US 600u
#define FS_BURST_GAP_MAX_US 100000u
#define FS_STACK            4096u
#define FS_PRIO             17u

/* 单套 bank 试解调结果（含码流质量得分 + 上报波形点） */
struct fs_trial {
    rt_uint32_t score;                 /* 码流规律得分，0=无稳定码流 */
    rt_uint32_t width_us;              /* 中位脉宽 us */
    rt_uint32_t baud;                  /* 估计码元速率 bps */
    rt_uint32_t jitter_pct;            /* 脉宽抖动 % */
    rt_uint16_t edges;                 /* 有效边沿数 */
    rt_uint16_t max_run;               /* 最长连续规律脉宽对数 */
    rt_uint16_t w_n;                   /* 上报波形点数 */
    rt_uint32_t width[FS_WAVE_KEEP];   /* 波形各段脉宽 us */
    rt_uint8_t  level[FS_WAVE_KEEP];   /* 波形各段边沿后电平 0/1 */
};

/* 与 cmt_detect 的 det_rel_diff_pct / det_pair_ok 同口径 */
static rt_uint32_t fs_rel_diff_pct(rt_uint32_t a, rt_uint32_t b)
{
    rt_uint32_t d = (a > b) ? (a - b) : (b - a);
    return b ? (d * 100u) / b : 100u;
}

static rt_bool_t fs_pair_ok(rt_uint32_t prev, rt_uint32_t cur)
{
    rt_uint32_t e  = fs_rel_diff_pct(cur, prev);
    rt_uint32_t e2 = fs_rel_diff_pct(cur, prev * 2u);
    rt_uint32_t eh = fs_rel_diff_pct(cur * 2u, prev);
    if (e2 < e) e = e2;
    if (eh < e) e = eh;
    return (e <= FS_MANCH_TOL_PCT) ? RT_TRUE : RT_FALSE;
}

static void fs_sort_u32(rt_uint32_t *a, rt_uint16_t n)
{
    rt_uint16_t i, j;
    for (i = 1u; i < n; i++) {
        rt_uint32_t key = a[i];
        j = i;
        while (j > 0u && a[j - 1u] > key) {
            a[j] = a[j - 1u];
            j--;
        }
        a[j] = key;
    }
}

static rt_sem_t           g_start_sem;
static volatile rt_bool_t g_on = RT_FALSE;
static volatile rt_bool_t g_stop = RT_FALSE;
static volatile rt_int32_t g_ch = 0;
static volatile rt_int32_t g_thr = FS_THR_DEF;
static volatile rt_uint32_t g_step_ms = FS_STEP_MS_DEF;
static volatile rt_uint32_t g_chnl_max = FS_CHNL_MAX_DEF;

/* 单频点短窗快采 RSSI：返回峰值，填充连续超门限次数 */
static int fs_probe(rt_int32_t ch, rt_uint32_t ms, rt_uint32_t *streak_out)
{
    rt_uint32_t s, streak = 0u, best = 0u;
    int peak = -128;
    rt_tick_t t0 = rt_tick_get();

    while (((rt_tick_get() - t0) * 1000u / RT_TICK_PER_SECOND) < ms && !g_stop) {
        int v = -128;
        if (cmt_detect_read_rssi(ch, &v) == RT_EOK) {
            if (v > peak) peak = v;
            if (v > (int)g_thr) {
                if (++streak > best) best = streak;
            } else {
                streak = 0u;
            }
        }
        rt_thread_mdelay(1u);
    }
    if (streak_out) *streak_out = best;
    return peak;
}

/* 分析一套 bank 采到的 DOUT 边沿序列，填充 score/脉宽/码率/抖动与波形。
 * 口径与 cmt_detect.c 的 det_analyze_widths + det_score 完全一致：
 * 25% 分位作典型码元，跳过帧间隔，连续 >=8 对满足 1x/2x/0.5x 才得分。 */
static void fs_analyze_edges(struct fs_trial *t,
                             const rt_uint32_t *pw, const rt_uint8_t *lv,
                             rt_uint16_t n_src)
{
    static rt_uint32_t w[FS_WAVE_MAX];
    static rt_uint32_t sorted[FS_WAVE_MAX];
    rt_uint16_t n = 0u, kept = 0u, i, k;
    rt_uint32_t typ, gap_thr, run = 0u, max_run = 0u, bad = 0u, pairs = 0u, med;

    t->score = 0u; t->width_us = 0u; t->baud = 0u;
    t->jitter_pct = 100u; t->edges = 0u; t->max_run = 0u; t->w_n = 0u;

    for (i = 0u; i < n_src && n < FS_WAVE_MAX; i++) {
        if (pw[i] >= FS_BAUD_MIN_US && pw[i] <= FS_BAUD_MAX_US) {
            w[n] = pw[i];
            /* 波形按原始时序保留前 FS_WAVE_KEEP 个有效段 */
            if (t->w_n < FS_WAVE_KEEP) {
                t->width[t->w_n] = pw[i];
                t->level[t->w_n] = lv ? lv[i] : 0u;
                t->w_n++;
            }
            n++;
        }
    }
    t->edges = n;
    if (n < 2u) return;

    for (i = 0u; i < n; i++) sorted[i] = w[i];
    fs_sort_u32(sorted, n);
    typ = sorted[n / 4u];
    if (typ < FS_BAUD_MIN_US) typ = FS_BAUD_MIN_US;
    gap_thr = typ * FS_BURST_GAP_FACTOR;
    if (gap_thr < FS_BURST_GAP_MIN_US) gap_thr = FS_BURST_GAP_MIN_US;
    if (gap_thr > FS_BURST_GAP_MAX_US) gap_thr = FS_BURST_GAP_MAX_US;

    for (i = 0u; i < n; i++) {
        if (w[i] > gap_thr) continue;
        sorted[kept++] = w[i];
    }
    if (kept < 2u) {
        t->width_us = sorted[0];
        return;
    }
    for (i = 1u; i < kept; i++) {
        pairs++;
        if (fs_pair_ok(sorted[i - 1u], sorted[i])) {
            run++;
            if (run > max_run) max_run = run;
        } else {
            bad++;
            run = 0u;
        }
    }
    t->max_run = (rt_uint16_t)(max_run > 65535u ? 65535u : max_run);
    t->jitter_pct = (rt_uint32_t)((bad * 100u + (pairs - 1u)) / pairs);
    fs_sort_u32(sorted, kept);
    med = sorted[kept / 2u];
    t->width_us = med;
    if (med > 0u) t->baud = 1000000u / med;
    if (max_run >= FS_LOCK_PAIRS && t->baud > 0u)
        t->score = (100u - t->jitter_pct) + (max_run > 64u ? 64u : max_run);
    (void)k;
}

/* 单套 bank 试解调：整组写 6-bank(含调制寄存器) → 开 DOUT → 驻留采边沿 → 关 DOUT。
 * fast=0 必须写全组：ASK/FSK 的 CMT/DataRate/Tx/BB 不同，仅切频点无法换解调方式。 */
static void fs_trial_bank(rt_int32_t ch, int band_idx, int prof,
                          rt_uint16_t chnl, struct fs_trial *t)
{
    static rt_uint32_t pw[FS_WAVE_MAX];
    static rt_uint8_t  lv[FS_WAVE_MAX];
    rt_uint16_t total = 0u;
    rt_tick_t t0;
    rt_int32_t n;

    if (cmt_detect_tune_band(ch, band_idx, prof, chnl, 0) != RT_EOK) return;
    cmt_detect_edge_reset(ch);
    rt_thread_mdelay(FS_SETTLE_MS);
    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_TRUE);
    t0 = rt_tick_get();
    while (((rt_tick_get() - t0) * 1000u / RT_TICK_PER_SECOND) < FS_TRIAL_MS && !g_stop) {
        n = cmt_detect_edge_drain(ch, pw + total, lv + total,
                                  (int)(FS_WAVE_MAX - total));
        if (n > 0) total = (rt_uint16_t)(total + n);
        rt_thread_mdelay(2u);
    }
    cmt2300a_dout_capture_enable((rt_uint8_t)ch, RT_FALSE);
    n = cmt_detect_edge_drain(ch, pw + total, lv + total,
                              (int)(FS_WAVE_MAX - total));
    if (n > 0) total = (rt_uint16_t)(total + n);
    fs_analyze_edges(t, pw, lv, total);
}

/* 快速全频段扫频线程 */
static void fs_thread_entry(void *param)
{
    rt_int32_t ch, i, p, c;
    rt_uint32_t step_ms, chnl_max, scanned = 0u, hits = 0u, total_ms;
    rt_tick_t t0;
    static char line[1400];

    (void)param;

    while (1) {
        if (rt_sem_take(g_start_sem, RT_WAITING_FOREVER) != RT_EOK) continue;

        ch = g_ch;
        step_ms = g_step_ms;
        chnl_max = g_chnl_max;
        if (chnl_max > 16u) chnl_max = 16u;
        g_stop = RT_FALSE;
        t0 = rt_tick_get();
        scanned = 0u;
        hits = 0u;

        rt_snprintf(line, sizeof line,
            "{\"ev\":\"fs_start\",\"ch\":%d,\"thr\":%d,\"step_ms\":%u,"
            "\"chnl_max\":%u,\"bands\":%u}",
            (int)ch, (int)g_thr, (unsigned)step_ms, (unsigned)chnl_max,
            (unsigned)CMT_DETECT_BAND_NUM);
        uart1_json_send(line);

        for (i = 0; i < (rt_int32_t)CMT_DETECT_BAND_NUM && !g_stop; i++) {
            const struct cmt_band_cfg *b = cmt_detect_get_band(i);
            rt_int32_t best_rssi = -128, best_streak = 0;
            rt_uint16_t best_chnl = 0u;
            rt_uint8_t best_prof = 0u;
            rt_bool_t band_ready = RT_FALSE;

            if (!b || b->profile_num == 0u || !b->profiles[0]) continue;
            band_ready = RT_TRUE;
            scanned++;

            /* 逐个 profile 扫（如 315M / 433.29M / 434.42M 的 ASK + FSK） */
            for (p = 0; p < (rt_int32_t)b->profile_num && !g_stop; p++) {
                const struct cmt_bank_set *bs = b->profiles[p];
                if (!bs) continue;
                if (cmt_detect_tune_band(ch, i, p, 0u, 0) != RT_EOK) continue;

                for (c = 0; c <= (rt_int32_t)chnl_max && !g_stop; c++) {
                    int peak, v = -128;
                    rt_uint32_t streak = 0u;
                    if (c > 0) cmt_detect_tune_band(ch, i, p, (rt_uint16_t)c, 1);
                    rt_thread_mdelay(FS_SETTLE_MS);
                    peak = fs_probe(ch, step_ms, &streak);
                    if (peak > best_rssi) {
                        best_rssi = peak;
                        best_chnl = (rt_uint16_t)c;
                        best_prof = (rt_uint8_t)p;
                        best_streak = (rt_int32_t)streak;
                    }
                    if (peak > (int)g_thr && streak >= FS_HIT_STREAK_MIN) {
                        /* 命中门限且稳定：立即上报该频点，继续扫完本频段找峰值 */
                        rt_uint32_t freq = b->base_hz +
                            (rt_uint32_t)c * CMT_FREQ_STEP_HZ;
                        rt_snprintf(line, sizeof line,
                            "{\"ev\":\"fs_hit\",\"band\":\"%s\",\"idx\":%d,"
                            "\"prof\":%d,\"chnl\":%d,\"freq\":%u,\"rssi\":%d,"
                            "\"streak\":%u,\"thr\":%d,\"mod\":\"%s\"}",
                            b->name, (int)i, p, c, (unsigned)freq, peak,
                            (unsigned)streak, (int)g_thr,
                            bs->mod_name ? bs->mod_name : "");
                        uart1_json_send(line);
                    }
                    (void)v;
                }
            }

            if (!band_ready) continue;
            /* 每频段汇报一条峰值；命中时做双 bank 试解调交叉判别并上报 DOUT 波形 */
            {
                rt_uint32_t freq = b->base_hz +
                    (rt_uint32_t)best_chnl * CMT_FREQ_STEP_HZ;
                rt_bool_t hit = (best_rssi > (int)g_thr &&
                                 best_streak >= (rt_int32_t)FS_HIT_STREAK_MIN);
                const char *mod = "UNKNOWN", *why = "no_stream";
                int conf = 0, head_len;
                rt_uint32_t ask_score = 0u, fsk_score = 0u;
                struct fs_trial best_ask, best_fsk, cur, *win = RT_NULL;
                rt_uint16_t k;
                int off = 0;

                rt_memset(&best_ask, 0, sizeof best_ask);
                rt_memset(&best_fsk, 0, sizeof best_fsk);
                if (hit) {
                    hits++;
                    /* 逐个 profile 试解调：同频点 Frequency Bank 相同，best_chnl 复用；
                     * 每套 bank 整组写 6-bank 后开 DOUT 采码流，按 mod 归到 ask/fsk 分 */
                    for (p = 0; p < (rt_int32_t)b->profile_num && !g_stop; p++) {
                        const struct cmt_bank_set *bs = b->profiles[p];
                        if (!bs) continue;
                        fs_trial_bank(ch, i, p, best_chnl, &cur);
                        if (bs->mod == 2u) {   /* CMT_MOD_FSK */
                            if (cur.score > fsk_score) { fsk_score = cur.score; best_fsk = cur; }
                        } else {               /* CMT_MOD_OOK / ASK */
                            if (cur.score > ask_score) { ask_score = cur.score; best_ask = cur; }
                        }
                    }
                    /* 交叉判别，口径与 cmt_detect.c 的 det_classify ask/fsk 分支一致 */
                    if (ask_score > 0u && fsk_score == 0u) {
                        mod = "OOK"; why = "ask_bank_only"; conf = 85; win = &best_ask;
                    } else if (fsk_score > 0u && ask_score == 0u) {
                        mod = "FSK"; why = "fsk_bank_only"; conf = 85; win = &best_fsk;
                    } else if (ask_score > 0u && fsk_score > 0u) {
                        if (ask_score > fsk_score + 20u) {
                            mod = "OOK"; why = "ask_score_win"; conf = 70; win = &best_ask;
                        } else if (fsk_score > ask_score + 20u) {
                            mod = "FSK"; why = "fsk_score_win"; conf = 70; win = &best_fsk;
                        } else {
                            win = (ask_score >= fsk_score) ? &best_ask : &best_fsk;
                            mod = (ask_score >= fsk_score) ? "OOK" : "FSK";
                            why = "score_close"; conf = 55;
                        }
                    } else {
                        /* 两套 bank 都无稳定码流：有边沿=纯载波 CW，无边沿=UNKNOWN */
                        win = (best_ask.edges >= best_fsk.edges) ? &best_ask : &best_fsk;
                        if (win->edges > 0u) { mod = "CW"; why = "carrier_only"; conf = 50; }
                        else { mod = "UNKNOWN"; why = "no_stream"; conf = 20; }
                    }
                }
                head_len = rt_snprintf(line, sizeof line,
                    "{\"ev\":\"fs_band\",\"band\":\"%s\",\"idx\":%d,"
                    "\"prof\":%u,\"chnl\":%u,\"freq\":%u,\"rssi\":%d,"
                    "\"streak\":%d,\"hit\":%d,\"thr\":%d,"
                    "\"mod\":\"%s\",\"conf\":%d,\"why\":\"%s\","
                    "\"ask\":%u,\"fsk\":%u,\"width\":%u,\"baud\":%u,"
                    "\"jitter\":%u,\"edges\":%u,\"pw\":[",
                    b->name, (int)i, (unsigned)best_prof, (unsigned)best_chnl,
                    (unsigned)freq, (int)best_rssi, (int)best_streak,
                    hit ? 1 : 0, (int)g_thr,
                    mod, conf, why,
                    (unsigned)ask_score, (unsigned)fsk_score,
                    win ? (unsigned)win->width_us : 0u,
                    win ? (unsigned)win->baud : 0u,
                    win ? (unsigned)win->jitter_pct : 0u,
                    win ? (unsigned)win->edges : 0u);
                off = head_len;
                if (win) {
                    for (k = 0u; k < win->w_n; k++) {
                        off += rt_snprintf(line + off, sizeof line - (size_t)off,
                                           "%s%u", k ? "," : "",
                                           (unsigned)win->width[k]);
                        if (off >= (int)sizeof line - 80) break;
                    }
                }
                rt_snprintf(line + off, sizeof line - (size_t)off, "],\"lv\":\"");
                off += rt_strlen(line + off);
                if (win) {
                    for (k = 0u; k < win->w_n && off < (int)sizeof line - 40; k++)
                        line[off++] = win->level[k] ? '1' : '0';
                }
                rt_snprintf(line + off, sizeof line - (size_t)off, "\"}");
                uart1_json_send(line);
            }
        }

        total_ms = (rt_uint32_t)((rt_tick_get() - t0) * 1000u / RT_TICK_PER_SECOND);
        rt_snprintf(line, sizeof line,
            "{\"ev\":\"fs_done\",\"bands\":%u,\"hits\":%u,\"ms\":%u,"
            "\"thr\":%d,\"step_ms\":%u,\"stopped\":%d}",
            (unsigned)scanned, (unsigned)hits, (unsigned)total_ms,
            (int)g_thr, (unsigned)step_ms, g_stop ? 1 : 0);
        uart1_json_send(line);
        g_on = RT_FALSE;
    }
}

int cmt_fastscan_start(int ch, int thr, int step_ms, int chnl_max)
{
    if (!g_start_sem || g_on || cmt_detect_busy() || cmt_baud_is_on())
        return -RT_EBUSY;
    if (ch < 0 || ch >= (int)CMT_CH_NUM) return -RT_EINVAL;
    if (thr < FS_THR_MIN || thr > FS_THR_MAX) return -RT_EINVAL;
    if (step_ms < (int)FS_STEP_MS_MIN || step_ms > (int)FS_STEP_MS_MAX)
        return -RT_EINVAL;
    if (chnl_max < 0 || chnl_max > 16) return -RT_EINVAL;

    g_ch = ch;
    g_thr = thr;
    g_step_ms = (rt_uint32_t)step_ms;
    g_chnl_max = (rt_uint32_t)chnl_max;
    g_on = RT_TRUE;
    rt_sem_release(g_start_sem);
    return RT_EOK;
}

int cmt_fastscan_stop(void)
{
    g_stop = RT_TRUE;
    return RT_EOK;
}

int cmt_fastscan_is_on(void)
{
    return g_on ? 1 : 0;
}

int cmt_fastscan_init(void)
{
    rt_thread_t tid;

    g_start_sem = rt_sem_create("cmt_fs", 0, RT_IPC_FLAG_FIFO);
    if (!g_start_sem) return -RT_ERROR;

    tid = rt_thread_create("cmt_fs", fs_thread_entry, RT_NULL,
                           FS_STACK, FS_PRIO, 10u);
    if (!tid) return -RT_ERROR;
    rt_thread_startup(tid);
    return RT_EOK;
}
INIT_APP_EXPORT(cmt_fastscan_init);

static void cmt_fs(int argc, char **argv)
{
    int ch = 0, thr = FS_THR_DEF, step_ms = FS_STEP_MS_DEF, chnl_max = FS_CHNL_MAX_DEF;
    int ret;

    if (argc > 1 && !rt_strcmp(argv[1], "stop")) {
        cmt_fastscan_stop();
        rt_kprintf("cmt_fastscan: stop requested\n");
        return;
    }
    if (argc > 1) ch = atoi(argv[1]);
    if (argc > 2) thr = atoi(argv[2]);
    if (argc > 3) step_ms = atoi(argv[3]);
    if (argc > 4) chnl_max = atoi(argv[4]);
    ret = cmt_fastscan_start(ch, thr, step_ms, chnl_max);
    rt_kprintf("cmt_fastscan(ch=%d thr=%d step=%d max=%d) -> %d\n",
               ch, thr, step_ms, chnl_max, ret);
}
MSH_CMD_EXPORT(cmt_fs, fast full-band RSSI sweep);
