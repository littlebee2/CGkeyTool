/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_fastscan.c - 快速全频段扫频（只看载波 RSSI，纯 RSSI 判 OOK，不采 DOUT）
 *
 * 遍历频段表全部已填 RFPDK bank 的频段，每频段按 2.5kHz/步短驻留快采 RSSI，
 * 不开 DOUT、不做码流/试解调，纯找载波，数秒内扫完全频段。
 * 命中频段的峰值点上再额外驻留 FS_OOK_MS 只采 RSSI 序列（直接读 raw
 * CUS_RSSI_DBM，保留 OOK「无载波」低档，不用 det_read_rssi 的 -120 下限过滤），
 * 紧采提高采样率，套用放宽后的双峰/起伏判据判 OOK；优先在 ASK bank 上取证。
 * 不依赖 DOUT，因此只给出「是否 OOK / 置信度」，不判 FSK、不报码率。
 * 只使用 cmt_detect 暴露的底层 helper（tune_band / read_rssi / get_band），
 * 与 cmt_detect / cmt_baud 完全独立命令/线程/事件，三者互斥运行。
 *
 * UART1 NDJSON 主动事件：
 *   ev=fs_start : 启动参数（ch/thr/step_ms/chnl_max/bands）
 *   ev=fs_band  : 单个频段(含各 profile)的峰值（band/idx/freq/rssi/chnl/hit/
 *                 ook/ook_conf/gap/span/low；ook 为纯 RSSI 判据结果）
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
#define FS_OOK_MS           120u    /* 命中峰值点上纯 RSSI 判 OOK 的采样窗(ms)，加长覆盖 OOK 帧 */
#define FS_OOK_SAMPLES      1200u   /* 采样上限；紧采不睡眠，120ms 内尽量多采 */
#define FS_OOK_TRIM_PCT     10u     /* 掐头去尾 10% */
#define FS_OOK_GAP_DBM      4u      /* 双峰最小间隙 dB（AGC 压缩下从 6 放宽到 4） */
#define FS_OOK_SPAN_DBM     6u      /* 大起伏判 OOK 门限 dB（从 8 放宽到 6） */
#define FS_OOK_CLUS_SPAN    10u     /* 双峰每簇内部最大波动 dB（从 8 放宽到 10） */
#define FS_OOK_MIN_PCT      5u      /* 双峰每簇最小占比 %（从 10 放宽到 5，兼容极端占空比） */
#define FS_OOK_RAW_MAX      148u    /* raw RSSI 上限 0x94 = +20dBm，超过视为无效读数 */
#define FS_STACK            4096u
#define FS_PRIO             17u

/* 直接读 raw CUS_RSSI_DBM 寄存器，保留 -128..+20dBm 全范围。
 * 不用 det_read_rssi 的 -120 下限过滤：OOK 发「0」时无载波，RSSI 常落在
 * -128..-121，被过滤掉会让双峰只剩「有载波」一档，导致真 OOK 漏判。 */
static rt_err_t fs_read_rssi_raw(rt_int32_t ch, rt_uint8_t *raw)
{
    if (ch < 0 || ch >= (int)CMT_CH_NUM || !raw) return -RT_EINVAL;
    if (cmt2300a_read_reg((rt_uint8_t)ch, CMT2300_CUS_RSSI_DBM, raw) != RT_EOK)
        return -RT_ERROR;
    return (*raw <= FS_OOK_RAW_MAX) ? RT_EOK : -RT_ERROR;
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

/* 纯 RSSI 判 OOK：采样窗内只采 raw RSSI，不碰 DOUT。
 * 返回 1=判为 OOK，0=证据不足。conf/gap/span/low 输出供上报。
 * 针对「真 OOK 漏判」做了三点加强（仍纯 RSSI）：
 *   1) 直接读 raw CUS_RSSI_DBM，保留 OOK「无载波」低档(-128..-121)，
 *      不再被 det_read_rssi 的 -120 下限过滤掉；
 *   2) 紧采不睡眠，采样率由 SPI 决定(~20-50us/点)，远高于 OOK 码元宽度，
 *      避免 mdelay(1) 欠采样把「有/无」包络平均平；
 *   3) 放宽双峰与起伏门限适配 AGC 压缩，并优先在 ASK bank 上取证。
 * 判据：
 *   双峰(gap>=4、两簇各>=5%、簇内<=10) → OOK(conf 65~95)
 *   否则总起伏 span>=6dB               → OOK(conf 50)
 * 恒包络(FSK/纯载波)仍不会误判成 OOK，但本函数不区分 FSK 与 CW。 */
static int fs_ook_judge(rt_int32_t ch, rt_uint32_t ms,
                        int *conf_out, int *gap_out, int *span_out, int *low_out)
{
    static rt_uint32_t rssi_u[FS_OOK_SAMPLES];  /* 1200 点放静态区，避免爆 FS_STACK */
    rt_uint16_t n = 0u, i, j;
    rt_uint32_t lo, hi, gap = 0u, split = 0u, total, low_n, high_n;
    rt_uint32_t low_span, high_span;
    rt_tick_t t0 = rt_tick_get();
    int conf = 0, span = 0, low_pct = 0, is_ook = 0;

    while (n < FS_OOK_SAMPLES && !g_stop &&
           ((rt_tick_get() - t0) * 1000u / RT_TICK_PER_SECOND) < ms) {
        rt_uint8_t raw = 0u;
        if (fs_read_rssi_raw(ch, &raw) == RT_EOK)
            rssi_u[n++] = (rt_uint32_t)raw;   /* raw = dBm + 128，差值即 dB 差 */
        if ((n & 31u) == 0u) rt_thread_yield(); /* 每 32 点让出，避免饿死串口线程 */
    }
    if (n >= FS_OOK_TRIM_PCT * 2u + 1u) {
        for (i = 1u; i < n; i++) {          /* 升序插入排序 */
            rt_uint32_t key = rssi_u[i];
            j = i;
            while (j > 0u && rssi_u[j - 1u] > key) {
                rssi_u[j] = rssi_u[j - 1u];
                j--;
            }
            rssi_u[j] = key;
        }
        lo = n / FS_OOK_TRIM_PCT;
        hi = n - 1u - lo;
        total = hi - lo + 1u;
        span = (int)(rssi_u[hi] - rssi_u[lo]);
        split = lo;
        for (i = (rt_uint16_t)(lo + 1u); i <= hi; i++) {
            rt_uint32_t d = rssi_u[i] - rssi_u[i - 1u];
            if (d > gap) { gap = d; split = i; }
        }
        low_n  = split - lo;
        high_n = hi - split + 1u;
        low_span  = (split > lo) ? (rssi_u[split - 1u] - rssi_u[lo]) : 0u;
        high_span = (hi >= split) ? (rssi_u[hi] - rssi_u[split]) : 0u;
        low_pct = (int)((low_n * 100u) / total);
        if (gap >= FS_OOK_GAP_DBM &&
            low_n * 100u  >= (rt_uint32_t)FS_OOK_MIN_PCT * total &&
            high_n * 100u >= (rt_uint32_t)FS_OOK_MIN_PCT * total &&
            low_span  <= FS_OOK_CLUS_SPAN &&
            high_span <= FS_OOK_CLUS_SPAN) {
            is_ook = 1;
            conf = (int)(65u + (gap > 20u ? 30u : gap));
            if (conf > 95) conf = 95;
        } else if (span >= (int)FS_OOK_SPAN_DBM) {
            is_ook = 1;
            conf = 50;
        }
    }
    if (conf_out) *conf_out = conf;
    if (gap_out)  *gap_out  = (int)gap;
    if (span_out) *span_out = span;
    if (low_out)  *low_out  = low_pct;
    return is_ook;
}

/* 找本频段第一个 ASK/OOK profile 的序号（mod=1），找不到返回 -1。
 * OOK 信号在 ASK bank 下的 RSSI 包络「有/无」对比最清楚；
 * 若峰值恰好落在 FSK bank，用它判 OOK 容易被 FSK 解调滤波器抹平。 */
static int fs_ask_profile(const struct cmt_band_cfg *b)
{
    rt_int32_t p;
    if (!b) return -1;
    for (p = 0; p < (rt_int32_t)b->profile_num; p++) {
        const struct cmt_bank_set *bs = b->profiles[p];
        if (bs && bs->mod == 1u) return (int)p;
    }
    return -1;
}

/* 快速全频段扫频线程 */
static void fs_thread_entry(void *param)
{
    rt_int32_t ch, i, p, c;
    rt_uint32_t step_ms, chnl_max, scanned = 0u, hits = 0u, total_ms;
    rt_tick_t t0;
    char line[320];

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
            /* 每频段汇报一条峰值，供上位机画全频段 RSSI 分布 */
            {
                rt_uint32_t freq = b->base_hz +
                    (rt_uint32_t)best_chnl * CMT_FREQ_STEP_HZ;
                rt_bool_t hit = (best_rssi > (int)g_thr &&
                                 best_streak >= (rt_int32_t)FS_HIT_STREAK_MIN);
                int ook_conf = 0, ook_gap = 0, ook_span = 0, ook_low = 0;
                int is_ook = 0;
                if (hit) {
                    int ook_prof = fs_ask_profile(b);
                    hits++;
                    /* 命中峰值点额外驻留 FS_OOK_MS 只采 RSSI 判 OOK（不开 DOUT），
                     * 优先切到 ASK bank（同频点 Frequency Bank 相同，best_chnl 可直接复用），
                     * 找不到 ASK bank 时退回峰值 profile，再紧采 raw RSSI 判双峰 */
                    if (ook_prof < 0) ook_prof = (int)best_prof;
                    if (cmt_detect_tune_band(ch, i, ook_prof,
                                             best_chnl, 1) == RT_EOK) {
                        rt_thread_mdelay(FS_SETTLE_MS);
                        is_ook = fs_ook_judge(ch, FS_OOK_MS, &ook_conf,
                                              &ook_gap, &ook_span, &ook_low);
                    }
                }
                rt_snprintf(line, sizeof line,
                    "{\"ev\":\"fs_band\",\"band\":\"%s\",\"idx\":%d,"
                    "\"prof\":%u,\"chnl\":%u,\"freq\":%u,\"rssi\":%d,"
                    "\"streak\":%d,\"hit\":%d,\"thr\":%d,"
                    "\"ook\":\"%s\",\"ook_conf\":%d,\"gap\":%d,"
                    "\"span\":%d,\"low\":%d}",
                    b->name, (int)i, (unsigned)best_prof, (unsigned)best_chnl,
                    (unsigned)freq, (int)best_rssi, (int)best_streak,
                    hit ? 1 : 0, (int)g_thr,
                    is_ook ? "OOK" : "UNKNOWN", ook_conf, ook_gap,
                    ook_span, ook_low);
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
