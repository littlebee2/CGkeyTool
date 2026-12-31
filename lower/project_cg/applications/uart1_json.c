/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * uart1_json.c - NDJSON over UART1 for the local host PC
 *
 * 分层结构：
 *   1) UART 设备层 : RT-Thread serial V1 注册 "uart1"，rx 回调 + 信号量
 *   2) 行帧层      : 逐字节按 '\n' 切行，去 '\r'；超长整行丢弃，半行超时清空
 *   3) JSON 层     : 内置极简键值提取（零 malloc，思路同 jsmn），
 *                    生成一律用 rt_snprintf，不经过堆
 *   4) 业务层      : 命令表分发 + 统一发送出口（消息队列），支持主动上报
 *
 * 粘包/断帧：串口是字节流，'\n' 是唯一合法帧边界（标准 JSON 字符串内
 * 不允许裸换行，只能写成转义的 "\\n"）。line[] 跨 read 累积，遇 '\n'
 * 才提交，因此粘包与半帧都能正确还原，无需避免粘包。
 *
 * 发送侧粘包：命令应答与事件上报若各自 rt_device_write 会交织成坏行，
 * 因此全部收敛到唯一的 tx 线程；应答用 rt_mq_urgent 插队保证不被挤掉。
 */
#include <rtthread.h>
#include <rtdevice.h>
#include <finsh.h>
#include <klibc/kstdio.h>
#include "uart1_json.h"
#include "app_si3933.h"
#include "cmt_detect.h"
#include "cmt_detect_banks.h"
#include "cmt_baud.h"
#include "cmt_fastscan.h"

#define U1_DEV_NAME             "uart1"
#define U1_LINE_MAX             2048
#define U1_MQ_MSG_SZ            2048
#define U1_MQ_MAX_MSG           8
#define U1_HALF_LINE_TMO_MS     100
#define U1_TX_POLL_MS           1000
#define U1_RX_STACK             6144
#define U1_TX_STACK             3072
#define U1_RX_PRIO              12
#define U1_TX_PRIO              11

/* 来自 dev_si3933.c / drv_si3933.c，显式声明以免引入被透明加密的头文件 */
extern rt_err_t si3933_set_profile(int profile);
extern int      si3933_get_profile(void);
extern rt_err_t si3933_read_reg(rt_uint8_t addr, rt_uint8_t *val);
extern rt_err_t si3933_write_reg(rt_uint8_t addr, rt_uint8_t val);
extern void     drv_si3933_comm(rt_uint8_t com);
extern void     drv_si3933_rc(void);

static rt_device_t         u1_dev = RT_NULL;
static struct rt_semaphore u1_rx_sem;
static rt_mq_t             u1_txq = RT_NULL;
static char                u1_line[U1_LINE_MAX];
static int                 u1_pos;
static int                 u1_overflow;
static int                 u1_hb_on;
static rt_uint32_t         stat_rx, stat_tx, stat_drop;

/* ------------------------------------------------------------------ */
/* 3) JSON 层：极简键值提取，零 malloc                                  */
/* ------------------------------------------------------------------ */

/* 只在引号内匹配 "key"，且其后必须是 ':'，返回值首字符指针 */
static const char *u1_find_value(const char *s, const char *key)
{
    int klen = 0;
    while (key[klen]) klen++;
    const char *p = s;

    while (*p)
    {
        if (*p == '"')
        {
            const char *q = p + 1;
            int i = 0;
            while (i < klen && q[i] == key[i]) i++;
            if (i == klen && q[klen] == '"')
            {
                const char *v = q + klen + 1;
                while (*v == ' ' || *v == '\t') v++;
                if (*v == ':')
                {
                    v++;
                    while (*v == ' ' || *v == '\t') v++;
                    return v;
                }
            }
        }
        p++;
    }
    return RT_NULL;
}

static int u1_get_str(const char *s, const char *key, char *out, int outsz)
{
    const char *p = u1_find_value(s, key);
    int n = 0;

    if (!p || *p != '"') return 0;
    p++;
    while (*p && *p != '"')
    {
        char c = *p++;
        if (c == '\\' && *p)
        {
            char e = *p++;
            if (e == 'n') c = '\n';
            else if (e == 't') c = '\t';
            else c = e;
        }
        if (n < outsz - 1) out[n++] = c;
    }
    out[n] = '\0';
    return (*p == '"');
}

static int u1_get_int(const char *s, const char *key, int *val)
{
    const char *p = u1_find_value(s, key);
    long v = 0;
    int sign = 1;

    if (!p) return 0;
    if (*p == '-') { sign = -1; p++; }
    if (*p < '0' || *p > '9') return 0;
    while (*p >= '0' && *p <= '9')
    {
        v = v * 10 + (*p - '0');
        p++;
    }
    *val = (int)(v * sign);
    return 1;
}

/* 解析 "mod" 字段：OOK/ASK -> 1(CMT_MOD_OOK)，FSK -> 2(CMT_MOD_FSK)，缺省 0。
 * 同时兼容数值 1/2。无该字段时返回 0 表示沿用 profile 原样。 */
static int u1_get_mod(const char *s)
{
    char buf[16];
    int v = 0;

    if (u1_get_str(s, "mod", buf, sizeof buf))
    {
        if (!rt_strcmp(buf, "OOK") || !rt_strcmp(buf, "ASK") ||
            !rt_strcmp(buf, "ook") || !rt_strcmp(buf, "ask")) return 1;
        if (!rt_strcmp(buf, "FSK") || !rt_strcmp(buf, "fsk")) return 2;
    }
    if (u1_get_int(s, "mod", &v) && (v == 1 || v == 2)) return v;
    return 0;
}

static const char *u1_mod_name(int mod)
{
    if (mod == 1) return "ASK";
    if (mod == 2) return "FSK";
    return "";
}

/* ------------------------------------------------------------------ */
/* 4) 统一发送出口（唯一调用 rt_device_write 的地方）                    */
/* ------------------------------------------------------------------ */
static void u1_send_line(const char *line, int urgent)
{
    char m[U1_MQ_MSG_SZ];
    int len = 0;

    if (!u1_txq || !line) return;
    while (line[len] && len < U1_MQ_MSG_SZ - 2)
    {
        m[len] = line[len];
        len++;
    }
    if (len == 0) return;
    if (m[len - 1] != '\n') m[len++] = '\n';   /* 自动补齐帧边界 */

    rt_err_t ret = urgent ? rt_mq_urgent(u1_txq, m, len)
                          : rt_mq_send(u1_txq, m, len);
    if (ret != RT_EOK) stat_drop++;
}

int uart1_json_send(const char *line)
{
    if (!u1_txq) return -RT_ERROR;
    u1_send_line(line, 0);
    return RT_EOK;
}

int uart1_json_reply(const char *line)
{
    if (!u1_txq) return -RT_ERROR;
    u1_send_line(line, 1);
    return RT_EOK;
}

int uart1_json_report_lf(int bits, const char *hex)
{
    char m[U1_MQ_MSG_SZ];
    rt_snprintf(m, sizeof m, "{\"ev\":\"lf\",\"bits\":%d,\"data\":\"%s\"}",
                bits, hex ? hex : "");
    return uart1_json_send(m);
}

void uart1_json_dump_stat(void)
{
    rt_kprintf("uart1_json: rx=%u tx=%u drop=%u hb=%d profile=%d\n",
               (unsigned)stat_rx, (unsigned)stat_tx, (unsigned)stat_drop,
               u1_hb_on, si3933_get_profile());
}

static void u1_tx_thread(void *param)
{
    char m[U1_MQ_MSG_SZ];

    while (1)
    {
        rt_ssize_t n = rt_mq_recv(u1_txq, m, sizeof m,
                                  rt_tick_from_millisecond(U1_TX_POLL_MS));
        if (n > 0)
        {
            rt_device_write(u1_dev, 0, m, n);
            stat_tx++;
        }
        else if (u1_hb_on)
        {
            char hb[64];
            rt_snprintf(hb, sizeof hb, "{\"ev\":\"hb\",\"tick\":%u}\n",
                        (unsigned)rt_tick_get());
            rt_device_write(u1_dev, 0, hb, rt_strlen(hb));
            stat_tx++;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 4) 命令分发                                                          */
/* ------------------------------------------------------------------ */
static void u1_handle_line(char *s)
{
    char cmd[32];
    char m[U1_MQ_MSG_SZ];
    char modes[24];
    char op[16];
    int id = -1;
    int profile;
    int addr, val;
    int ch, band, dbm, i, p, moff, ret, rounds;
    int ms, thr, peak, avg, rmin, loop, target, on, group_ms;
    int freq_khz, step_ms, chnl_max;
    int mod, actual_mod, synth;
    rt_uint32_t actual_hz;
    rt_uint16_t chnl;

    stat_rx++;
    if (!u1_get_str(s, "cmd", cmd, sizeof cmd))
    {
        uart1_json_reply("{\"ok\":false,\"err\":\"json\"}");
        return;
    }
    u1_get_int(s, "id", &id);

    if (!rt_strcmp(cmd, "ping"))
    {
        rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d}", id);
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "si3933_cfg"))
    {
        if (!u1_get_int(s, "profile", &profile))
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
        }
        else if (si3933_set_profile(profile) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"profile\",\"id\":%d}", id);
        }
        else
        {
            rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"profile\":%d}",
                        id, si3933_get_profile());
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "get_profile"))
    {
        rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"profile\":%d}",
                    id, si3933_get_profile());
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "si3933_reg"))
    {
        /* 官方 GUI 风格的寄存器级访问：
         *   op=readall             -> 一次读 R0..R22 (23 字节) 返回连续 HEX
         *   op=read,  addr=0..22   -> 读单寄存器返回 val
         *   op=write, addr, val    -> 写单寄存器并回读校验
         *   op=comm,  val=命令字   -> SDI 直接命令 (如 0xC4 恢复默认)
         *   op=rc                  -> 内部 RC 振荡器校准 (0xC2)
         *   op=regs,  addr, vals[] -> 批量写（上位机传逗号分隔 hex 串）
         */
        rt_uint8_t rbytes[23];
        int pos = 0;
        if (!u1_get_str(s, "op", op, sizeof op)) op[0] = '\0';

        if (!rt_strcmp(op, "readall"))
        {
            int a;
            pos = rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"regs\":\"",
                              id);
            for (a = 0; a < 23; a++)
            {
                rbytes[a] = 0u;
                si3933_read_reg((rt_uint8_t)a, &rbytes[a]);
                pos += rt_snprintf(m + pos, sizeof m - (rt_size_t)pos,
                                   "%02X", (unsigned)rbytes[a]);
            }
            rt_snprintf(m + pos, sizeof m - (rt_size_t)pos, "\"}");
        }
        else if (!rt_strcmp(op, "read"))
        {
            rt_uint8_t v = 0u;
            if (!u1_get_int(s, "addr", &addr) || addr < 0 || addr > 22)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
            else
            {
                si3933_read_reg((rt_uint8_t)addr, &v);
                rt_snprintf(m, sizeof m,
                            "{\"ok\":true,\"id\":%d,\"addr\":%d,\"val\":%u}",
                            id, addr, (unsigned)v);
            }
        }
        else if (!rt_strcmp(op, "write"))
        {
            rt_uint8_t v = 0u;
            if (!u1_get_int(s, "addr", &addr) || !u1_get_int(s, "val", &val) ||
                addr < 0 || addr > 22 || val < 0 || val > 255)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
            else
            {
                si3933_write_reg((rt_uint8_t)addr, (rt_uint8_t)val);
                si3933_read_reg((rt_uint8_t)addr, &v);
                rt_snprintf(m, sizeof m,
                            "{\"ok\":true,\"id\":%d,\"addr\":%d,\"val\":%u}",
                            id, addr, (unsigned)v);
            }
        }
        else if (!rt_strcmp(op, "comm"))
        {
            if (!u1_get_int(s, "val", &val) || val < 0 || val > 255)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
            else
            {
                drv_si3933_comm((rt_uint8_t)val);
                rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"comm\":%d}",
                            id, val);
            }
        }
        else if (!rt_strcmp(op, "rc"))
        {
            drv_si3933_rc();
            rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"rc\":1}", id);
        }
        else
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"op\",\"id\":%d}", id);
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "si3933_config"))
    {
        /* 整份配置 JSON 读写（扁平键值 r0..r22，零 malloc，复用 u1_get_int）：
         *   {"cmd":"si3933_config","op":"get"}                 -> 回读整份 r0..r22
         *   {"cmd":"si3933_config","op":"set","r0":..,...}     -> 逐寄存器写入未传的保持原值，
         *                                                         只读寄存器自动跳过，回读整份返回
         * 只读寄存器：R10..R15(RSSI/F_WAKE/校准)、R20(reserved)、R22(RC_OSC_TAPS_EXTD)。 */
        static const char ro_mask[23] = {
            0,0,0,0,0,0,0,0,0,0, 1,1,1,1,1,1, 0,0,0,0, 1,0,1
        };
        rt_uint8_t rb[23];
        char key[8];
        int a, pos, skipped = 0;

        if (!u1_get_str(s, "op", op, sizeof op)) op[0] = '\0';

        if (!rt_strcmp(op, "set"))
        {
            for (a = 0; a < 23; a++)
            {
                rt_snprintf(key, sizeof key, "r%d", a);
                if (!u1_get_int(s, key, &val) || val < 0 || val > 255) continue;
                if (ro_mask[a]) { skipped++; continue; }
                si3933_write_reg((rt_uint8_t)a, (rt_uint8_t)val);
            }
        }
        pos = rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"skipped\":%d",
                          id, skipped);
        for (a = 0; a < 23; a++)
        {
            if (pos >= (int)sizeof m - 24) break;
            rb[a] = 0u;
            si3933_read_reg((rt_uint8_t)a, &rb[a]);
            pos += rt_snprintf(m + pos, sizeof m - (rt_size_t)pos,
                               ",\"r%d\":%u", a, (unsigned)rb[a]);
        }
        rt_snprintf(m + pos, sizeof m - (rt_size_t)pos, "}");
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "get_rule"))
    {
        struct si3933_rule r;
        struct si3933_decode_param p;
        rt_uint32_t samples, rounds, skips;
        rt_bool_t learned;
        si3933_decoder_get_rule(&r);
        si3933_decoder_get_param(&p);
        si3933_decoder_get_learn_info(&samples, &rounds, &learned, &skips);
        rt_snprintf(m, sizeof m,
                    "{\"ok\":true,\"id\":%d,\"b0min\":%d,\"b0max\":%d,"
                    "\"b1min\":%d,\"b1max\":%d,\"idle\":%d,\"minbits\":%d,"
                    "\"auto\":%d,\"learned\":%d,\"samples\":%d,\"rounds\":%d,\"skips\":%d,"
                    "\"idle_sample\":%d}",
                    id, (int)r.bit0_min_us, (int)r.bit0_max_us,
                    (int)r.bit1_min_us, (int)r.bit1_max_us,
                    (int)r.idle_us, (int)r.min_bits,
                    (int)si3933_decoder_get_auto_learn(), (int)learned,
                    (int)samples, (int)rounds, (int)skips,
                    (int)p.idle_sample_us);
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "set_rule"))
    {
        struct si3933_rule r;
        int v;
        int dft = 0;

        if (u1_get_int(s, "default", &dft) && dft)
        {
            si3933_decoder_reset_rule();
        }
        else
        {
            si3933_decoder_get_rule(&r);
            if (u1_get_int(s, "b0min", &v))   r.bit0_min_us = (rt_uint32_t)v;
            if (u1_get_int(s, "b0max", &v))   r.bit0_max_us = (rt_uint32_t)v;
            if (u1_get_int(s, "b1min", &v))   r.bit1_min_us = (rt_uint32_t)v;
            if (u1_get_int(s, "b1max", &v))   r.bit1_max_us = (rt_uint32_t)v;
            if (u1_get_int(s, "idle", &v))    r.idle_us     = (rt_uint32_t)v;
            if (u1_get_int(s, "minbits", &v)) r.min_bits    = (rt_uint32_t)v;
            if (si3933_decoder_set_rule(&r) != 0)
            {
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"rule\",\"id\":%d}", id);
                uart1_json_reply(m);
                return;
            }
        }
        /* 自动学习控制：auto=0/1、learn=1(立即学习)、learnreset=1(清空学习) */
        if (u1_get_int(s, "auto", &v))
            si3933_decoder_set_auto_learn(v ? RT_TRUE : RT_FALSE);
        if (u1_get_int(s, "learnreset", &v) && v)
            si3933_decoder_learn_reset();
        if (u1_get_int(s, "learn", &v) && v)
            si3933_decoder_learn_now();
        /* 空闲降频控制：idle_sample=0 禁用降频(常驻高频采样)，2..500=空闲采样周期 us */
        if (u1_get_int(s, "idle_sample", &v))
        {
            struct si3933_decode_param p;
            si3933_decoder_get_param(&p);
            p.idle_sample_us = (rt_uint32_t)v;
            si3933_decoder_set_param(&p);
        }

        {
            struct si3933_decode_param p;
            rt_uint32_t samples, rounds, skips;
            rt_bool_t learned;
            si3933_decoder_get_rule(&r);
            si3933_decoder_get_param(&p);
            si3933_decoder_get_learn_info(&samples, &rounds, &learned, &skips);
            rt_snprintf(m, sizeof m,
                        "{\"ok\":true,\"id\":%d,\"b0min\":%d,\"b0max\":%d,"
                        "\"b1min\":%d,\"b1max\":%d,\"idle\":%d,\"minbits\":%d,"
                        "\"auto\":%d,\"learned\":%d,\"samples\":%d,\"rounds\":%d,\"skips\":%d,"
                        "\"idle_sample\":%d}",
                        id, (int)r.bit0_min_us, (int)r.bit0_max_us,
                        (int)r.bit1_min_us, (int)r.bit1_max_us,
                        (int)r.idle_us, (int)r.min_bits,
                        (int)si3933_decoder_get_auto_learn(), (int)learned,
                        (int)samples, (int)rounds, (int)skips,
                        (int)p.idle_sample_us);
            uart1_json_reply(m);
        }
    }
    else if (!rt_strcmp(cmd, "stat"))
    {
        rt_snprintf(m, sizeof m,
                    "{\"ok\":true,\"id\":%d,\"rx\":%u,\"tx\":%u,\"drop\":%u}",
                    id, (unsigned)stat_rx, (unsigned)stat_tx, (unsigned)stat_drop);
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_rssi"))
    {
        ch = 0;
        ms = 0;
        u1_get_int(s, "ch", &ch);
        u1_get_int(s, "ms", &ms);
        if (ms > 0)
        {
            peak = -128; avg = -128; rmin = -128;
            if (cmt_detect_probe_rssi(ch, (rt_uint32_t)ms,
                                      &peak, &avg, &rmin) != RT_EOK)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"ch\",\"id\":%d}", id);
            else
                rt_snprintf(m, sizeof m,
                    "{\"ok\":true,\"id\":%d,\"ch\":%d,\"ms\":%d,"
                    "\"rssi\":%d,\"peak\":%d,\"avg\":%d,\"min\":%d,\"thr\":%d}",
                    id, ch, ms, peak, peak, avg, rmin, cmt_detect_get_threshold());
        }
        else if (cmt_detect_read_rssi(ch, &dbm) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"ch\",\"id\":%d}", id);
        }
        else
        {
            rt_snprintf(m, sizeof m,
                "{\"ok\":true,\"id\":%d,\"ch\":%d,\"rssi\":%d,\"thr\":%d}",
                id, ch, dbm, cmt_detect_get_threshold());
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_thr"))
    {
        /* 无 thr 字段则只查询；带 thr 则设置门限（-120..0，建议 -100~-90）。
         * 上位机每个命令都随请求带 dwell，这里同步一次，保证固件兜底值与上位机一致。 */
        if (u1_get_int(s, "thr", &thr) && cmt_detect_set_threshold(thr) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"thr\",\"id\":%d}", id);
        }
        else if (u1_get_int(s, "dwell", &ms) && cmt_detect_set_dwell(ms) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"dwell\",\"id\":%d}", id);
        }
        else
        {
            rt_snprintf(m, sizeof m,
                        "{\"ok\":true,\"id\":%d,\"thr\":%d,\"dwell\":%d}",
                        id, cmt_detect_get_threshold(), cmt_detect_get_dwell());
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_dwell"))
    {
        /* 无 dwell 字段则只查询；带 dwell 则设置每频点驻留(1..5000ms) */
        int dwell = 0;
        if (u1_get_int(s, "dwell", &dwell) && cmt_detect_set_dwell(dwell) != RT_EOK)
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"dwell\",\"id\":%d}", id);
        else
            rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"dwell\":%d}",
                        id, cmt_detect_get_dwell());
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_apply"))
    {
        /* 选中命中频段 -> 配置到指定通道（ch, band=频段idx, profile=解调配置idx,
         * mod 可选 "OOK"/"ASK"/"FSK" 或 1/2：指定调制时优先选该频段同调制 bank，
         * 否则用目标频点 + 最接近同调制 bank 合成，让任意频点都能二选一） */
        ch = 0;
        band = 0;
        profile = -1;
        actual_mod = 0;
        synth = 0;
        u1_get_int(s, "ch", &ch);
        u1_get_int(s, "band", &band);
        u1_get_int(s, "profile", &profile);
        mod = u1_get_mod(s);
        ret = cmt_detect_apply_band(ch, band, profile, mod,
                                    &actual_mod, &synth);
        if (ret == -RT_EBUSY)
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"busy\",\"id\":%d}", id);
        else if (ret != RT_EOK)
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
        else
        {
            const struct cmt_band_cfg *pb = cmt_detect_get_band(band);
            const char *mn = u1_mod_name(actual_mod);
            rt_snprintf(m, sizeof m,
                "{\"ok\":true,\"id\":%d,\"ch\":%d,\"band\":%d,"
                "\"name\":\"%s\",\"mod\":\"%s\",\"synth\":%d}",
                id, ch, band, pb ? pb->name : "", mn, synth);
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_freq"))
    {
        /* 按上位机配置频率(单位 kHz)自动匹配最接近 RFPDK bank + FH 微调并驻留 RX。
         * ch=0..chnum-1, freq_khz=300000..950000, profile<0 默认 0,
         * mod 可选 "OOK"/"ASK"/"FSK" 或 1/2：指定后按调制选/合成 bank。 */
        ch = 0;
        freq_khz = 0;
        profile = -1;
        actual_hz = 0u;
        chnl = 0u;
        band = -1;
        actual_mod = 0;
        synth = 0;
        u1_get_int(s, "ch", &ch);
        u1_get_int(s, "freq_khz", &freq_khz);
        u1_get_int(s, "profile", &profile);
        mod = u1_get_mod(s);
        ret = cmt_detect_apply_freq(ch, (rt_uint32_t)freq_khz * 1000u,
                                    profile, mod, &actual_hz, &band, &chnl,
                                    &actual_mod, &synth);
        if (ret == -RT_EBUSY)
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"busy\",\"id\":%d}", id);
        else if (ret != RT_EOK)
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
        else
        {
            const struct cmt_band_cfg *pb = cmt_detect_get_band(band);
            const char *mn = u1_mod_name(actual_mod);
            rt_snprintf(m, sizeof m,
                "{\"ok\":true,\"id\":%d,\"ch\":%d,\"band\":%d,\"chnl\":%u,"
                "\"name\":\"%s\",\"mod\":\"%s\",\"synth\":%d,\"freq_khz\":%u,"
                "\"req_khz\":%d,\"diff_khz\":%d}",
                id, ch, band, (unsigned)chnl, pb ? pb->name : "", mn, synth,
                (unsigned)(actual_hz / 1000u), freq_khz,
                (int)(actual_hz / 1000u) - freq_khz);
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_bands"))
    {
        int off = 0;
        off += rt_snprintf(m + off, sizeof m - (rt_size_t)off,
                           "{\"ok\":true,\"id\":%d,\"thr\":%d,\"dwell\":%d,\"target\":%d,\"chnum\":%d,\"bands\":[",
                           id, cmt_detect_get_threshold(), cmt_detect_get_dwell(),
                           cmt_detect_get_target(), cmt_detect_get_ch_num());
        for (i = 0; i < (int)CMT_DETECT_BAND_NUM; i++)
        {
            const struct cmt_band_cfg *pb = cmt_detect_get_band(i);
            if (!pb) break;
            modes[0] = '\0';
            moff = 0;
            for (p = 0; p < (int)CMT_DETECT_MAX_PROFILES; p++)
            {
                if (p >= (int)pb->profile_num || !pb->profiles[p]) break;
                moff += rt_snprintf(modes + moff, sizeof modes - (rt_size_t)moff,
                                    "%s%s", p ? "/" : "", pb->profiles[p]->mod_name);
            }
            off += rt_snprintf(m + off, sizeof m - (rt_size_t)off,
                "%s{\"idx\":%d,\"name\":\"%s\",\"base\":%u,\"span\":%u,"
                "\"ready\":%s,\"modes\":\"%s\"}",
                i ? "," : "", i, pb->name, (unsigned)pb->base_hz,
                (unsigned)((pb->hi_hz - pb->base_hz) / 1000u),
                (pb->profile_num > 0 && pb->profiles[0]) ? "true" : "false",
                modes);
        }
        rt_snprintf(m + off, sizeof m - (rt_size_t)off, "]}");
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_scan"))
    {
        ch = 0;
        band = -1;
        rounds = 1;
        loop = 0;
        u1_get_int(s, "ch", &ch);
        u1_get_int(s, "band", &band);
        u1_get_int(s, "rounds", &rounds);
        /* loop=1：一轮未凑满 target 组时排除已锁定组继续下一轮，直到 cmt_stop */
        u1_get_int(s, "loop", &loop);
        if (u1_get_int(s, "thr", &thr) && cmt_detect_set_threshold(thr) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"thr\",\"id\":%d}", id);
            uart1_json_reply(m);
            return;
        }
        if (u1_get_int(s, "dwell", &ms) && cmt_detect_set_dwell(ms) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"dwell\",\"id\":%d}", id);
            uart1_json_reply(m);
            return;
        }
        if (u1_get_int(s, "target", &target) && cmt_detect_set_target(target) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"target\",\"id\":%d}", id);
            uart1_json_reply(m);
            return;
        }
        ret = cmt_detect_start(ch, band, rounds, loop);
        if (ret == -RT_EBUSY)
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"busy\",\"id\":%d}", id);
        else if (ret != RT_EOK)
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
        else
            rt_snprintf(m, sizeof m,
                        "{\"ok\":true,\"id\":%d,\"thr\":%d,\"dwell\":%d,\"target\":%d,\"loop\":%d}",
                        id, cmt_detect_get_threshold(), cmt_detect_get_dwell(),
                        cmt_detect_get_target(), loop);
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_stop"))
    {
        /* 停止持续轮询：扫描线程会在当前频段扫描结束后退出并上报 rf_done */
        cmt_detect_stop();
        rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d}", id);
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_fastscan"))
    {
        /* 快速全频段扫频：on=1 启动（ch/thr/step_ms/chnl_max），
         * on=0 停止，缺省只查询状态。事件经 ev=fs_start/fs_band/fs_hit/fs_done 上报。 */
        on = -1;
        ch = 0;
        thr = -60;
        step_ms = 6;
        chnl_max = 16;
        u1_get_int(s, "on", &on);
        u1_get_int(s, "ch", &ch);
        u1_get_int(s, "thr", &thr);
        u1_get_int(s, "step_ms", &step_ms);
        u1_get_int(s, "chnl_max", &chnl_max);
        if (on == 1) {
            ret = cmt_fastscan_start(ch, thr, step_ms, chnl_max);
            if (ret == -RT_EBUSY)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"busy\",\"id\":%d}", id);
            else if (ret != RT_EOK)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
            else
                rt_snprintf(m, sizeof m,
                    "{\"ok\":true,\"id\":%d,\"on\":1,\"ch\":%d,\"thr\":%d,"
                    "\"step_ms\":%d,\"chnl_max\":%d}",
                    id, ch, thr, step_ms, chnl_max);
        } else if (on == 0) {
            cmt_fastscan_stop();
            rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"on\":0}", id);
        } else {
            rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"on\":%d}",
                        id, cmt_fastscan_is_on());
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_baud"))
    {
        /* 独立 Manchester 波特率识别（不合并进常见频率扫描）：
         * on=1 启动（ch/band/thr/group_ms），on=0 停止，缺省只查询状态。 */
        on = -1;
        ch = 0;
        band = -1;
        thr = cmt_detect_get_threshold();
        group_ms = cmt_detect_get_dwell();
        u1_get_int(s, "on", &on);
        u1_get_int(s, "ch", &ch);
        u1_get_int(s, "band", &band);
        u1_get_int(s, "thr", &thr);
        u1_get_int(s, "group_ms", &group_ms);
        if (on == 1) {
            ret = cmt_baud_start(ch, band, thr, group_ms);
            if (ret == -RT_EBUSY)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"busy\",\"id\":%d}", id);
            else if (ret != RT_EOK)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
            else
                rt_snprintf(m, sizeof m,
                    "{\"ok\":true,\"id\":%d,\"on\":1,\"ch\":%d,\"band\":%d,"
                    "\"thr\":%d,\"group_ms\":%d}",
                    id, ch, band, thr, group_ms);
        } else if (on == 0) {
            cmt_baud_stop();
            rt_snprintf(m, sizeof m, "{\"ok\":true,\"id\":%d,\"on\":0}", id);
        } else {
            rt_snprintf(m, sizeof m,
                "{\"ok\":true,\"id\":%d,\"on\":%d,\"baud\":%d}",
                id, cmt_baud_is_on(), cmt_baud_get_last());
        }
        uart1_json_reply(m);
    }
    else if (!rt_strcmp(cmd, "cmt_refine"))
    {
        /* 选中频点细分：ch=0..chnum-1, band=频段idx, profile=解调配置idx */
        ch = 0;
        band = 0;
        profile = -1;
        u1_get_int(s, "ch", &ch);
        u1_get_int(s, "band", &band);
        u1_get_int(s, "profile", &profile);
        if (u1_get_int(s, "thr", &thr) && cmt_detect_set_threshold(thr) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"thr\",\"id\":%d}", id);
        }
        else if (u1_get_int(s, "dwell", &ms) && cmt_detect_set_dwell(ms) != RT_EOK)
        {
            rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"dwell\",\"id\":%d}", id);
        }
        else
        {
            ret = cmt_detect_refine(ch, band, profile);
            if (ret == -RT_EBUSY)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"busy\",\"id\":%d}", id);
            else if (ret != RT_EOK)
                rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"arg\",\"id\":%d}", id);
            else
                rt_snprintf(m, sizeof m,
                    "{\"ok\":true,\"id\":%d,\"ch\":%d,\"band\":%d,\"profile\":%d,\"thr\":%d,\"dwell\":%d}",
                    id, ch, band, profile < 0 ? 0 : profile,
                    cmt_detect_get_threshold(), cmt_detect_get_dwell());
        }
        uart1_json_reply(m);
    }
    else
    {
        rt_snprintf(m, sizeof m, "{\"ok\":false,\"err\":\"cmd\",\"id\":%d}", id);
        uart1_json_reply(m);
    }
}

/* ------------------------------------------------------------------ */
/* 1) + 2) UART 设备层与加固版行帧层                                    */
/* ------------------------------------------------------------------ */
static rt_err_t u1_rx_indicate(rt_device_t dev, rt_size_t size)
{
    rt_sem_release(&u1_rx_sem);
    return RT_EOK;
}

static void u1_rx_thread(void *param)
{
    char ch;

    while (1)
    {
        if (rt_sem_take(&u1_rx_sem,
                        rt_tick_from_millisecond(U1_HALF_LINE_TMO_MS)) != RT_EOK)
        {
            /* 半行超时：丢弃残留，避免下次请求被拼成错行 */
            u1_pos = 0;
            u1_overflow = 0;
            continue;
        }

        while (rt_device_read(u1_dev, -1, &ch, 1) == 1)
        {
            if (ch == '\n')
            {
                if (!u1_overflow)
                {
                    u1_line[u1_pos] = '\0';
                    u1_handle_line(u1_line);
                }
                u1_pos = 0;
                u1_overflow = 0;        /* 遇边界重新同步 */
            }
            else if (ch != '\r')
            {
                if (u1_pos < U1_LINE_MAX - 1) u1_line[u1_pos++] = ch;
                else u1_overflow = 1;   /* 超长整行作废，不解析 */
            }
        }
    }
}

static int uart1_json_init(void)
{
    rt_thread_t tid;

    u1_dev = rt_device_find(U1_DEV_NAME);
    if (!u1_dev)
    {
        rt_kprintf("uart1_json: device %s not found\n", U1_DEV_NAME);
        return -RT_ERROR;
    }

    u1_txq = rt_mq_create("u1tx", U1_MQ_MSG_SZ, U1_MQ_MAX_MSG, RT_IPC_FLAG_FIFO);
    if (!u1_txq)
    {
        rt_kprintf("uart1_json: mq create failed\n");
        return -RT_ERROR;
    }

    rt_sem_init(&u1_rx_sem, "u1rx", 0, RT_IPC_FLAG_FIFO);
    rt_device_open(u1_dev, RT_DEVICE_FLAG_INT_RX);
    rt_device_set_rx_indicate(u1_dev, u1_rx_indicate);

    tid = rt_thread_create("u1tx", u1_tx_thread, RT_NULL,
                           U1_TX_STACK, U1_TX_PRIO, 20);
    if (tid) rt_thread_startup(tid);

    tid = rt_thread_create("u1rx", u1_rx_thread, RT_NULL,
                           U1_RX_STACK, U1_RX_PRIO, 20);
    if (tid) rt_thread_startup(tid);

    rt_kprintf("uart1_json: %s ready (NDJSON, rx rb 512, tx mq %dx%d)\n",
               U1_DEV_NAME, U1_MQ_MAX_MSG, U1_MQ_MSG_SZ);
    return RT_EOK;
}
INIT_APP_EXPORT(uart1_json_init);

/* ------------------------------------------------------------------ */
/* msh 测试命令：验证主动上报与统计                                      */
/* ------------------------------------------------------------------ */
static int u1json(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("usage: u1json [report|stat|hb <0|1>]\n");
        return 0;
    }
    if (!rt_strcmp(argv[1], "report"))
    {
        uart1_json_report_lf(157, "2428D4A1B2C3D4E5");
        rt_kprintf("uart1: event frame queued\n");
    }
    else if (!rt_strcmp(argv[1], "stat"))
    {
        uart1_json_dump_stat();
    }
    else if (!rt_strcmp(argv[1], "hb"))
    {
        u1_hb_on = (argc > 2 && argv[2][0] == '1') ? 1 : 0;
        rt_kprintf("uart1: heartbeat %s\n", u1_hb_on ? "on" : "off");
    }
    return 0;
}
MSH_CMD_EXPORT(u1json, uart1 json bridge test);
