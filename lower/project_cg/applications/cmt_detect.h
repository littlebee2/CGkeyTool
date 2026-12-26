/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_detect.h - 近距离遥控钥匙载波频率与调制信号检测（CMT2300A 多频段）
 *
 * 工作方式：
 *   1) 逐频段写入 RFPDK 生成的频率区寄存器(0x18~0x1F)，进入 RX；
 *   2) 用快速跳频(FREQ_OFS/FREQ_CHNL)粗扫 RSSI 找载波峰，再精扫定频点；
 *   3) 在峰值频点采集 DOUT 边沿脉宽，估计码元宽度/波特率并判别调制类型；
 *   4) 通过 UART1 NDJSON 主动上报 {"ev":"rf",...} / {"ev":"rf_done",...}。
 *
 * 重要前提：
 *   CMT2300A 的每频段频率区寄存器必须由 RFPDK 针对该频点与匹配网络生成，
 *   不能靠 FREQ_OFS/FREQ_CHNL 从 433.92MHz 跨到 315MHz。下表 433.92M 已填
 *   现有已验证 bank，其余频段 bank_valid=0 表示待填（扫描时自动跳过）。
 *   另外 PCB 上的射频前端(滤波/匹配/天线)决定实际可扫频段，近距离影响较小。
 */
#ifndef __CMT_DETECT_H__
#define __CMT_DETECT_H__

#include <rtthread.h>

#define CMT_DETECT_BAND_NUM     20u
#define CMT_DETECT_BAND_NAME    16
#define CMT_DETECT_MAX_PROFILES 2u

struct cmt_bank_set;

/* 调制类型 */
#define CMT_MOD_NONE            0u   /* 无信号（RSSI 低于门限） */
#define CMT_MOD_OOK             1u   /* 幅移键控（OOK 解调 bank） */
#define CMT_MOD_FSK             2u   /* 频移键控（FSK 解调 bank） */
#define CMT_MOD_CW              3u   /* 未调制载波（RSSI 稳、无码流） */
#define CMT_MOD_UNKNOWN         4u   /* 有边沿但脉宽杂乱，需换解调 bank 复测 */

/* 频段配置：每个频段挂 1~2 套完整 RFPDK 6-bank 配置（如 ASK + FSK），
 * 扫描时先用 profiles[0] 找载波，再在峰值频点逐套试解调，按码流稳定性判调制。
 * profiles[0] == RT_NULL 表示该频段尚未填 bank，扫描跳过。 */
struct cmt_band_cfg {
    const char *name;
    rt_uint32_t base_hz;             /* 基准频点（bank 对应频点） */
    rt_uint32_t lo_hz;               /* 粗扫起点 */
    rt_uint32_t hi_hz;               /* 粗扫终点 */
    rt_uint8_t  profile_num;
    const struct cmt_bank_set *profiles[CMT_DETECT_MAX_PROFILES];
};

/* 单次检测结果（每个命中频点上报一次） */
struct cmt_detect_result {
    rt_bool_t   found;               /* RT_TRUE=发现有效载波 */
    rt_int32_t  band_idx;
    char        band[CMT_DETECT_BAND_NAME];
    rt_uint32_t freq_hz;             /* 峰值频点 Hz */
    rt_int32_t  rssi_dbm;            /* 峰值 RSSI (dBm) */
    rt_int32_t  rssi_max;
    rt_int32_t  rssi_min;
    rt_int32_t  rssi_span;           /* 采样窗内 RSSI 起伏(dB)，OOK/ASK 判别主特征 */
    rt_uint32_t mod;                 /* CMT_MOD_* */
    rt_uint32_t baud;                /* 内部估计码元速率 bps（仅供 det_score 判分，不上报） */
    rt_uint32_t width_us;            /* 中位脉宽 us：上报原始值，上位机据此算波特率 */
    rt_uint32_t jitter_pct;          /* 脉宽抖动百分比 (0~100) */
    rt_uint16_t edges;               /* 采样窗内 DOUT 边沿数 */
    rt_uint16_t chnl;                /* 细分命中的 FH_CHANNEL（0=RFPDK 基准频点） */
    rt_int32_t  rssi_gap;            /* RSSI 双峰间距(dB)，OOK 强特征 */
    rt_uint8_t  low_pct;             /* 低电平簇样本占比(%) */
    rt_uint8_t  bimodal;             /* RSSI 双峰特征成立 */
    rt_uint8_t  conf;                /* 调制判别置信度 0..100 */
    rt_uint32_t ask_score;           /* ASK-bank 试解调最优得分 */
    rt_uint32_t fsk_score;           /* FSK-bank 试解调最优得分 */
    const char *why;                 /* 判别依据短串（静态字符串） */
};

/* 异步启动扫描：band_idx < 0 表示扫全部有效频段，否则只扫指定频段。
 * rounds 为扫描轮数(<=0 视为 1)，命中即提前结束；立即返回，
 * 结果由后台线程经 uart1_json_send 主动上报。
 * 返回 -RT_EBUSY 表示上一次扫描尚未结束。 */
int  cmt_detect_start(int ch, int band_idx, int rounds);

/* 三通道分频点守望 + 码流交叉确认：把 3 个候选频段(band0/1/2，各自通道 0/1/2，
 * -1 表示跳过该路)分别整组写入对应通道并同时驻留 RX，在一个驻留窗内并行采
 * 三路 RSSI 与 DOUT 码流，各自试解调判码流稳定性(det_score)。
 * 交叉确认：只有解出稳定码流(score>0)的通道才算真命中，RSSI 强但无稳定
 * 码流的判为邻道/失谐干扰，用来剔除「一串相邻频点同时命中」的假象。
 * 每路上报一条 ev=rf_watch(带 ch/slot/score/stream_ok/winner)，最后上报
 * ev=rf_watch_done(带 winner 通道与频段)。异步执行，立即返回。 */
int  cmt_detect_watch(int band0, int band1, int band2);

/* 在选中频段上细分找最精准频点：以 RFPDK 基准频点为起点，按 2.5kHz/步
 * 向上逐点驻留 cmt_detect_get_dwell() ms（默认 200ms）采 RSSI 峰值，
 * 取最强点驻留 RX 并上报精确频点。
 * AN197 的 FH_CHANNEL 为无符号加法，只能向上偏移；profile<0 用 profiles[0]。
 * 异步执行，立即返回；扫描/细分进行中返回 -RT_EBUSY。 */
int  cmt_detect_refine(int ch, int band_idx, int profile);

/* 可用通道数（对应 cmt2300a_device.h 的 CMT_CH_NUM，界面按 1..N 显示） */
int  cmt_detect_get_ch_num(void);

/* 把选中频段的指定解调配置整组写入某通道并驻留 RX（不扫描、不自动切走）。
 * profile < 0 默认用 profiles[0]；扫描进行中返回 -RT_EBUSY。 */
int  cmt_detect_apply_band(int ch, int band_idx, int profile);

/* 当前是否正在扫描 */
int  cmt_detect_busy(void);

/* 读取当前频点瞬时 RSSI(dbm)，用于单频点探测 */
int  cmt_detect_read_rssi(int ch, int *dbm);

/* 连续采样 ms 毫秒 RSSI，返回峰值/均值/谷值，用于实板确认底噪、选门限 */
int  cmt_detect_probe_rssi(int ch, rt_uint32_t ms, int *peak, int *avg, int *min);

/* 运行时 RSSI 检测门限(dBm)：默认 -95（-100~-90 区间中点），
 * 有效范围 -120..0；set 返回 -RT_EINVAL 表示越界。 */
int  cmt_detect_get_threshold(void);
int  cmt_detect_set_threshold(int dbm);

/* 每频点驻留时间(ms)：默认 200ms，扫描/细分/守望共用，运行时可调，
 * 有效范围 1..5000；上位机每次命令携带 dwell 为主控，此值是未带 dwell 时的兜底。
 * RSSI 统计在驻留窗内等间隔抽最多 200 点，DOUT 边沿在整个窗口内持续累积，
 * 不受数组长度限制；set 越界返回 -RT_EINVAL。 */
int  cmt_detect_get_dwell(void);
int  cmt_detect_set_dwell(int ms);

/* 取频段表某项（供上位机 JSON 查询，越界返回 RT_NULL） */
const struct cmt_band_cfg *cmt_detect_get_band(int idx);

/* 打印频段表与 bank 填写状态到 console */
void cmt_detect_dump_bands(void);

/* 初始化（INIT_APP_EXPORT 自动调用） */
int  cmt_detect_init(void);

#endif /* __CMT_DETECT_H__ */
