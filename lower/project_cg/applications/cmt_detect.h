/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_detect.h - 近距离遥控钥匙常见频率细变频锁定（CMT2300A）
 *
 * 固定常见频率流程（后台线程，非阻塞）：
 *   只扫描 4 组常见频率：433.92M / 433.660M / 434.200M / 315.00M；
 *   每组分配 3s（上位机可调）按 2.5kHz/步细变频扫 FH_CHANNEL 0..16；
 *   任一点 RSSI > 锁定门限(默认 -30dBm) 即锁定该组并立即切下一组；
 *   一轮未凑满指定组数(默认 2 组)时，下一轮排除已锁定组继续细变频，
 *   直到凑满指定组数或收到 cmt_stop。
 *   通过 UART1 NDJSON 主动上报 ev=rf_start / rf_tune / rf_round / rf / rf_done。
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

/* 常见频率细变频锁定参数 */
#define CMT_DETECT_TARGET_DEF      2u      /* 需要锁定的频率组数（上位机可配 1..4） */
#define CMT_DETECT_TARGET_MAX      4u
#define CMT_DETECT_LOCK_THR_DEF   (-30)    /* 锁定门限(dBm)：RSSI > 此值即锁定，默认 -30 */
#define CMT_DETECT_GROUP_MS_DEF    3000u   /* 每组细变频总时长(ms)，默认 3000ms */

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

/* 单次检测结果（每轮细扫上报一次） */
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
    rt_uint16_t max_run;             /* 最长连续「规律编码」相邻脉宽对数（>=8 成立） */
    rt_uint8_t  regular;             /* 1=检出规律编码 */
    rt_uint8_t  locked;              /* 1=RSSI 超锁定门限，已锁定该组 */
    rt_uint8_t  stage;               /* 1=第一阶段识别 2=常见频率细变频 */
    rt_uint8_t  slot;                /* 第二阶段所属候选组序号 0..1 */
    rt_uint16_t chnl;                /* 细分命中的 FH_CHANNEL（0=RFPDK 基准频点） */
    rt_int32_t  rssi_gap;            /* RSSI 双峰间距(dB)，OOK 强特征 */
    rt_uint8_t  low_pct;             /* 低电平簇样本占比(%) */
    rt_uint8_t  bimodal;             /* RSSI 双峰特征成立 */
    rt_uint8_t  conf;                /* 调制判别置信度 0..100 */
    rt_uint32_t ask_score;           /* ASK-bank 试解调最优得分 */
    rt_uint32_t fsk_score;           /* FSK-bank 试解调最优得分 */
    rt_uint32_t streak;              /* 最长连续超门限采样次数(稳定性判据) */
    rt_int32_t  snr;                 /* 峰值高出底噪的幅度(dB) */
    const char *why;                 /* 判别依据短串（静态字符串） */
};

/* 异步启动常见频率细变频锁定扫描：固定扫 4 组常见频率，每组 3s 细变频，
 * RSSI > 锁定门限即锁定并切下一组；一轮未凑满 target 组时排除已锁定组
 * 继续下一轮，直到凑满 target 或 cmt_detect_stop()。
 * rounds 为最大轮数(<=0 视为 1)，loop>0 时不限轮数持续轮询。
 * 立即返回，结果由后台线程经 uart1_json_send 主动上报。
 * 返回 -RT_EBUSY 表示上一次扫描尚未结束。 */
int  cmt_detect_start(int ch, int band_idx, int rounds, int loop);

/* 停止持续轮询（loop 模式下由上位机下发 cmt_stop） */
int  cmt_detect_stop(void);

/* 在选中频段上细分找最精准频点：以 RFPDK 基准频点为起点，按 2.5kHz/步
 * 向上逐点快采 RSSI，取最强点驻留 RX 并上报精确频点。
 * AN197 的 FH_CHANNEL 为无符号加法，只能向上偏移；profile<0 用 profiles[0]。
 * 异步执行，立即返回；扫描/细分进行中返回 -RT_EBUSY。 */
int  cmt_detect_refine(int ch, int band_idx, int profile);

/* 可用通道数（对应 cmt2300a_device.h 的 CMT_CH_NUM，界面按 1..N 显示） */
int  cmt_detect_get_ch_num(void);

/* 把选中频段的指定解调配置整组写入某通道并驻留 RX（不扫描、不自动切走）。
 * profile < 0 默认用 profiles[0]；mod>0 时按调制选 profile(1=OOK/ASK,2=FSK)，
 * 该频段无对应调制则用目标频点+最接近同调制 bank 合成；扫描进行中返回 -RT_EBUSY。
 * actual_mod 可空，返回实际写入的调制(1=OOK/ASK,2=FSK)；synth 可空，1=合成 bank。 */
int  cmt_detect_apply_band(int ch, int band_idx, int profile, int mod,
                           int *actual_mod, int *synth);

/* 按指定频率(Hz)自动匹配最接近的 RFPDK 6-bank，再用 FH_CHANNEL 2.5kHz 步进微调
 * 并驻留 RX（不扫描、不自动切走）。actual_hz 返回实际可合成频点，band_idx/chnl 可空。
 * CMT2300A 的 FH_CHANNEL 只能从 bank 基准频点向上偏移 0..+40kHz，因此按最近误差选取。
 * mod>0 时按调制选/合成 bank(1=OOK/ASK,2=FSK)；actual_mod/synth 可空。
 * 扫描/波特率识别进行中返回 -RT_EBUSY；超出可配置范围返回 -RT_EINVAL。 */
int  cmt_detect_apply_freq(int ch, rt_uint32_t freq_hz, int profile, int mod,
                           rt_uint32_t *actual_hz, int *band_idx,
                           rt_uint16_t *chnl, int *actual_mod, int *synth);

/* 最近一次 apply_freq/apply_band 实际写入的频点(Hz)与频段/细调序号，供上报使用 */
rt_uint32_t cmt_detect_get_applied_freq(void);
int         cmt_detect_get_applied_band(void);
rt_uint16_t cmt_detect_get_applied_chnl(void);

/* 当前是否正在扫描 */
int  cmt_detect_busy(void);

/* 底层频段配置 helper，仅供独立波特率识别模块 cmt_baud.c 复用：
 * fast=0 完整写 6-bank + 设 FH_CHANNEL + GO_RX；fast=1 同 bank 内轻量切频。 */
int  cmt_detect_tune_band(int ch, int band_idx, int profile,
                          rt_uint16_t chnl, int fast);

/* 读取当前频点瞬时 RSSI(dbm)，用于单频点探测 */
int  cmt_detect_read_rssi(int ch, int *dbm);

/* 底层 DOUT 边沿缓冲 helper，供 cmt_fastscan 双 bank 试解调 + 波形上报复用：
 * edge_reset 清空某通道边沿缓冲；edge_drain 取出时序脉宽(us)与边沿后电平(0/1)，
 * 返回取出条数，max 为两个数组容量。波形即「交替电平 + 各段脉宽」。 */
int  cmt_detect_edge_reset(int ch);
int  cmt_detect_edge_drain(int ch, rt_uint32_t *widths, rt_uint8_t *levels, int max);

/* 连续采样 ms 毫秒 RSSI，返回峰值/均值/谷值，用于实板确认底噪、选门限 */
int  cmt_detect_probe_rssi(int ch, rt_uint32_t ms, int *peak, int *avg, int *min);

/* 运行时锁定门限(dBm)：默认 -30，RSSI > 此值即锁定该组；
 * 有效范围 -120..0；set 返回 -RT_EINVAL 表示越界。 */
int  cmt_detect_get_threshold(void);
int  cmt_detect_set_threshold(int dbm);

/* 每组细变频总时长(ms)：默认 3000ms，运行时可调，有效范围 100..5000；
 * 上位机每次命令携带 dwell 为主控，此值是未带 dwell 时的兜底。 */
int  cmt_detect_get_dwell(void);
int  cmt_detect_set_dwell(int ms);

/* 需要锁定的频率组数(1..4)：默认 2，由 cmt_scan 的 target 下发。 */
int  cmt_detect_get_target(void);
int  cmt_detect_set_target(int n);

/* 取频段表某项（供上位机 JSON 查询，越界返回 RT_NULL） */
const struct cmt_band_cfg *cmt_detect_get_band(int idx);

/* 打印频段表与 bank 填写状态到 console */
void cmt_detect_dump_bands(void);

/* 初始化（INIT_APP_EXPORT 自动调用） */
int  cmt_detect_init(void);

#endif /* __CMT_DETECT_H__ */
