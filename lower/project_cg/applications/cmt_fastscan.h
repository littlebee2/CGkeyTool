/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_fastscan.h - 快速全频段扫频（只看载波 RSSI，纯 RSSI 判 OOK，不采 DOUT）
 *
 * 与 main 分支「4 组常见频率细变频锁定」互补：
 *   main 只扫 433.92 / 433.66 / 434.20 / 315.00 四组，每组 3s 找载波 + 判码流；
 *   本模块遍历频段表全部已填 RFPDK bank 的频段（315M + 433.29~434.500 共 17 个），
 *   每频段按 2.5kHz/步短驻留快采 RSSI（默认 6ms/点，可调 2..50ms），不开 DOUT、
 *   不做码流/试解调，纯找载波，数秒内扫完全频段，适合快速定位未知钥匙频点。
 *   命中频段的峰值点再额外驻留 60ms 只采 RSSI 序列，套用双峰/起伏判据判 OOK
 *   （不依赖 DOUT，仅给 OOK/UNKNOWN + 置信度，不判 FSK、不报码率）。
 *   命中（RSSI > 门限）上报 ev=fs_hit；每频段结束上报 ev=fs_band（含 ook 判据）；
 *   扫完上报 ev=fs_done；启动时上报 ev=fs_start。
 *
 * 与 cmt_detect / cmt_baud 互斥：三者共用同一通道，不能同时运行。
 */
#ifndef __CMT_FASTSCAN_H__
#define __CMT_FASTSCAN_H__

#include <rtthread.h>

/* 启动快速全频段扫频（异步线程，立即返回）：
 *   ch       : 0..CMT_CH_NUM-1
 *   thr      : 命中门限(dBm)，有效 -120..0，缺省 -60
 *   step_ms  : 每频点驻留(ms)，有效 2..50，缺省 6；越小越快、越可能漏短突发
 *   chnl_max : 每频段向上扫的 FH_CHANNEL 个数(0..16)，缺省 16（0..+40kHz）
 * 返回 -RT_EBUSY 表示已有扫描/识别在运行。 */
int  cmt_fastscan_start(int ch, int thr, int step_ms, int chnl_max);

/* 请求停止；当前频点扫完后退出并上报 ev=fs_done(stopped=1) */
int  cmt_fastscan_stop(void);

/* 当前是否开启（供 cmt_detect / cmt_baud 互斥检查） */
int  cmt_fastscan_is_on(void);

/* 初始化（INIT_APP_EXPORT 自动调用） */
int  cmt_fastscan_init(void);

#endif /* __CMT_FASTSCAN_H__ */
