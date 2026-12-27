/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * cmt_baud.h - 独立 Manchester 波形波特率识别（未并入常见频率细变频扫描）
 *
 * 打开后上位机持续按按键，本模块在常见频率上找载波并采集 DOUT 边沿脉宽，
 * 用曼彻斯特编码「半位宽 T/2 与位宽 T 双簇」特征反推码元速率：
 *     baud = 1e6 / bit_us,  bit_us = 2 * (T/2)
 * 识别结果经 UART1 NDJSON 上报 ev=baud_start / baud_probe / baud / baud_done。
 * 与现有 cmt_detect 扫描流程完全分离，仅共用底层频段配置与 DOUT 边沿回调钩子。
 */
#ifndef __CMT_BAUD_H__
#define __CMT_BAUD_H__

#include <rtthread.h>

/* 打开独立波特率识别：ch=0..CMT_CH_NUM-1, band=-1 自动轮转 4 组常见频率，
 * band>=0 则直接驻留该频段；thr=RSSI 锁定门限(dBm)，group_ms=每组细变频时长(ms)。
 * 与现有 cmt_detect 扫描互斥，冲突时返回 -RT_EBUSY。 */
int  cmt_baud_start(int ch, int band, int thr, int group_ms);

/* 关闭识别，后台线程退出并上报 ev=baud_done */
int  cmt_baud_stop(void);

/* 当前识别是否开启 */
int  cmt_baud_is_on(void);

/* 最近一次识别出的波特率(bps)，0 表示尚未识别 */
int  cmt_baud_get_last(void);

/* 供 cmt_on_edge() 调用的边沿钩子：仅在识别开启且通道匹配时记录脉宽 */
void cmt_baud_on_edge(rt_uint8_t ch, rt_uint32_t width_us);

/* 初始化（INIT_APP_EXPORT 自动调用） */
int  cmt_baud_init(void);

#endif /* __CMT_BAUD_H__ */
