/*
 * Copyright (c) 2026, CG-TestTool2
 * SPDX-License-Identifier: Apache-2.0
 *
 * uart1_json.h - NDJSON over UART1 (local host PC link)
 */
#ifndef __UART1_JSON_H__
#define __UART1_JSON_H__

/* 事件帧：非阻塞投递到发送队列，队列满则丢弃并计数 */
int  uart1_json_send(const char *line);

/* 命令应答：插到队头，保证不被事件帧挤掉 */
int  uart1_json_reply(const char *line);

/* 主动上报 SI3933 整帧，hex 为不带前缀的十六进制字符串 */
int  uart1_json_report_lf(int bits, const char *hex);

/* 打印收发统计到 console（uart3），不占用 uart1 数据通道 */
void uart1_json_dump_stat(void);

#endif /* __UART1_JSON_H__ */
