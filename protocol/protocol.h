/**
 * @file    protocol.h
 * @brief   帧解析与上报（最简版：一个状态机 + 四个命令）
 */

#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include "arm_motion.h"

/** 绑定轨迹对象（在 main 初始化时调用一次） */
void Protocol_Init(ArmMotion *m);

/** 主循环里每圈调：把缓冲里的字节解析成命令 */
void Protocol_Poll(void);

/** 5ms 节拍里调：内部 50ms 发一次 0x10 状态帧 */
void Protocol_ReportPoll(void);

/* 调试计数：定位"收不到/发不出"用，正常后可删 */
extern volatile uint32_t g_dbg_rx_bytes;   /* 收到的总字节数 */
extern volatile uint32_t g_dbg_frames;     /* CRC 正确的帧数 */
extern volatile uint32_t g_dbg_hb;         /* 收到的 0x23 次数 */
extern volatile uint32_t g_dbg_tx_ok;      /* 发送成功次数 */
extern volatile uint32_t g_dbg_tx_busy;    /* 发送被拒（忙）次数 */

#endif /* PROTOCOL_H */
