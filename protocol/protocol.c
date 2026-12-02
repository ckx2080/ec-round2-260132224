/**
 * @file    protocol.c
 * @brief   最简版协议：状态机解析 + 0x10/0x20/0x21/0x22/0x23/0x24
 *
 * 四条原则：
 *   1. 一个字节一个字节喂给状态机，半包也能等下一包；
 *   2. 收和发都在主循环，USB 中断里只拷贝；
 *   3. 发送忙就丢帧，绝不等待；
 *   4. 保护（故障/回零）只写在一处。
 */

#include "protocol.h"
#include "arm_home.h"
#include "arm_imu.h"
#include "arm_state.h"
#include "bsp_pwm.h"
#include "bsp_time.h"
#include "bsp_usb_cdc.h"

#define PROTO_HEAD            0xA5U
#define PROTO_MAX_PAYLOAD     32U
#define PROTO_CMD_TIMEOUT_MS  3000U   /* 3s 没收到 0x20 判超时 */
#define PROTO_REPORT_MS       50U     /* 20Hz 上报 */

/* 解析状态 */
typedef enum {
    ST_WAIT_A5 = 0,/*等帧头*/
    ST_WAIT_TYPE,/*等类型字节*/
    ST_WAIT_LEN,/*等长度字节*/
    ST_WAIT_PAYLOAD, /*等载荷数据*/
    ST_WAIT_CRC/*等校验字节*/
} proto_state_t;

static proto_state_t s_state;
static uint8_t s_type;
static uint8_t s_len;
static uint8_t s_idx;
static uint8_t s_frame[3U + PROTO_MAX_PAYLOAD];  /* 帧头+类型+长度+载荷 */

volatile uint32_t g_dbg_rx_bytes;
volatile uint32_t g_dbg_frames;
volatile uint32_t g_dbg_hb;
volatile uint32_t g_dbg_tx_ok;
volatile uint32_t g_dbg_tx_busy;

static ArmMotion *s_motion;

/* 发送双缓冲：CDC_Transmit_FS 只保存指针、异步发送，绝不能用栈上数组 */
static uint8_t s_tx_buf[2][3U + PROTO_MAX_PAYLOAD + 1U];
static uint8_t s_tx_idx;
static uint32_t s_last_cmd_ms;      /* 上次收到 0x20 的时刻，0 = 从未收到 */
static uint32_t s_last_report_ms;
static uint32_t s_last_hb_ms;      /* 上次收到心跳的时刻 */
static int16_t  s_last_tgt[PWM_J_NUM];   /* 上一帧目标，用于去重 */
static uint16_t s_last_dur;
static uint8_t  s_last_prof;
static uint8_t  s_has_last;

/* CRC8：多项式 0x07，初值 0，不反射，不异或 */
static uint8_t crc8(const uint8_t *buf, uint16_t len)
{
    uint8_t crc = 0x00U;

    while (len--) {
        crc ^= *buf++;
        for (uint8_t i = 0U; i < 8U; i++) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* 小端读写 */
static int16_t get_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put_i16(uint8_t *p, int16_t v)
{
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u & 0xFFU);
    p[1] = (uint8_t)((u >> 8) & 0xFFU);
}

/* 组帧发送：A5 | type | len | payload | crc */
static void send_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t *frame;

    if (len > PROTO_MAX_PAYLOAD) {
        return;
    }

    /* 两块轮换：上一帧还在 USB 里发的时候，下一帧写另一块 */
    frame = s_tx_buf[s_tx_idx];
    s_tx_idx = (uint8_t)(s_tx_idx ^ 1U);

    frame[0] = PROTO_HEAD;
    frame[1] = type;
    frame[2] = len;
    for (uint8_t i = 0U; i < len; i++) {
        frame[3U + i] = payload[i];
    }
    frame[3U + len] = crc8(frame, (uint16_t)(3U + len));

    if (BSP_UsbCdc_Send(frame, (uint16_t)(4U + len)) != 0U) {
        g_dbg_tx_ok++;
    } else {
        g_dbg_tx_busy++;
    }
}

/* 0x20：目标角 + 时长 + 曲线类型 */
static void handle_target(const uint8_t *p)
{
    int16_t  q[PWM_J_NUM];
    uint16_t dur;
    uint8_t  prof;
    uint8_t  same = 1U;

    for (uint8_t i = 0U; i < PWM_J_NUM; i++) {
        q[i] = get_i16(&p[2U * i]);
    }
    dur  = (uint16_t)((uint16_t)p[8] | ((uint16_t)p[9] << 8));
    prof = p[10];

    if (g_fault || g_homing) {
        return;                      /* 故障/回零：拒绝，不打断 */
    }

    /* 先把目标钳到软限位内，避免"按超限距离规划、到输出才钳" */
    for (uint8_t i = 0U; i < PWM_J_NUM; i++) {
        int16_t qc = BSP_Pwm_ClampAngle10((pwm_joint_t)i, q[i]);
        if (qc != q[i]) {
            g_limit = 1;             /* 记录发生过钳位 */
            q[i]    = qc;
        }
    }
    if (dur > 5000U) {
        dur = 5000U;                 /* 上限，防坏帧让机械臂挪半分钟 */
    }

    /* 上位机 20Hz 连发同一目标：不重规划，否则永远停在加速段 */
    if (s_has_last != 0U) {
        for (uint8_t i = 0U; i < PWM_J_NUM; i++) {
            if (q[i] != s_last_tgt[i]) {
                same = 0U;
            }
        }
        if ((same != 0U) && (dur == s_last_dur) && (prof == s_last_prof)) {
            s_last_cmd_ms = BSP_Time_Ms();   /* 刷新超时，但不重规划 */
            g_cmd_timeout = 0;
            return;
        }
    }

    if (prof == 0U) {
        /* 阶跃：直接到位，仅调试用。仍走映射，软限位有效 */
        for (uint8_t i = 0U; i < PWM_J_NUM; i++) {
            BSP_Pwm_SetAngle10((pwm_joint_t)i, q[i]);
            s_motion->q_start[i] = q[i];
            s_motion->q_end[i]   = q[i];
            s_motion->q_cmd[i]   = q[i];
        }
        s_motion->running = 0U;
        g_moving = 0;
    } else {
        ArmMotion_Plan(s_motion, q, dur);    /* 1 梯形，2 暂按梯形 */
    }

    for (uint8_t i = 0U; i < PWM_J_NUM; i++) {
        s_last_tgt[i] = q[i];
    }
    s_last_dur  = dur;
    s_last_prof = prof;
    s_has_last  = 1U;

    s_last_cmd_ms = BSP_Time_Ms();
    g_cmd_timeout = 0;
}

/* 0x21：模式切换 */
static void handle_mode(uint8_t mode)
{
    switch (mode) {
    case 0U:                         /* 手动 */
        g_auto = 0;
        break;

    case 1U:                         /* 自动 */
        if (!g_fault) {
            g_auto = 1;
        }
        break;

    case 2U:                         /* 回零 */
        if (!g_fault) {
            ArmHome_Start(s_motion, ARM_HOME_DURATION_MS);
        }
        break;

    case 3U:                         /* 清故障：唯一出口 */
        ArmMotion_Abort(s_motion);
        g_fault = 0;
        g_cmd_timeout = 0;
        break;

    default:
        break;
    }
}

/* 收到完整且 CRC 正确的一帧后分发 */
static void dispatch(uint8_t type, const uint8_t *p, uint8_t len)
{
    switch (type) {
    case 0x20U:
        if (len == 11U) {
            handle_target(p);
        }
        break;

    case 0x21U:
        if (len == 1U) {
            handle_mode(p[0]);
        }
        break;

    case 0x22U:                      /* 急停 */
        if (len == 1U) {
            g_fault = 1;
            ArmMotion_Abort(s_motion);
            g_moving = 0;
        }
        break;

    case 0x23U:                      /* 心跳：原样回发，并刷新链路存活计时 */
        send_frame(0x23U, p, len);
        s_last_hb_ms  = BSP_Time_Ms();
        g_cmd_timeout = 0;
        break;

    case 0x24U: {                    /* 版本查询：回 1.0 */
        uint8_t v[2] = { 0x01U, 0x00U };
        send_frame(0x24U, v, 2U);
        break;
    }

    default:
        break;
    }
}

void Protocol_Init(ArmMotion *m)
{
    s_motion         = m;
    s_state          = ST_WAIT_A5;
    s_type           = 0U;
    s_len            = 0U;
    s_idx            = 0U;
    s_last_cmd_ms    = 0U;
    s_last_report_ms = 0U;
    s_last_hb_ms     = 0U;
    s_last_dur       = 0U;
    s_last_prof      = 0U;
    s_has_last       = 0U;
}

void Protocol_Poll(void)
{
    int16_t b;

    /* 一次把缓冲里的字节处理完，避免一包要等好几圈 */
    while ((b = BSP_UsbCdc_GetByte()) >= 0) {
        uint8_t c = (uint8_t)b;
        g_dbg_rx_bytes++;

        switch (s_state) {
        case ST_WAIT_A5:
            if (c == PROTO_HEAD) {
                s_frame[0] = c;
                s_state = ST_WAIT_TYPE;
            }
            break;

        case ST_WAIT_TYPE:
            s_type       = c;
            s_frame[1]   = c;
            s_state      = ST_WAIT_LEN;
            break;

        case ST_WAIT_LEN:
            s_len   = c;
            s_idx   = 0U;
            s_frame[2] = c;
            if (s_len > PROTO_MAX_PAYLOAD) {
                s_state = ST_WAIT_A5;        /* 长度离谱：重新找帧头 */
            } else if (s_len == 0U) {
                s_state = ST_WAIT_CRC;
            } else {
                s_state = ST_WAIT_PAYLOAD;
            }
            break;

        case ST_WAIT_PAYLOAD:
            s_frame[3U + s_idx] = c;
            s_idx++;
            if (s_idx >= s_len) {
                s_state = ST_WAIT_CRC;
            }
            break;

        case ST_WAIT_CRC:
            if (c == crc8(s_frame, (uint16_t)(3U + s_len))) {
                g_dbg_frames++;
                if (s_type == 0x23U) {
                    g_dbg_hb++;
                }
                dispatch(s_type, &s_frame[3], s_len);
            }
            s_state = ST_WAIT_A5;            /* 对错都重新找帧头 */
            break;

        default:
            s_state = ST_WAIT_A5;
            break;
        }
    }

    /* 3 秒没收到目标帧 或 没收到心跳：保持姿态 + 置超时位（bit5） */
    if ((s_last_cmd_ms != 0U) &&
        ((BSP_Time_Ms() - s_last_cmd_ms) >= PROTO_CMD_TIMEOUT_MS)) {
        g_cmd_timeout = 1;
    }
    if ((s_last_hb_ms != 0U) &&
        ((BSP_Time_Ms() - s_last_hb_ms) >= PROTO_CMD_TIMEOUT_MS)) {
        g_cmd_timeout = 1;
    }
}

void Protocol_ReportPoll(void)
{
    uint8_t payload[19];
    uint32_t now = BSP_Time_Ms();

    if ((now - s_last_report_ms) < PROTO_REPORT_MS) {
        return;
    }
    s_last_report_ms = now;

    /* [0..7] 实际角：开环，命令角即实际角 */
    for (uint8_t i = 0U; i < PWM_J_NUM; i++) {
        put_i16(&payload[2U * i], BSP_Pwm_GetAngle10((pwm_joint_t)i));
    }
    /* [8..15] 目标角 */
    for (uint8_t i = 0U; i < PWM_J_NUM; i++) {
        int16_t tgt = (s_motion != 0) ? s_motion->q_end[i] : 0;
        put_i16(&payload[8U + 2U * i], tgt);
    }
    /* [16..17] 实测俯仰角，0.1° */
    put_i16(&payload[16], (int16_t)(ArmImu_GetPitch() * 10.0f));
    /* [18] 状态位 */
    payload[18] = ArmState_Pack();

    send_frame(0x10U, payload, 19U);
}
