/**
 * @file    bsp_usb_cdc.c
 * @brief   USB CDC 接收环形缓冲 + 发送队列
 *
 * 接收：中断只拷贝，主循环取字节（单生产者/单消费者，无需加锁）
 * 发送：帧先入队，主循环调 Poll 逐帧交给 CDC_Transmit_FS；
 *       队列满时覆盖最旧一帧（协议要求"丢弃最旧数据"）。
 */

#include <string.h>
#include "bsp_usb_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"

/* 定义在 usbd_cdc_if.c，用于查询 USB 状态与类数据 */
extern USBD_HandleTypeDef hUsbDeviceFS;

#define CDC_RX_BUF_SIZE   128U      /* 接收环形缓冲：2 个 64 字节包 */
#define CDC_TX_SLOTS      4U        /* 发送队列深度 */
#define CDC_TX_SLOT_SIZE  36U       /* 单帧最大字节数：3 头 + 32 载荷 + 1 CRC */

static volatile uint8_t  s_rx_buf[CDC_RX_BUF_SIZE];
static volatile uint16_t s_rx_head;   /* 中断写 */
static volatile uint16_t s_rx_tail;   /* 主循环读 */

static uint8_t  s_txq[CDC_TX_SLOTS][CDC_TX_SLOT_SIZE];
static uint16_t s_txq_len[CDC_TX_SLOTS];
static uint8_t  s_txq_head;           /* 下一个写入槽 */
static uint8_t  s_txq_tail;           /* 下一个发送槽 */
static uint8_t  s_txq_count;
static uint32_t s_busy_since;         /* TxState 卡住的起始时刻 */

/* ---------------------------------------------------------------- 接收 */

void BSP_UsbCdc_OnReceive(const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0U; i < len; i++) {
        uint16_t next = (uint16_t)((s_rx_head + 1U) % CDC_RX_BUF_SIZE);

        if (next == s_rx_tail) {                    /* 满了：丢最旧一个字节 */
            s_rx_tail = (uint16_t)((s_rx_tail + 1U) % CDC_RX_BUF_SIZE);
        }
        s_rx_buf[s_rx_head] = data[i];
        s_rx_head = next;
    }
}

int16_t BSP_UsbCdc_GetByte(void)
{
    uint8_t b;

    if (s_rx_head == s_rx_tail) {
        return -1;                                   /* 空 */
    }

    b = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % CDC_RX_BUF_SIZE);
    return (int16_t)b;
}

/* ---------------------------------------------------------------- 发送 */

/* 尝试送出一帧；USB 忙则留着，下次再试（不阻塞） */
static void tx_flush(void)
{
    USBD_CDC_HandleTypeDef *hcdc;

    if (s_txq_count == 0U) {
        return;
    }
    /* 未枚举/未配置：先攒着，等主机连上再发 */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        return;
    }
    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == 0) {
        return;
    }

    /* TxState 卡在 1（上一帧没人取）：超过 100ms 强制复位，避免永久死锁 */
    if (hcdc->TxState != 0U) {
        if (s_busy_since == 0U) {
            s_busy_since = HAL_GetTick();
        } else if ((HAL_GetTick() - s_busy_since) > 100U) {
            hcdc->TxState = 0U;
            s_busy_since  = 0U;
        }
        return;
    }
    s_busy_since = 0U;

    if (CDC_Transmit_FS(s_txq[s_txq_tail], s_txq_len[s_txq_tail]) == USBD_OK) {
        s_txq_tail = (uint8_t)((s_txq_tail + 1U) % CDC_TX_SLOTS);
        s_txq_count--;
    }
}

uint8_t BSP_UsbCdc_Send(const uint8_t *data, uint16_t len)
{
    if ((data == 0) || (len == 0U) || (len > CDC_TX_SLOT_SIZE)) {
        return 0U;
    }

    if (s_txq_count >= CDC_TX_SLOTS) {          /* 队列满：丢最旧一帧 */
        s_txq_tail = (uint8_t)((s_txq_tail + 1U) % CDC_TX_SLOTS);
        s_txq_count--;
    }

    memcpy(s_txq[s_txq_head], data, len);
    s_txq_len[s_txq_head] = len;
    s_txq_head = (uint8_t)((s_txq_head + 1U) % CDC_TX_SLOTS);
    s_txq_count++;

    tx_flush();
    return 1U;
}

void BSP_UsbCdc_Poll(void)
{
    tx_flush();
}
