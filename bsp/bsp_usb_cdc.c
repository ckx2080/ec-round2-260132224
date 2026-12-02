/**
 * @file    bsp_usb_cdc.c
 * @brief   USB CDC 环形缓冲与发送封装
 */

#include "bsp_usb_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"

/* 定义在 usbd_cdc_if.c，用于查询 USB 状态与发送缓冲 */
extern USBD_HandleTypeDef hUsbDeviceFS;

#define CDC_RX_BUF_SIZE   128U      /* 2 个 64 字节包，够用 */

static volatile uint8_t  s_rx_buf[CDC_RX_BUF_SIZE];
static volatile uint16_t s_rx_head;   /* 中断写 */
static volatile uint16_t s_rx_tail;   /* 主循环读 */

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

uint8_t BSP_UsbCdc_Send(const uint8_t *data, uint16_t len)
{
    USBD_CDC_HandleTypeDef *hcdc;
    static uint32_t s_busy_since;

    if (data == 0) {
        return 0U;
    }

    /* 未枚举/未配置：直接丢，别去碰 pClassData（可能为 NULL） */
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) {
        return 0U;
    }
    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == 0) {
        return 0U;
    }

    /* TxState 卡在 1（上一帧没人取）：超过 100ms 强制复位，避免永久死锁 */
    if (hcdc->TxState != 0U) {
        if (s_busy_since == 0U) {
            s_busy_since = HAL_GetTick();
        } else if ((HAL_GetTick() - s_busy_since) > 100U) {
            hcdc->TxState = 0U;
            s_busy_since  = 0U;
        }
        return 0U;
    }
    s_busy_since = 0U;

    return (CDC_Transmit_FS((uint8_t *)data, len) == USBD_OK) ? 1U : 0U;
}
