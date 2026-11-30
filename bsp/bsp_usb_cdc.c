/**
 * @file    bsp_usb_cdc.c
 * @brief   USB CDC 环形缓冲与发送封装
 */

#include "bsp_usb_cdc.h"
#include "usbd_cdc_if.h"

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
    if (data == 0) {
        return 0U;
    }
    /* 忙(USBD_BUSY)或未连接时直接返回 0，调用者丢帧即可，不阻塞 */
    return (CDC_Transmit_FS((uint8_t *)data, len) == USBD_OK) ? 1U : 0U;
}
