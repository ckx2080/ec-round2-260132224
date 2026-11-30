/**
 * @file    bsp_usb_cdc.h
 * @brief   USB CDC 的字节收发（最薄的一层）
 *
 * 收：USB 中断里只往环形缓冲里拷贝，主循环来取
 * 发：包一层 CDC_Transmit_FS，忙就返回失败，绝不等
 */

#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdint.h>

/** USB 接收回调里调用（中断上下文，只拷贝不解析） */
void BSP_UsbCdc_OnReceive(const uint8_t *data, uint32_t len);

/** 主循环调用：取一个字节，返回 -1 表示空 */
int16_t BSP_UsbCdc_GetByte(void);

/** 发送一段数据，返回 1 = 已交给 USB，0 = 忙/失败（调用者决定丢不丢） */
uint8_t BSP_UsbCdc_Send(const uint8_t *data, uint16_t len);

#endif /* BSP_USB_CDC_H */
