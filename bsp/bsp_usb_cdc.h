/**
 * @file    bsp_usb_cdc.h
 * @brief   USB CDC 的字节收发（协议层之下的最薄一层）
 *
 * 收：USB 中断里只往环形缓冲拷贝，主循环来取
 * 发：帧进发送队列，队列满时丢弃最旧一帧；发送忙不阻塞主循环
 */

#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdint.h>

/** USB 接收回调里调用（中断上下文，只拷贝不解析） */
void BSP_UsbCdc_OnReceive(const uint8_t *data, uint32_t len);

/** 主循环调用：取一个字节，返回 -1 表示空 */
int16_t BSP_UsbCdc_GetByte(void);

/**
 * @brief 把一帧放进发送队列（队列满时丢弃最旧一帧）
 * @return 1 = 已入队，0 = 参数非法/长度超限
 */
uint8_t BSP_UsbCdc_Send(const uint8_t *data, uint16_t len);

/** 主循环调用：尝试把队列里的帧交给 USB（不等待） */
void BSP_UsbCdc_Poll(void);

#endif /* BSP_USB_CDC_H */
