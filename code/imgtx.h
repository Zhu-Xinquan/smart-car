/* 3.0 无线图传。模块 RX <- P33_9，模块 TX -> P33_8（只发图）。
 * UART2 默认 921600、8N1；上位机使用本工程根目录的 无线图传.html。 */
#ifndef CODE_IMGTX_H_
#define CODE_IMGTX_H_

#include "zf_common_headfile.h"
#include "search.h"

#define IMGTX_UART              UART_2
#ifndef IMGTX_BAUDRATE
#define IMGTX_BAUDRATE          921600u
#endif
#define IMGTX_TX_PIN            UART2_TX_P33_9
#define IMGTX_RX_PIN            UART2_RX_P33_8

void imgtx_init(void);
/* 主循环处理开关和发完后的关闭；发送只由低优先级 UART2 TX ISR 推进。 */
void imgtx_task(void);
void imgtx_tx_isr(void);

/* CPU0 抓每个处理帧，使用与车屏相同的叠加，画完后无损压缩入队。 */
uint8 imgtx_capture_begin(const uint8 image[IMAGE_H][IMAGE_W], uint8 gray);
void imgtx_draw_point(uint16 x, uint16 y, uint16 color);
void imgtx_draw_row(uint16 y, uint16 color);
/* image_time_us 是本帧 CPU1 图像处理耗时，不是发送耗时。 */
void imgtx_capture_finish(uint32 sequence, float deviation, uint32 image_time_us);

#endif /* CODE_IMGTX_H_ */
