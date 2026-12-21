/* 3.0 无线图传：UART2 / TFT4 二进制。CPU0 主循环生产完整帧，UART2 TX ISR
 * 按序取字节；摄像头、控制和屏幕都不等待串口，也不占用摄像头 DMA 通道。 */
#include "imgtx.h"
#include "menu.h"
#include "track.h"
#include <string.h>

#include "IfxAsclin.h"
#include "IfxSrc.h"

#if (IMAGE_DISPLAY_W != 94) || (IMAGE_DISPLAY_H != 60) || \
    (IMAGE_W != IMAGE_DISPLAY_W) || (IMAGE_H != IMAGE_DISPLAY_H)
#error "TFT4 expects matching 94 x 60 processing and display images"
#endif

#define IMGTX_PIXELS          (IMAGE_W * IMAGE_H)
#define IMGTX_GRAY_CODES      64u
#define IMGTX_COLORS          7u
/* TFT4 包头：0..3 "TFT4"，4 seq，8 tick，12 dropped，16 err100，
 * 20 state，21 gray，22 image_time_us，26 y_angle100（Y 轴累计角 ×100）。 */
#define IMGTX_HEAD_BYTES      30u
#define IMGTX_HASH_BYTES      4u
#define IMGTX_PACKET_BYTES    (IMGTX_HEAD_BYTES + IMGTX_PIXELS + IMGTX_HASH_BYTES)
#define IMGTX_QUEUE_BYTES     (48u * 1024u)
#define IMGTX_FIFO_DEPTH      16u
/* STM 100 MHz、8N1。FIFO 空后再等两个字符时间，确保最后一个停止位已发完。 */
#define IMGTX_DRAIN_TICKS     (2000000000u / IMGTX_BAUDRATE + 1u)

/* 使用 CPU0 的 DSPR，不假定量产 TC264 有仿真器专用的 EMEM。 */
#if defined(__TASKING__)
#pragma section all "cpu0_dsram"
#endif
static uint8 s_queue[IMGTX_QUEUE_BYTES];
static uint8 s_pixels[IMGTX_PIXELS];
#if defined(__TASKING__)
#pragma section all restore
#endif
static uint8 s_packet[IMGTX_PACKET_BYTES];

/* 调色板顺序固定，网页解码使用与车屏一致的 RGB565。 */
static const uint16 s_palette[IMGTX_COLORS] = {
    RGB565_RED, RGB565_BLUE, RGB565_YELLOW, RGB565_GREEN,
    RGB565_MAGENTA, RGB565_PINK, RGB565_CYAN
};
static volatile uint32 s_head; /* 主循环只在整帧入队后提交 */
static volatile uint32 s_tail; /* ISR 只在写入硬件 FIFO 后提交 */
static volatile uint8 s_open;
static volatile Ifx_SRC_SRCR *s_tx_src;
static uint32 s_tick, s_dropped, s_idle_tick;
static uint8 s_capturing, s_gray, s_wait_idle;

static void imgtx_hw_mask(void)
{
    volatile Ifx_SRC_SRCR *src;
    MODULE_ASCLIN2.FLAGSENABLE.U = 0u;
    src = IfxAsclin_getSrcPointerTx(&MODULE_ASCLIN2);
    IfxSrc_disable(src);
    IfxSrc_clearRequest(src);
    src = IfxAsclin_getSrcPointerRx(&MODULE_ASCLIN2);
    IfxSrc_disable(src);
    IfxSrc_clearRequest(src);
    src = IfxAsclin_getSrcPointerEr(&MODULE_ASCLIN2);
    IfxSrc_disable(src);
    IfxSrc_clearRequest(src);
}

static void imgtx_hw_start(void)
{
    uart_init(IMGTX_UART, IMGTX_BAUDRATE, IMGTX_TX_PIN, IMGTX_RX_PIN);
    imgtx_hw_mask();
    IfxAsclin_enableRxFifoInlet(&MODULE_ASCLIN2, FALSE);
    IfxAsclin_flushRxFifo(&MODULE_ASCLIN2);
    IfxAsclin_enableTxFifoOutlet(&MODULE_ASCLIN2, FALSE);
    IfxAsclin_flushTxFifo(&MODULE_ASCLIN2);
    /* 还剩 4 个字节时就补 FIFO，给高优先级的相机和控制中断留余量。 */
    IfxAsclin_setTxFifoInterruptLevel(&MODULE_ASCLIN2, IfxAsclin_TxFifoInterruptLevel_4);
    IfxAsclin_clearTxFifoFillLevelFlag(&MODULE_ASCLIN2);
    IfxAsclin_enableTxFifoOutlet(&MODULE_ASCLIN2, TRUE);

    s_tx_src = IfxAsclin_getSrcPointerTx(&MODULE_ASCLIN2);
    s_wait_idle = 0u;
    s_open = 1u;
    IfxSrc_enable(s_tx_src);
}

static void imgtx_hw_stop(void)
{
    imgtx_hw_mask();
    s_open = 0u;
    IfxAsclin_enableTxFifoOutlet(&MODULE_ASCLIN2, FALSE);
    IfxAsclin_disableModule(&MODULE_ASCLIN2);
}

static inline uint32 imgtx_next(uint32 pos)
{
    return ++pos == IMGTX_QUEUE_BYTES ? 0u : pos;
}

static inline uint32 imgtx_used(uint32 head, uint32 tail)
{
    return head >= tail ? head - tail : IMGTX_QUEUE_BYTES - tail + head;
}

void imgtx_tx_isr(void)
{
    uint32 tail, head, fill, count;
    if (!s_open) return;             /* uart_init() 打开 SRC 的短暂窗口 */
    IfxAsclin_clearTxFifoFillLevelFlag(&MODULE_ASCLIN2);
    tail = s_tail;
    head = s_head;
    if (tail != head)
    {
        /* 主循环不能打断本 ISR，启用水位请求后才写 FIFO，不错过下一次水位。 */
        IfxAsclin_enableTxFifoFillLevelFlag(&MODULE_ASCLIN2, TRUE);
        fill = IfxAsclin_getTxFifoFillLevel(&MODULE_ASCLIN2);
        count = fill < IMGTX_FIFO_DEPTH ? IMGTX_FIFO_DEPTH - fill : 0u;
        while (count != 0u && tail != head)
        {
            /* 库 IfxAsclin_write8() 逐字节等待 FIFO 清空，这里只写当前空位。 */
            MODULE_ASCLIN2.TXDATA.U = s_queue[tail];
            tail = imgtx_next(tail);
            count--;
        }
        s_tail = tail;
    }
    if (tail == head) IfxAsclin_enableTxFifoFillLevelFlag(&MODULE_ASCLIN2, FALSE);
}

/* 一帧用 0 + COBS + 0 定界。只写未提交区域，读指针在此期间只能前进；
 * 首尾绕回也只提交一次，空间不足不改变 s_head，不会发出去半帧。 */
static uint8 imgtx_enqueue(const uint8 *packet, uint32 size)
{
    uint32 head = s_head, tail = s_tail, pos = head;
    uint32 space = IMGTX_QUEUE_BYTES - 1u - imgtx_used(head, tail);
    uint32 block, i;
    uint8 code = 1u;
    if (space < size + 3u) return 0u; /* 两端定界 + 首个 COBS 长度字节 */
    space -= size + 3u;
    s_queue[pos] = 0u;
    block = imgtx_next(pos);
    pos = imgtx_next(block);
    for (i = 0u; i < size; i++)
    {
        uint8 value = packet[i];
        if (value != 0u)
        {
            s_queue[pos] = value;
            pos = imgtx_next(pos);
            if (++code != 255u) continue;
            /* 254 个非零字节耗用一个额外的长度字节。 */
            if (space == 0u)
            {
                /* 编码时 ISR 可能已经腾出空间，仅在需要额外字节时重读。 */
                uint32 new_tail = s_tail;
                space = imgtx_used(new_tail, tail);
                if (space == 0u) return 0u;
                tail = new_tail;
            }
            space--;
        }
        s_queue[block] = code;
        block = pos;
        pos = imgtx_next(pos);
        code = 1u;
    }
    s_queue[block] = code;
    s_queue[pos] = 0u;
    __dsync();
    s_head = imgtx_next(pos);
    __dsync();
    /* 只唤醒已经追到旧队尾的 ISR。提交后读 tail，避免漏掉编码期间排空。 */
    if (s_tail == head) IfxSrc_setRequest(s_tx_src);
    return 1u;
}

/* 单帧无损预测：0..70 为直接像素；其余 token 复制本行前一个像素、
 * 上一行同列或错开 1/2 像素的连续像素。只引用本帧，不依赖上一帧。 */
typedef struct
{
    uint8 distance, first, max_short, extended;
} ImgtxCopy;

static const ImgtxCopy s_copy[] = {
    { 1u,           128u, 64u, 191u },
    { IMAGE_W,       71u, 57u, 127u },
    { IMAGE_W - 1u, 192u, 13u, 240u },
    { IMAGE_W + 1u, 204u, 13u, 241u },
    { IMAGE_W - 2u, 216u, 13u, 242u },
    { IMAGE_W + 2u, 228u, 13u, 243u }
};

static uint32 imgtx_encode_pixels(uint8 *out)
{
    uint8 *start = out;
    uint32 at = 0u;
    while (at < IMGTX_PIXELS)
    {
        const uint8 *pixel = s_pixels + at;
        const ImgtxCopy *best = NULL;
        uint32 len = 1u, saved = 0u, mode;
        for (mode = 0u; mode < sizeof(s_copy) / sizeof(s_copy[0]); mode++)
        {
            const ImgtxCopy *copy = &s_copy[mode];
            const uint8 *old;
            uint32 limit = (uint32)copy->max_short + 256u;
            uint32 need = saved + 2u;
            uint32 run, gain;
            if (need > copy->max_short) need++;
            if (limit > IMGTX_PIXELS - at) limit = IMGTX_PIXELS - at;
            if (need > limit || at < copy->distance) continue;
            old = pixel - copy->distance;
            if (*pixel != *old || pixel[need - 1u] != old[need - 1u]) continue;
            for (run = 1u; run < limit && pixel[run] == old[run]; run++) { }
            if (run < need) continue;
            gain = run - (run <= copy->max_short ? 1u : 2u);
            saved = gain;
            best = copy;
            len = run;
        }
        /* 每种编码都不比直接像素长，整图最多 5640 字节。 */
        if (best == NULL) *out++ = *pixel;
        else if (len <= best->max_short) *out++ = (uint8)(best->first + len - 2u);
        else
        {
            *out++ = best->extended;
            *out++ = (uint8)(len - best->max_short - 1u);
        }
        at += len;
    }
    return (uint32)(out - start);
}

static void imgtx_put_u32(uint8 *out, uint32 value)
{
    uint32 i;
    for (i = 0u; i < 4u; i++) out[i] = (uint8)(value >> (8u * i));
}

void imgtx_init(void)
{
    s_open = s_capturing = s_wait_idle = 0u;
    s_head = s_tail = s_dropped = 0u;
}

void imgtx_task(void)
{
    uint32 now;
    if (menu_imgtx_on())
    {
        if (!s_open) imgtx_hw_start();
        s_wait_idle = 0u;
        return;
    }
    if (!s_open || s_head != s_tail) return;
    /* 关闭开关后不再收新帧，但先让 ISR 发完已经排队的帧。 */
    if (IfxAsclin_getTxFifoFillLevel(&MODULE_ASCLIN2) != 0u) return;
    now = system_getval();
    if (!s_wait_idle)
    {
        s_idle_tick = now;
        s_wait_idle = 1u;
    }
    else if ((uint32)(now - s_idle_tick) >= IMGTX_DRAIN_TICKS) imgtx_hw_stop();
}

uint8 imgtx_capture_begin(const uint8 image[IMAGE_H][IMAGE_W], uint8 gray)
{
    uint32 y, x;
    uint8 *pixels = s_pixels;
    if (!s_open || !menu_imgtx_on() || s_capturing) return 0u;
    s_tick = system_getval();
    s_gray = gray;
    for (y = 0u; y < IMAGE_H; y++)
        for (x = 0u; x < IMAGE_W; x++) *pixels++ = (uint8)(image[y][x] >> 2u);
    s_capturing = 1u;
    return 1u;
}

static int16 imgtx_color_code(uint16 color)
{
    uint16 i;
    for (i = 0u; i < IMGTX_COLORS; i++)
        if (s_palette[i] == color) return (int16)(IMGTX_GRAY_CODES + i);
    if (color == RGB565_BLACK) return 0;
    if (color == RGB565_WHITE) return (int16)(IMGTX_GRAY_CODES - 1u);
    return -1;
}

void imgtx_draw_point(uint16 x, uint16 y, uint16 color)
{
    int16 code;
    if (!s_capturing || x >= IMAGE_W || y >= IMAGE_H) return;
    code = imgtx_color_code(color);
    if (code >= 0) s_pixels[y * IMAGE_W + x] = (uint8)code;
}

void imgtx_draw_row(uint16 y, uint16 color)
{
    int16 code;
    if (!s_capturing || y >= IMAGE_H) return;
    code = imgtx_color_code(color);
    if (code >= 0) memset(s_pixels + y * IMAGE_W, code, IMAGE_W);
}

void imgtx_capture_finish(uint32 sequence, float deviation, uint32 image_time_us)
{
    uint32 end, i, hash = 2166136261u;
    if (!s_capturing) return;
    s_capturing = 0u;
    s_packet[0] = 'T'; s_packet[1] = 'F'; s_packet[2] = 'T'; s_packet[3] = '4';
    imgtx_put_u32(s_packet + 4u, sequence);
    imgtx_put_u32(s_packet + 8u, s_tick);
    imgtx_put_u32(s_packet + 12u, s_dropped);
    imgtx_put_u32(s_packet + 16u, (uint32)(int32)(deviation * 100.0f));
    s_packet[20] = (uint8)track_state;
    s_packet[21] = s_gray;
    imgtx_put_u32(s_packet + 22u, image_time_us);
    /* 本帧 Y 轴累计角（有符号，单位 0.01°），由 CPU1 随本帧处理一起快照。 */
    imgtx_put_u32(s_packet + 26u, (uint32)ipc.gyro_y_angle100);
    end = IMGTX_HEAD_BYTES + imgtx_encode_pixels(s_packet + IMGTX_HEAD_BYTES);
    for (i = 0u; i < end; i++) hash = (hash ^ s_packet[i]) * 16777619u;
    imgtx_put_u32(s_packet + end, hash);
    /* 只拒绝装不下的新帧，不挤掉旧帧、不改 seq、不等待空位。 */
    if (!imgtx_enqueue(s_packet, end + IMGTX_HASH_BYTES)) s_dropped++;
}
