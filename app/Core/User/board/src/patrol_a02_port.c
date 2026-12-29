#include "patrol_a02_port.h"
#include "abox_board.h"
#include "abox_critical.h"
#include "abox_platform_port.h"
#include "abox_uart.h"
#include <string.h>

enum { DMA_SIZE = 64, FIFO_SIZE = 160, RETRY_MS = 100, MAX_BACKLOG_MS = 30 };

volatile PatrolA02Monitor g_patrol_a02;

/* UART 和 DMA 中断均由平台串行调度。任务只在交换索引时屏蔽中断。 */
static struct {
    uint8_t dma[DMA_SIZE], fifo[FIFO_SIZE];
    volatile uint8_t position, head, tail, overflow, error, pending;
    volatile uint32_t bytes, first_ms, last_ms;
} rx;

PatrolA02Event PatrolA02Port_ReadFollow(PatrolA02Cursor *cursor, PatrolFollowFix *fix,
                                        uint32_t *received_ms)
{
    /* 高优先级读者可能恰好抢占了写者。此时跳过本轮，租约和超时检查照常执行。 */
    uint32_t seq = g_patrol_a02.sequence;
    if (seq & 1U) return PATROL_A02_UNCHANGED;
    const volatile PatrolA02Snapshot *s = &g_patrol_a02.fix;
    uint32_t pairs = s->pairs;
    uint8_t valid = g_patrol_a02.active && s->valid;
    PatrolFollowFix next = {s->x_m, s->z_m, s->azimuth_deg};
    uint32_t arrival = s->pair_ms;
    if (seq != g_patrol_a02.sequence) return PATROL_A02_UNCHANGED;
    /* 发生 UART 错误或溢出后，不必等下一个低优先级轮询才宣告定位失效。 */
    if (!valid || rx.error || rx.overflow) {
        if (!cursor->valid) return PATROL_A02_UNCHANGED;
        cursor->valid = 0U;
        return PATROL_A02_LOST;
    }
    if (cursor->valid && cursor->pairs == pairs) return PATROL_A02_UNCHANGED;
    cursor->valid = 1U;
    cursor->pairs = pairs;
    *received_ms = arrival;
    *fix = next;
    return PATROL_A02_NEW;
}

/* HT、TC、IDLE 上报累计位置。中断只搬运新到字节，不解析、不调用 RTOS。 */
static void received(void *context, const uint8_t *data, uint16_t position)
{
    (void)context;
    /* 平台每圈先通知半满再通知全满，忽略重复的全满位置。 */
    if (position == DMA_SIZE && rx.position == 0) return;
    if (position > DMA_SIZE || position < rx.position) {
        rx.overflow = 1;
        return;
    }
    unsigned start = rx.position;
    unsigned n = position - start;
    rx.position = position == DMA_SIZE ? 0 : (uint8_t)position;
    if (!n) return;
    rx.bytes += n;
    rx.last_ms = ABox_PortGetTickMs();
    if (!rx.pending) rx.first_ms = rx.last_ms;
    rx.pending = 1;
    unsigned free_bytes = (rx.tail + FIFO_SIZE - 1U - rx.head) % FIFO_SIZE;
    if (rx.overflow || n > free_bytes) {
        rx.overflow = 1;
        return;
    }
    unsigned first = FIFO_SIZE - rx.head;
    if (first > n) first = n;
    memcpy(rx.fifo + rx.head, data + start, first);
    if (n > first) memcpy(rx.fifo, data + start + first, n - first);
    rx.head = (uint8_t)((rx.head + n) % FIFO_SIZE);
}

static void failed(void *context)
{
    (void)context;
    rx.error = (uint8_t)ABoxUart_LastError(ABOX_BOARD_UART_TTL);
    if (!rx.error) rx.error = ABOX_UART_ERROR_RX_LOST;
}

/* 平台错误回调前已经停收并释放通道。仅在任务中清空硬件残留并重启。 */
static void start(PatrolA02Receiver *r, uint32_t now)
{
    static const ABoxUartEvents events = {.rx = received, .error = failed};
    rx.position = rx.head = rx.tail = rx.error = rx.overflow = rx.pending = 0;
    r->attempt_ms = now;
    r->retry = !(ABoxUart_SetEvents(ABOX_BOARD_UART_TTL, &events) &&
                 ABoxUart_FlushRx(ABOX_BOARD_UART_TTL) &&
                 ABoxUart_StartRx(ABOX_BOARD_UART_TTL, ABOX_UART_RX_CIRCULAR_DMA,
                                  rx.dma, sizeof(rx.dma)));
    g_patrol_a02.active = !r->retry;
    if (r->retry) ++g_patrol_a02.start_failures;
}

void PatrolA02Port_Poll(PatrolA02Receiver *r)
{
    uint32_t now = ABox_PortGetTickMs();
    if (!g_patrol_a02.active && r->retry && now - r->attempt_ms < RETRY_MS) return;

    uint32_t key = ABoxCritical_Enter();
    uint8_t head = rx.head, tail = rx.tail, error = rx.error, overflow = rx.overflow;
    uint8_t have_data = head != tail;
    uint32_t first_ms = rx.first_ms, last_ms = rx.last_ms, bytes = rx.bytes;
    rx.pending = 0;
    if (overflow) {
        rx.tail = head;
        rx.overflow = 0;
    }
    ABoxCritical_Exit(key);
    now = ABox_PortGetTickMs();
    if (g_patrol_a02.active && !error && !overflow && !have_data) {
        uint32_t valid = r->fix.valid, bad = r->fix.format_errors;
        PatrolA02_Expire(&r->decoder, &r->fix, now);
        if (valid == r->fix.valid && bad == r->fix.format_errors) return;
    }

    ++g_patrol_a02.sequence;
    g_patrol_a02.rx_bytes = bytes;
    g_patrol_a02.last_rx_ms = last_ms;
    if (!g_patrol_a02.active || error) {
        if (error) {
            ++g_patrol_a02.uart_errors;
            g_patrol_a02.last_error = error;
        }
        PatrolA02_Discard(&r->decoder, &r->fix);
        start(r, now);
    } else if (overflow || (have_data && now - first_ms > MAX_BACKLOG_MS)) {
        ++g_patrol_a02.overruns;
        PatrolA02_Discard(&r->decoder, &r->fix);
    } else if (have_data) {
        /* 在解析完前不释放 tail，ISR 即使抢占也不能覆盖这批数据。 */
        if (tail > head) {
            PatrolA02_Feed(&r->decoder, &r->fix, rx.fifo + tail, FIFO_SIZE - tail, first_ms);
            tail = 0;
        }
        PatrolA02_Feed(&r->decoder, &r->fix, rx.fifo + tail, head - tail, first_ms);
        PatrolA02_Expire(&r->decoder, &r->fix, ABox_PortGetTickMs());
    }
    if (!error && !overflow && have_data) {
        key = ABoxCritical_Enter();
        rx.tail = head;
        uint8_t interrupted = rx.overflow || rx.error;
        ABoxCritical_Exit(key);
        if (interrupted) PatrolA02_Discard(&r->decoder, &r->fix);
    }
    g_patrol_a02.fix = r->fix;
    ++g_patrol_a02.sequence;
}
