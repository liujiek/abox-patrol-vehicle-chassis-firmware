#include "patrol_a02_port.h"
#include "abox_board.h"
#include "abox_critical.h"
#include "abox_platform_port.h"
#include "modbus_crc16.h"
#include <assert.h>
#include <string.h>

enum { DMA_SIZE = 64, FAIL_EVENTS = 1, FAIL_FLUSH, FAIL_START };
static PatrolA02Receiver receiver;
static const ABoxUartEvents *events;
static uint8_t *dma;
static unsigned cursor, attempts, fail_at, flushed, masked, in_irq;
static uint32_t tick, last_error;

uint32_t ABox_PortGetTickMs(void) { return tick; }
uint32_t ABoxCritical_Enter(void) { return masked++; }
void ABoxCritical_Exit(uint32_t key) { assert(masked == key + 1U); masked = key; }

int ABoxUart_SetEvents(ABoxUartId id, const ABoxUartEvents *table)
{
    assert(id == ABOX_BOARD_UART_TTL && !dma && !in_irq);
    assert(table && table->rx && table->error);
    ++attempts;
    flushed = 0;
    if (fail_at == FAIL_EVENTS) return 0;
    events = table;
    return 1;
}

int ABoxUart_FlushRx(ABoxUartId id)
{
    assert(id == ABOX_BOARD_UART_TTL && events && !dma && !in_irq);
    flushed = fail_at != FAIL_FLUSH;
    return flushed;
}

int ABoxUart_StartRx(ABoxUartId id, ABoxUartRxMode mode, uint8_t *data, uint16_t length)
{
    assert(id == ABOX_BOARD_UART_TTL && !dma && !in_irq && flushed);
    assert(mode == ABOX_UART_RX_CIRCULAR_DMA && data && length == DMA_SIZE);
    if (fail_at == FAIL_START) return 0;
    dma = data;
    cursor = 0;
    return 1;
}

uint32_t ABoxUart_LastError(ABoxUartId id)
{
    assert(id == ABOX_BOARD_UART_TTL);
    return last_error;
}

static void poll(void)
{
    PatrolA02Port_Poll(&receiver);
    assert(!masked && !in_irq && !(g_patrol_a02.sequence & 1U));
    assert(g_patrol_a02.active == (dma != NULL));
}

static void notify(unsigned position)
{
    assert(dma && !masked);
    in_irq = 1;
    uint32_t key = ABoxCritical_Enter();
    events->rx(events->context, dma, (uint16_t)position);
    ABoxCritical_Exit(key);
    in_irq = 0;
}

/* Report HT and TC at each half boundary, then IDLE at any shorter end. */
static void receive(const uint8_t *p, unsigned n)
{
    assert(dma);
    while (n) {
        unsigned take = DMA_SIZE / 2 - cursor % (DMA_SIZE / 2);
        if (take > n) take = n;
        memcpy(dma + cursor, p, take);
        cursor += take;
        notify(cursor);
        if (cursor == DMA_SIZE) cursor = 0;
        p += take;
        n -= take;
    }
}

static void uart_error(uint32_t error)
{
    assert(dma && !masked);
    dma = NULL; /* The platform stops RX before invoking the callback. */
    last_error = error;
    in_irq = 1;
    uint32_t key = ABoxCritical_Enter();
    events->error(events->context);
    ABoxCritical_Exit(key);
    in_irq = 0;
}

static uint8_t position[53], angle[35];
static void frame(uint8_t *f, unsigned n, uint8_t id, uint8_t count, float first, float second, float third)
{
    const float values[] = {first, second, third};
    memset(f, 0, n);
    f[0] = 0xaa; f[1] = 6; f[2] = 4; f[3] = 0x83;
    f[9] = (uint8_t)(n - 13);
    f[11] = id; f[12] = (uint8_t)(n - 15);
    f[15] = count; /* Device timestamp = count * 65536 us, little endian. */
    f[20] = count;
    memcpy(f + 21, values, sizeof(values));
    uint16_t crc = Modbus_Crc16(f, (uint16_t)(n - 2));
    f[n - 2] = (uint8_t)crc;
    f[n - 1] = (uint8_t)(crc >> 8);
}

static void sample(uint8_t count)
{
    frame(position, sizeof(position), 0x1d, count, 1.25f, -2.5f, 3.0f);
    frame(angle, sizeof(angle), 0x2a, count, 4.5f, -2.5f, 3.0f);
}

static void pair(uint8_t count)
{
    sample(count);
    receive(position, sizeof(position));
    receive(angle, sizeof(angle));
}

#if PATROL_T12_FOLLOW_ENABLED
#include "patrol_phy_remote.h"
#include "remote_service.h"

/* 复用 UART 夹具，经实际解码器、快照、T12 心跳和会话仲裁验证目标。 */
static void consume(PatrolA02Cursor *reader, PatrolA02Event expected)
{
    uint32_t ms = 0;
    PatrolFollowFix fix;
    PatrolA02Event e = PatrolA02Port_ReadFollow(reader, &fix, &ms);
    assert(e == expected);
    if (e != PATROL_A02_UNCHANGED)
        PatrolPhyRemote_OnFollowFix(e == PATROL_A02_NEW ? &fix : NULL, ms, tick);
    PatrolPhyRemote_Tick(tick, 1);
}

void test_a02_t12_bridge(uint32_t start)
{
    PatrolA02Cursor reader = {0};
    const PatrolCanFrame stick = {PATROL_PHY_REMOTE_JOYSTICK_ID, 8, {194,1,0,0,62,254}};
    const ChassisControl *control = RemoteService_State();
    tick = start;
    poll();
    consume(&reader, PATROL_A02_UNCHANGED);
    pair(1);
    poll();
    ++tick;
    consume(&reader, PATROL_A02_NEW);
    assert(PatrolPhyRemote_OnFrame(&stick, tick, tick));
    assert(!control->target_rpm); /* First pair was captured at the B edge. */
    sample(2);
    receive(angle, sizeof(angle));
    poll();
    consume(&reader, PATROL_A02_UNCHANGED);
    tick += 2;
    receive(position, sizeof(position));
    poll();
    ++g_patrol_a02.sequence; /* Writer preempted. Never spin or use a torn pair. */
    consume(&reader, PATROL_A02_UNCHANGED);
    ++g_patrol_a02.sequence;
    consume(&reader, PATROL_A02_NEW);
    assert(!control->target_rpm);
    assert(PatrolPhyRemote_OnFrame(&stick, tick, tick));
    /* hypot(1.25, 3) = 3.25 m, not the 4.5 m spherical field. */
    assert(control->target_rpm == 1300 && !control->target_steering_mdeg);
    const uint32_t deadline = control->lease_deadline_ms;
    tick = start + 100;
    consume(&reader, PATROL_A02_UNCHANGED);
    assert(control->target_rpm == 1300);
    ++tick; /* Age 100 ms from angle arrival even if the decoder task stalls. */
    consume(&reader, PATROL_A02_UNCHANGED);
    assert(!control->target_rpm && control->lease_deadline_ms == deadline);
    ++tick;
    pair(3);
    poll();
    consume(&reader, PATROL_A02_NEW);
    assert(PatrolPhyRemote_OnFrame(&stick, tick, tick) && control->target_rpm == 1300);
    uart_error(ABOX_UART_ERROR_FRAMING);
    consume(&reader, PATROL_A02_LOST);
    assert(!control->target_rpm && control->enable_request);
    poll();
    consume(&reader, PATROL_A02_UNCHANGED);
    ++tick;
    pair(4);
    poll();
    consume(&reader, PATROL_A02_NEW);
    assert(PatrolPhyRemote_OnFrame(&stick, tick, tick) && control->target_rpm == 1300);
    static const uint8_t noise[160];
    receive(noise, sizeof(noise));
    consume(&reader, PATROL_A02_LOST);
    assert(!control->target_rpm && !control->requested_rpm);
    poll();

    /* UART replays have new host arrival times, but only three distinct pairs can arm reverse. */
    const uint8_t counts[] = {5, 5, 5, 6, 7};
    for (unsigned i = 0; i < sizeof(counts); ++i) {
        tick += 10;
        frame(position, sizeof(position), 0x1d, counts[i], 0.66f, -2.5f, 0.88f);
        frame(angle, sizeof(angle), 0x2a, counts[i], 4.5f, 20.0f, 3.0f);
        receive(position, sizeof(position));
        receive(angle, sizeof(angle));
        poll();
        consume(&reader, i && counts[i] == counts[i-1] ? PATROL_A02_UNCHANGED : PATROL_A02_NEW);
        assert(!control->target_rpm && !control->requested_rpm);
        assert(PatrolPhyRemote_OnFrame(&stick, tick, tick));
        if (counts[i] < 7) assert(!control->requested_rpm);
    }
    /* hypot(0.66, 0.88) = 1.10 m. The old forward direction still requires a stopped chassis. */
    assert(control->reversal_pending && !control->target_rpm && control->requested_rpm == -375);
    assert(control->target_steering_mdeg == control->feedback.steering_actual_mdeg);
    uart_error(ABOX_UART_ERROR_FRAMING);
    consume(&reader, PATROL_A02_LOST);
    assert(!control->reversal_pending && !control->requested_rpm && control->enable_request);
}
#else
static void test_dma(void)
{
    tick = UINT32_MAX - 40U;
    uint32_t arrival = tick;
    poll();
    assert(attempts == 1 && g_patrol_a02.active && !g_patrol_a02.rx_bytes);
    uint32_t before = g_patrol_a02.sequence;
    sample(1);
    receive(position, 7);
    notify(7);
    receive(position + 7, 12);
    receive(position + 19, 13);
    notify(32);
    receive(position + 32, sizeof(position) - 32);
    receive(angle, 11);
    notify(64);
    receive(angle + 11, sizeof(angle) - 11);
    tick += 2;
    notify(cursor);
    assert(g_patrol_a02.sequence == before && !g_patrol_a02.fix.frames);
    poll();
    assert(g_patrol_a02.sequence != before && !g_patrol_a02.overruns);
    assert(g_patrol_a02.rx_bytes == 88 && g_patrol_a02.last_rx_ms == arrival);
    assert(g_patrol_a02.fix.frames == 2 && g_patrol_a02.fix.pairs == 1 && g_patrol_a02.fix.valid);
    assert(g_patrol_a02.fix.x_m == 1.25f && g_patrol_a02.fix.distance_m == 4.5f);
    assert(g_patrol_a02.fix.pair_ms == arrival);
    tick = arrival + 99U;
    poll();
    assert(g_patrol_a02.fix.valid);
    ++tick;
    poll();
    assert(!g_patrol_a02.fix.valid && g_patrol_a02.fix.pairs == 1 && attempts == 1);
}

/* Hold half a measurement and a partial frame across a loss. Neither may survive. */
static void test_loss(int overflow)
{
    static const uint8_t noise[160];
    tick = 100;
    poll();
    receive(noise, 71);
    pair(1); /* Exactly 159 queued bytes, leaves the FIFO cursor at its last byte. */
    poll();
    assert(g_patrol_a02.rx_bytes == 159 && !g_patrol_a02.overruns && g_patrol_a02.fix.valid);
    ++tick;
    sample(2);
    receive(position, sizeof(position));
    receive(angle, 11);
    poll();
    assert(g_patrol_a02.fix.positions == 2 && g_patrol_a02.fix.angles == 1);
    receive(angle + 11, sizeof(angle) - 11);
    if (overflow) receive(noise, 136); /* 160 total, including a complete pending pair. */
    else uart_error(ABOX_UART_ERROR_OVERRUN | ABOX_UART_ERROR_FRAMING);
    poll();
    assert(!g_patrol_a02.fix.valid && g_patrol_a02.fix.pairs == 1 && g_patrol_a02.fix.frames == 3);
    assert(g_patrol_a02.overruns == (unsigned)overflow && g_patrol_a02.uart_errors == (unsigned)!overflow);
    assert(g_patrol_a02.last_error == last_error && attempts == (overflow ? 1U : 2U));
    ++tick;
    receive(angle + 11, sizeof(angle) - 11);
    poll();
    assert(g_patrol_a02.fix.angles == 1);
    receive(angle, sizeof(angle));
    poll();
    assert(g_patrol_a02.fix.angles == 2 && !g_patrol_a02.fix.valid);
    receive(position, sizeof(position));
    poll();
    assert(g_patrol_a02.fix.valid && g_patrol_a02.fix.pairs == 2 && g_patrol_a02.fix.count == 2);
}

static void test_retry(void)
{
    tick = UINT32_MAX - 40U;
    for (fail_at = FAIL_EVENTS; fail_at <= FAIL_START; ++fail_at) {
        poll();
        assert(!dma && g_patrol_a02.start_failures == fail_at && !g_patrol_a02.fix.valid);
        tick += 99;
        poll();
        assert(attempts == fail_at);
        ++tick;
    }
    fail_at = 0;
    poll();
    assert(dma && attempts == 4 && !g_patrol_a02.uart_errors);
    pair(1);
    poll();
    assert(g_patrol_a02.fix.valid && g_patrol_a02.start_failures == 3);
}

static void test_backlog(void)
{
    tick = 10;
    poll();
    pair(1);
    tick += 30;
    poll();
    assert(g_patrol_a02.fix.valid && g_patrol_a02.fix.pair_ms == 10);
    sample(2);
    receive(position, sizeof(position));
    tick += 31;
    receive(angle, sizeof(angle)); /* A fresh suffix must not renew an old backlog. */
    poll();
    assert(g_patrol_a02.overruns == 1 && !g_patrol_a02.fix.valid && g_patrol_a02.fix.frames == 2);
    pair(3);
    poll();
    assert(g_patrol_a02.fix.valid && g_patrol_a02.fix.count == 3 && g_patrol_a02.fix.pairs == 2);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "dma")) test_dma();
    else if (!strcmp(argv[1], "overflow")) test_loss(1);
    else if (!strcmp(argv[1], "error")) test_loss(0);
    else if (!strcmp(argv[1], "retry")) test_retry();
    else if (!strcmp(argv[1], "backlog")) test_backlog();
    else return 1;
    return 0;
}
#endif
