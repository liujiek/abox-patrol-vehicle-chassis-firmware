#ifndef PATROL_A02_PORT_H
#define PATROL_A02_PORT_H

#include "patrol_a02.h"

/* 只供 J-Link 观察。读前读后 sequence 必须相同且为偶数。 */
typedef struct {
    uint32_t sequence, active, rx_bytes, last_rx_ms;
    uint32_t uart_errors, last_error, overruns, start_failures;
    PatrolA02Snapshot fix;
} PatrolA02Monitor;

extern volatile PatrolA02Monitor g_patrol_a02;

typedef struct {
    PatrolA02Decoder decoder;
    PatrolA02Snapshot fix;
    uint32_t attempt_ms;
    uint8_t retry;
} PatrolA02Receiver;

/* 仅由 V3 诊断任务调用，首次调用启动接收。 */
void PatrolA02Port_Poll(PatrolA02Receiver *receiver);

#endif
