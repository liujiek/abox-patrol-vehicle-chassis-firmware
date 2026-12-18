#ifndef PATROL_A02_PORT_H
#define PATROL_A02_PORT_H

#include "patrol_a02.h"
#include "patrol_follow.h"

/* 单写者发布，安全任务和 J-Link 读取前后的 sequence 必须相同且为偶数。 */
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

typedef struct {
    uint32_t pairs;
    uint8_t valid;
} PatrolA02Cursor;

typedef enum { PATROL_A02_UNCHANGED, PATROL_A02_LOST, PATROL_A02_NEW } PatrolA02Event;

/* 安全任务持有独立的零初始化游标。只交付新配对或失效沿，绝不等待诊断任务。 */
PatrolA02Event PatrolA02Port_ReadFollow(PatrolA02Cursor *cursor, PatrolFollowFix *fix,
                                        uint32_t *received_ms);

#endif
