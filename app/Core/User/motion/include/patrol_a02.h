#ifndef PATROL_A02_H
#define PATROL_A02_H

#include <stdint.h>

/* 从同轮最早分量到达时计时。解析器和运动监督使用同一有效期。 */
#define PATROL_A02_FIX_TIMEOUT_MS 100U

/* 仅 valid 表示有新鲜配对。失效时保留上次测量用于观察，单独测距无方向。 */
typedef struct {
    uint32_t frames, crc_errors, format_errors;
    uint32_t positions, angles, ranges, pairs;
    uint32_t pair_ms, count, valid;
    float x_m, y_m, z_m;
    float distance_m, azimuth_deg, elevation_deg, range_m;
} PatrolA02Snapshot;

typedef struct {
    uint64_t device_us;
    uint32_t arrival_ms;
    float fields[3];
    uint8_t uid[6], count, type;
} PatrolA02Pending;

/* 调用者持有并零初始化，整个解码过程限单一任务访问。 */
typedef struct {
    PatrolA02Pending pending[2];
    uint64_t last_device_us;
    uint8_t last_uid[6], have_pair;
    uint8_t used;
    uint32_t partial_ms;
    uint8_t frame[255];
} PatrolA02Decoder;

void PatrolA02_Feed(PatrolA02Decoder *d, PatrolA02Snapshot *s,
                    const uint8_t *data, uint16_t size, uint32_t now_ms);
void PatrolA02_Expire(PatrolA02Decoder *d, PatrolA02Snapshot *s, uint32_t now_ms);
void PatrolA02_Discard(PatrolA02Decoder *d, PatrolA02Snapshot *s);

#endif
