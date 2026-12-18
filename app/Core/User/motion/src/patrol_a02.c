#include "patrol_a02.h"
#include "modbus_crc16.h"

#include <math.h>
#include <string.h>

enum {
    HEADER = 11, MAX_PAYLOAD = 242, TRAILER = 2,
    POSITION = 0x1D, SPHERICAL = 0x2A, RANGE = 0x2E,
    MAX_PAIR_MS = 30, MAX_SKEW_US = 10000
};

_Static_assert(sizeof(float) == 4, "A02 requires binary32");

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

/* A02 与目标 MCU 均为小端。TLV 内的数据未必对齐。 */
static float value(const uint8_t *p)
{
    float result;
    memcpy(&result, p, sizeof(result));
    return result;
}

/* 先检查整帧，禁止后部截断的 TLV 使前半帧提前生效。 */
static int valid_messages(const uint8_t *p, const uint8_t *end)
{
    while (p < end) {
        if (end - p < 2) return 0;
        uint8_t id = p[0], n = p[1];
        p += 2;
        if (end - p < n || (id == POSITION && n != 38) ||
            (id == SPHERICAL && n != 20) || (id == RANGE && n != 13 && n != 17))
            return 0;
        unsigned fields = id == RANGE ? 1U : (id == POSITION || id == SPHERICAL ? 3U : 0U);
        for (unsigned j = 0; j < fields; ++j)
            if (!isfinite(value(p + 8 + j * 4))) return 0;
        p += n;
    }
    return 1;
}

static void accept(PatrolA02Decoder *d, PatrolA02Snapshot *s, const uint8_t *uid,
                   uint8_t id, const uint8_t *p, uint32_t now)
{
    /* 首次配对后锁定接收机来源，测距值也不能被其他设备覆盖。 */
    if (d->have_pair && memcmp(uid, d->last_uid, 6)) return;
    if (id == RANGE) {
        ++s->ranges;
        s->range_m = value(p + 8);
        return;
    }
    if (id == POSITION) ++s->positions;
    else if (id == SPHERICAL) ++s->angles;
    else return;

    uint64_t us = 0;
    memcpy(&us, p, 7);
    uint8_t count = p[7];
    if (d->have_pair && us <= d->last_device_us) return;

    /* 同时保留两轮，允许角度先到、跨帧或相邻两轮交错。 */
    PatrolA02Pending *a = &d->pending[0], *b = &d->pending[1];
    PatrolA02Pending *slot = !a->type ? a : !b->type ? b :
        (now - a->arrival_ms >= now - b->arrival_ms ? a : b);
    for (unsigned i = 0; i < 2; ++i) {
        PatrolA02Pending *old = &d->pending[i];
        if (!old->type || old->count != count || memcmp(old->uid, uid, 6)) continue;
        slot = old;
        if (old->type == id && us <= old->device_us) return;
        uint64_t skew = us > old->device_us ? us - old->device_us : old->device_us - us;
        if (old->type != id && skew <= MAX_SKEW_US && now - old->arrival_ms <= MAX_PAIR_MS) {
            const uint8_t *saved = (const uint8_t *)old->fields;
            const uint8_t *pos = id == POSITION ? p + 8 : saved;
            const uint8_t *angle = id == SPHERICAL ? p + 8 : saved;
            s->x_m = value(pos);
            s->y_m = value(pos + 4);
            s->z_m = value(pos + 8);
            s->distance_m = value(angle);
            s->azimuth_deg = value(angle + 4);
            s->elevation_deg = value(angle + 8);
            s->pair_ms = old->arrival_ms;
            s->count = count;
            ++s->pairs;
            s->valid = 1;
            memcpy(d->last_uid, uid, 6);
            d->last_device_us = us > old->device_us ? us : old->device_us;
            d->have_pair = 1;
            for (unsigned j = 0; j < 2; ++j) {
                PatrolA02Pending *pending = &d->pending[j];
                if (pending->device_us <= d->last_device_us || memcmp(uid, pending->uid, 6))
                    pending->type = 0;
            }
            return;
        }
        if (us < old->device_us) return;
        break;
    }
    slot->type = id;
    slot->count = count;
    slot->device_us = us;
    slot->arrival_ms = now;
    memcpy(slot->uid, uid, 6);
    memcpy(slot->fields, p + 8, sizeof(slot->fields));
}

/* 有残帧时仍向后搜索经 CRC 确认的新帧，避免错误长度阻塞后续定位。 */
static void drain(PatrolA02Decoder *d, PatrolA02Snapshot *s, uint32_t now)
{
    unsigned partial = d->used;
    for (unsigned i = 0; i < d->used;) {
        const uint8_t *f = d->frame + i;
        unsigned left = d->used - i;
        if (f[0] != 0xAA || (left > 1 && f[1] != 0x06)) { ++i; continue; }
        if (left < HEADER) {
            if (partial == d->used) partial = i;
            break;
        }
        unsigned len = le16(f + 9);
        if (len > MAX_PAYLOAD) {
            if (partial == d->used) ++s->format_errors;
            ++i;
            continue;
        }
        unsigned end = HEADER + len;
        if (left < end + TRAILER) {
            if (partial == d->used) partial = i;
            ++i;
            continue;
        }
        if (Modbus_Crc16(f, (uint16_t)end) != le16(f + end)) {
            if (partial == d->used) ++s->crc_errors;
            ++i;
            continue;
        }
        if (partial != d->used) ++s->format_errors;
        partial = d->used;
        if (valid_messages(f + HEADER, f + end)) {
            ++s->frames;
            for (unsigned j = HEADER; j < end; j += 2U + f[j + 1])
                accept(d, s, f + 3, f[j], f + j + 2, now);
        } else ++s->format_errors;
        i += end + TRAILER;
    }
    if (partial) {
        d->used = (uint8_t)(d->used - partial);
        if (d->used) memmove(d->frame, d->frame + partial, d->used);
        d->partial_ms = now;
    }
}

void PatrolA02_Expire(PatrolA02Decoder *d, PatrolA02Snapshot *s, uint32_t now)
{
    if (s->valid && now - s->pair_ms >= PATROL_A02_FIX_TIMEOUT_MS) s->valid = 0;
    for (unsigned i = 0; i < 2; ++i)
        if (now - d->pending[i].arrival_ms > MAX_PAIR_MS) d->pending[i].type = 0;
    if (d->used && now - d->partial_ms > MAX_PAIR_MS) {
        d->used = 0;
        ++s->format_errors;
    }
}

void PatrolA02_Discard(PatrolA02Decoder *d, PatrolA02Snapshot *s)
{
    d->used = 0;
    d->pending[0].type = d->pending[1].type = 0;
    s->valid = 0;
}

void PatrolA02_Feed(PatrolA02Decoder *d, PatrolA02Snapshot *s,
                    const uint8_t *data, uint16_t size, uint32_t now)
{
    PatrolA02_Expire(d, s, now);
    while (size) {
        unsigned take = sizeof(d->frame) - d->used;
        if (take > size) take = size;
        if (!d->used) d->partial_ms = now;
        memcpy(d->frame + d->used, data, take);
        d->used = (uint8_t)(d->used + take);
        data += take;
        size = (uint16_t)(size - take);
        drain(d, s, now);
    }
}
