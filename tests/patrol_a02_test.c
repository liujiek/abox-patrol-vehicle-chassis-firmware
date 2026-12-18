#include "patrol_a02.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

enum { POSITION = 0x1d, ANGLE = 0x2a, RANGE = 0x2e };
typedef struct { uint8_t bytes[255]; } Frame;
static const Frame header = {{0xaa, 6, 4, 0x83, 0xe3, 0xa1, 0x65, 0x44, 0x9e}};
static PatrolA02Decoder d;
static PatrolA02Snapshot s;

static void reset(void)
{
    d = (PatrolA02Decoder){0};
    s = (PatrolA02Snapshot){0};
}

static void little(uint8_t *dst, uint64_t value, unsigned size)
{
    for (unsigned i = 0; i < size; ++i) dst[i] = (uint8_t)(value >> (8 * i));
}

static uint8_t *append(Frame *f, uint8_t type, uint8_t size)
{
    uint8_t *p = f->bytes + 11 + f->bytes[9];
    assert(f->bytes[9] + size + 2 <= 242);
    f->bytes[9] = (uint8_t)(f->bytes[9] + size + 2);
    p[0] = type;
    p[1] = size;
    return p + 2;
}

static void sample(Frame *f, uint8_t type, uint8_t size, uint8_t count, uint64_t us,
                   float a, float b, float c)
{
    uint8_t *p = append(f, type, size);
    little(p, us, 7);
    p[7] = count;
    const float fields[] = {a, b, c};
    for (unsigned i = 0; i < (type == RANGE ? 1U : 3U); ++i) {
        uint32_t bits;
        memcpy(&bits, &fields[i], sizeof(bits));
        little(p + 8 + 4 * i, bits, 4);
    }
}

static Frame measurement(uint8_t type, uint8_t count, uint64_t us)
{
    Frame f = header;
    if (type == POSITION) sample(&f, POSITION, 38, count, us, -1.5f, 2, 3);
    else sample(&f, ANGLE, 20, count, us, 4, -20, 5);
    return f;
}

static Frame pair(uint8_t count, uint64_t us)
{
    Frame f = measurement(POSITION, count, us);
    append(&f, 0xf0, 1)[0] = 42;
    sample(&f, ANGLE, 20, count, us + 3000, 4, -20, 5);
    return f;
}

static uint16_t seal(Frame *f)
{
    uint16_t n = 11 + f->bytes[9], crc = 0xffff;
    for (unsigned i = 0; i < n; ++i) {
        crc ^= f->bytes[i];
        for (int j = 0; j < 8; ++j) crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
    }
    little(f->bytes + n, crc, 2);
    return n + 2;
}

static void push(Frame f, uint32_t ms)
{
    uint16_t size = seal(&f);
    PatrolA02_Feed(&d, &s, f.bytes, size, ms);
}

static void test_vendor_and_expiry(void)
{
    /* Independent vendor vector, including the CRC16/MODBUS trailer. */
    static const uint8_t angle[] = {
        0xaa,6,4,0x83,0xe3,0xa1,0x65,0x44,0x9e,0x16,0,0x2a,0x14,0x15,0xcd,0x5b,7,0,0,0,11,
        0xcd,0xcc,0x0c,0x40,0x33,0x33,0x53,0x40,0xcd,0xcc,0x8c,0x40,0x35,0xde
    };
    reset();
    for (unsigned i = 0; i < sizeof(angle); ++i) PatrolA02_Feed(&d, &s, angle + i, 1, 0);
    assert(s.frames == 1 && s.angles == 1 && !s.pairs && !s.valid);
    Frame pos = measurement(POSITION, 11, 123459789);
    push(pos, 3);
    assert(s.frames == 2 && s.positions == 1 && s.valid && s.pairs == 1 && s.count == 11);
    assert(s.pair_ms == 0 && s.x_m == -1.5f && s.y_m == 2 && s.z_m == 3);
    assert(s.distance_m == 2.2f && s.azimuth_deg == 3.3f && s.elevation_deg == 4.4f);
    PatrolA02_Feed(&d, &s, angle, sizeof(angle), 70);
    push(pos, 73);
    PatrolA02_Expire(&d, &s, 99);
    assert(s.valid && s.pairs == 1 && s.pair_ms == 0);
    PatrolA02_Expire(&d, &s, 100);
    assert(!s.valid);
    PatrolA02_Feed(&d, &s, angle, sizeof(angle), 110);
    push(pos, 113);
    assert(!s.valid && s.pairs == 1);
}

static void test_pairing(void)
{
    reset();
    const uint64_t us = UINT64_C(0x32ffffffffff00);
    push(measurement(POSITION, 255, us), 10);
    push(measurement(POSITION, 0, us + 20000), 30);
    push(measurement(ANGLE, 255, us + 3000), 31);
    assert(s.pairs == 1 && s.count == 255 && s.pair_ms == 10);
    push(measurement(ANGLE, 0, us + 23000), 33);
    assert(s.pairs == 2 && s.count == 0 && s.pair_ms == 30);
    push(pair(1, us + 20000), 40); /* Equal and older device times, different CNT. */
    push(pair(2, us + 10000), 45);
    assert(s.pairs == 2 && s.count == 0 && s.pair_ms == 30);
    push(pair(0, us + 5120000), 5150); /* A new round may reuse CNT. */
    assert(s.pairs == 3 && s.valid && s.pair_ms == 5150);

    /* A late angle cannot revive an older position over an intervening full pair. */
    reset();
    push(measurement(POSITION, 1, 100000), 10);
    push(pair(2, 102000), 12);
    push(measurement(ANGLE, 1, 106000), 16);
    assert(s.pairs == 1 && s.count == 2 && s.pair_ms == 12);

    /* Even a complete, newer pair must not switch the receiver's UID. */
    Frame foreign = pair(3, 200000);
    foreign.bytes[3] ^= 1;
    push(foreign, 32);
    assert(s.valid && s.pairs == 1 && s.count == 2 && s.pair_ms == 12);
    PatrolA02_Expire(&d, &s, 112);
    push(foreign, 113);
    assert(!s.valid && s.pairs == 1);
    push(pair(4, 140000), 114);
    assert(s.valid && s.pairs == 2 && s.count == 4 && s.pair_ms == 114);

    reset();
    push(measurement(POSITION, 1, 100000), 1);
    push(measurement(ANGLE, 2, 103000), 2);
    Frame other = measurement(ANGLE, 1, 103000);
    other.bytes[8] ^= 1;
    push(other, 3);
    push(measurement(POSITION, 3, 120000), 20);
    push(measurement(ANGLE, 3, 130001), 23);
    push(measurement(ANGLE, 4, 143000), 40);
    push(measurement(ANGLE, 4, 143000), 60); /* Duplicate must not extend the 30 ms window. */
    push(measurement(POSITION, 4, 140000), 71);
    assert(!s.pairs && !s.valid);

    reset();
    const uint32_t start = UINT32_MAX - 20;
    push(measurement(ANGLE, 5, 170000), start);
    push(measurement(POSITION, 5, 160000), start + 30);
    assert(s.pairs == 1 && s.valid && s.pair_ms == start);
    PatrolA02_Expire(&d, &s, start + 99);
    assert(s.valid);
    PatrolA02_Expire(&d, &s, start + 100);
    assert(!s.valid);
}

static void test_stream(void)
{
    reset();
    Frame range = header;
    sample(&range, RANGE, 13, 8, 1000000, 3.25f, 0, 0);
    push(range, 1);
    assert(s.ranges == 1 && s.range_m == 3.25f && !s.pairs && !s.valid);
    Frame good = pair(9, 1020000), bad = pair(8, 1000000), status = header;
    append(&status, 0xf0, 240); /* Largest legal payload, no measurements. */
    uint16_t nb = seal(&bad), ng = seal(&good), ns = seal(&status);
    bad.bytes[nb - 1] ^= 1;
    uint8_t stream[768] = {1, 2, 0xaa, 0};
    memcpy(stream + 4, bad.bytes, nb);
    memcpy(stream + 4 + nb, good.bytes, ng);
    memcpy(stream + 4 + nb + ng, status.bytes, ns);
    PatrolA02_Feed(&d, &s, stream, (uint16_t)(4 + nb + ng + ns), 20);
    assert(s.crc_errors == 1 && s.frames == 3 && s.pairs == 1 && s.count == 9);
    assert(s.positions == 1 && s.angles == 1 && s.azimuth_deg == -20 && s.distance_m == 4);
    range = header;
    sample(&range, RANGE, 17, 10, 1040000, 5.75f, 0, 0);
    push(range, 90);
    assert(s.ranges == 2 && s.range_m == 5.75f && s.pairs == 1 && s.pair_ms == 20);
    assert(s.distance_m == 4 && s.valid);
    PatrolA02_Expire(&d, &s, 120);
    assert(!s.valid);

    reset();
    Frame oversized = header;
    oversized.bytes[9] = 243;
    PatrolA02_Feed(&d, &s, oversized.bytes, sizeof(oversized.bytes), 0);
    assert(s.format_errors == 1 && !s.frames);
    oversized.bytes[9] = 0;
    oversized.bytes[10] = 1; /* N=256 is not an empty payload. */
    PatrolA02_Feed(&d, &s, oversized.bytes, 11, 1);
    assert(s.format_errors == 2 && !s.frames);
    PatrolA02_Feed(&d, &s, status.bytes, 15, 2); /* Truncated, N=242 still plausible. */
    for (uint16_t i = 0; i < ng; ++i) PatrolA02_Feed(&d, &s, good.bytes + i, 1, 3);
    assert(s.format_errors && s.frames == 1 && s.pairs == 1 && s.count == 9);
}

static void test_bad_messages(void)
{
    reset();
    push(pair(4, 100000), 10);
    Frame f = pair(5, 120000);
    sample(&f, RANGE, 13, 5, 120000, 99, 0, 0);
    append(&f, ANGLE, 20);
    --f.bytes[9]; /* Valid leading TLVs must not leak from a malformed frame. */
    push(f, 30);
    static const uint8_t bad[][2] = {{POSITION, 37}, {ANGLE, 21}, {RANGE, 14}};
    for (unsigned i = 0; i < sizeof(bad)/sizeof(bad[0]); ++i) {
        f = header;
        append(&f, bad[i][0], bad[i][1]);
        push(f, 40 + i);
    }
    f = header;
    sample(&f, POSITION, 38, 6, 140000, 1, NAN, 3);
    push(f, 50);
    f = header;
    sample(&f, ANGLE, 20, 6, 143000, 4, 5, -INFINITY);
    push(f, 53);
    f = header;
    sample(&f, RANGE, 17, 7, 160000, INFINITY, 0, 0);
    push(f, 70);
    assert(s.format_errors == 7 && s.frames == 1 && !s.ranges && s.range_m == 0);
    assert(s.angles == 1 && s.positions == 1 && s.pairs == 1 && s.count == 4 && s.pair_ms == 10);
    PatrolA02_Expire(&d, &s, 110);
    assert(!s.valid);
}

static void test_discard(void)
{
    reset();
    push(pair(1, 100000), 1);
    push(measurement(POSITION, 2, 120000), 21);
    Frame partial = pair(3, 140000);
    uint16_t n = seal(&partial);
    PatrolA02_Feed(&d, &s, partial.bytes, 14, 22);
    PatrolA02_Discard(&d, &s);
    assert(!s.valid);
    PatrolA02_Feed(&d, &s, partial.bytes + 14, n - 14, 23);
    push(measurement(ANGLE, 2, 123000), 24);
    assert(!s.valid);
    push(pair(4, 160000), 61);
    assert(s.valid && s.count == 4 && s.pair_ms == 61);

    reset();
    PatrolA02_Feed(&d, &s, partial.bytes, 14, 1);
    PatrolA02_Expire(&d, &s, 32);
    PatrolA02_Feed(&d, &s, partial.bytes + 14, n - 14, 33);
    assert(!s.frames && !s.valid && s.format_errors == 1);
    push(pair(4, 160000), 40);
    assert(s.pairs == 1 && s.valid && s.count == 4);
}

int main(void)
{
    test_vendor_and_expiry();
    test_pairing();
    test_stream();
    test_bad_messages();
    test_discard();
    puts("PASS A02 stream recovery, pairing, freshness and discard");
    return 0;
}
