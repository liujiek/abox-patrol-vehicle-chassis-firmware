#include "patrol_follow.h"
#include "chassis_control.h"
#include <math.h>

enum {
    FOLLOW_LEVELS = 5,
    FOLLOW_STEP_MDEG = 6000,
    FOLLOW_STOP_DM = 20,
    FOLLOW_START_DM = 22,
    FOLLOW_FULL_DM = 40,
    REVERSE_STEP_RPM = 125
};

_Static_assert(FOLLOW_LEVELS * FOLLOW_STEP_MDEG <= CHASSIS_MAX_STEERING_MDEG,
               "Follow steering exceeds the chassis limit");

/* 降档门限低 2°，同一帧可跨多档。左右换向时从直行重新判定。 */
static int8_t steering_level(float azimuth, int8_t previous)
{
    static const uint8_t enter_deg[FOLLOW_LEVELS] = {10, 15, 25, 35, 45};
    const int sign = azimuth > 0.0f ? -1 : 1;
    const float angle = fminf(fabsf(azimuth), 50.0f);
    const int prior = sign * previous;
    int level = 0;
    while (level < FOLLOW_LEVELS) {
        const int threshold = enter_deg[level] - (prior > level ? 2 : 0);
        if (angle < threshold) break;
        ++level;
    }
    return (int8_t)(sign * level);
}

/* 直接比较未舍入的米值。每 15 cm 一档，远离时多走 5 cm 才降档。
 * 显式列出两侧阈值，避免浮点累加改变边界。一次定位可跨多档。 */
static int reverse_gear(float distance, int previous)
{
    static const struct { float enter_m, leave_m; } thresholds[] = {
        {1.35f, 1.40f}, {1.20f, 1.25f}, {1.05f, 1.10f}, {0.90f, 0.95f},
        {0.75f, 0.80f}, {0.60f, 0.65f}, {0.45f, 0.50f}
    };
    enum { GEARS = 1 + sizeof(thresholds) / sizeof(thresholds[0]) };
    _Static_assert(GEARS <= 8 && GEARS * REVERSE_STEP_RPM == 1000,
                   "Reverse gears must fit signed speed_stage and peak at 1000 rpm");
    int gear = 1;
    while (gear < GEARS) {
        const float limit = previous > gear ? thresholds[gear - 1].leave_m : thresholds[gear - 1].enter_m;
        if (distance >= limit) break;
        ++gear;
    }
    return gear;
}

static void hold(PatrolFollowState* state, PatrolFollowTarget* target)
{
    state->level = state->speed_stage = 0;
    target->hold_angle = 1U;
}

uint8_t PatrolFollow_Update(PatrolFollowState* state, const PatrolFollowFix* fix,
                            int32_t max_rpm, PatrolFollowTarget* target)
{
    if (target) *target = (PatrolFollowTarget){0};
    if (!state) return 0U;
    if (!target || !fix || max_rpm <= 0 || max_rpm > CHASSIS_MAX_RPM ||
        !isfinite(fix->azimuth_deg) || !isfinite(fix->x_m) || !isfinite(fix->z_m)) {
        goto invalid;
    }

    const float distance = sqrtf(fix->x_m * fix->x_m + fix->z_m * fix->z_m);
    if (!isfinite(distance)) goto invalid;

    /* 极近保护优先于最高倒档。不锁故障，恢复和倒车确认可使用同一批新配对。 */
    if (distance <= 0.30f || (state->clearance_remaining && distance < 0.35f)) {
        state->clearance_remaining = PATROL_FOLLOW_CONFIRMATIONS;
        state->reverse_samples = 0U;
        hold(state, target);
        return 1U;
    }
    const int reverse = distance < 1.50f;
    if (!reverse) state->reverse_samples = 0U;
    else if (state->reverse_samples < PATROL_FOLLOW_CONFIRMATIONS) ++state->reverse_samples;
    if (state->clearance_remaining) --state->clearance_remaining;
    if (state->clearance_remaining || (reverse && state->reverse_samples < PATROL_FOLLOW_CONFIRMATIONS)) {
        hold(state, target);
        return 1U;
    }

    if (reverse != (state->speed_stage < 0)) state->level = 0;
    state->level = steering_level(reverse ? -fix->azimuth_deg : fix->azimuth_deg, state->level);
    target->steering_mdeg = state->level * FOLLOW_STEP_MDEG;

    if (reverse) {
        const int gear = reverse_gear(distance, -state->speed_stage);
        const int rpm = gear * REVERSE_STEP_RPM;
        state->speed_stage = (int8_t)-gear;
        target->drive_rpm = (int16_t)-(rpm > max_rpm ? max_rpm : rpm);
        return 1U;
    }

    /* 先计算水平距离，再对速度分档。重新起步用未舍入距离，避免 2.15 m 提前起步。 */
    const float dm = distance * 10.0f;
    const int rounded_dm = dm >= FOLLOW_FULL_DM ? FOLLOW_FULL_DM : (int)(dm + 0.5f);
    if (rounded_dm <= FOLLOW_STOP_DM || (state->speed_stage <= 0 && dm < FOLLOW_START_DM)) {
        state->speed_stage = 0;
        return 1U;
    }

    target->drive_rpm = (int16_t)(max_rpm * (rounded_dm - FOLLOW_STOP_DM) /
                                  (FOLLOW_FULL_DM - FOLLOW_STOP_DM));
    state->speed_stage = target->drive_rpm > 0;
    return 1U;

invalid:
    *state = (PatrolFollowState){
        .clearance_remaining = state->clearance_remaining ? PATROL_FOLLOW_CONFIRMATIONS : 0U
    };
    return 0U;
}
