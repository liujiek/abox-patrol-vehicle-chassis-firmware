#include "patrol_follow.h"
#include "chassis_control.h"
#include <math.h>

enum {
    FOLLOW_LEVELS = 5,
    FOLLOW_STEP_MDEG = 6000,
    FOLLOW_STOP_DM = 20,
    FOLLOW_START_DM = 22,
    FOLLOW_FULL_DM = 40,
    REVERSE_STEP_RPM = 250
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

/* 用原始米值分档。靠近立即升档，远离多走 5 cm 才降档，1.50 m 停车不延迟。 */
static int reverse_gear(float distance, int previous)
{
    static const float enter[] = {1.25f, 1.00f, 0.75f};
    static const float leave[] = {1.30f, 1.05f, 0.80f};
    int gear = 1;
    while (gear <= 3 && distance < (previous > gear ? leave : enter)[gear - 1])
        ++gear;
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
    if (distance < 0.50f || (state->clearance_remaining && distance < 0.55f)) {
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
