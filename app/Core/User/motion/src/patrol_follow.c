#include "patrol_follow.h"
#include "chassis_control.h"
#include <math.h>

enum {
    FOLLOW_LEVELS = 5,
    FOLLOW_STEP_MDEG = 6000,
    FOLLOW_SPEED_BASE_DM = 20,
    FOLLOW_FULL_DM = 40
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

/* 初选每 40 cm 一档，远离时多走 5 cm 才降档。直接比较未舍入的距离。 */
static int reverse_gear(float distance, int previous)
{
    if (distance >= (previous >= 2 ? 1.15f : 1.10f)) return 1;
    if (distance >= (previous >= 3 ? 0.75f : 0.70f)) return 2;
    return 3;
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

    /* 用限幅前的原始方位角。停车和回中完成前，不因定位短暂回到范围内而重新起步。 */
    if (fabsf(fix->azimuth_deg) > PATROL_FOLLOW_LIMIT_DEG ||
        state->angle_stop == PATROL_FOLLOW_CENTERING) {
        if (state->angle_stop == PATROL_FOLLOW_TRACKING) {
            state->angle_stop = PATROL_FOLLOW_CENTERING;
            target->request_stop = 1U;
        }
        if (distance <= 0.30f || state->clearance_remaining)
            state->clearance_remaining = PATROL_FOLLOW_CONFIRMATIONS;
        state->reverse_samples = 0U;
        hold(state, target);
        return 1U;
    }
    state->angle_stop = PATROL_FOLLOW_TRACKING;

    /* 会话层在双轮停稳前暂停送入定位。恢复和倒车确认可使用同一批停稳后新配对。 */
    if (distance <= 0.30f || (state->clearance_remaining && distance < 0.35f)) {
        target->request_stop = !state->clearance_remaining;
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
        static const int16_t reverse_rpm[] = {333, 667, 1000};
        const int gear = reverse_gear(distance, -state->speed_stage);
        const int rpm = reverse_rpm[gear - 1];
        state->speed_stage = (int8_t)-gear;
        target->drive_rpm = (int16_t)-(rpm > max_rpm ? max_rpm : rpm);
        return 1U;
    }

    /* 起停用未舍入的水平距离。1.85～2.00 m 之间只延续已有前进目标。 */
    if (distance <= 1.85f || (state->speed_stage <= 0 && distance < 2.00f)) {
        state->speed_stage = 0;
        return 1U;
    }

    /* 保留以 2.00 m 为基准的原有分档，近距离前进至少使用第一档。 */
    const float dm = distance * 10.0f;
    const int rounded_dm = dm >= FOLLOW_FULL_DM ? FOLLOW_FULL_DM : (int)(dm + 0.5f);
    const int step = rounded_dm > FOLLOW_SPEED_BASE_DM ? rounded_dm - FOLLOW_SPEED_BASE_DM : 1;
    target->drive_rpm = (int16_t)(max_rpm * step / (FOLLOW_FULL_DM - FOLLOW_SPEED_BASE_DM));
    state->speed_stage = target->drive_rpm > 0;
    return 1U;

invalid:
    *state = (PatrolFollowState){
        .clearance_remaining = state->clearance_remaining ? PATROL_FOLLOW_CONFIRMATIONS : 0U
    };
    return 0U;
}
