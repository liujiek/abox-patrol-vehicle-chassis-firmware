#include "patrol_follow.h"
#include "chassis_control.h"
#include <math.h>

enum {
    FOLLOW_LEVELS = 5,
    FOLLOW_STEP_MDEG = 6000,
    FOLLOW_STOP_DM = 20,
    FOLLOW_START_DM = 22,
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

uint8_t PatrolFollow_Update(PatrolFollowState* state, const PatrolFollowFix* fix,
                            int32_t max_rpm, PatrolFollowTarget* target)
{
    if (target) *target = (PatrolFollowTarget){0};
    if (!state) return 0U;
    if (!target || !fix || max_rpm <= 0 || max_rpm > CHASSIS_MAX_RPM ||
        !isfinite(fix->azimuth_deg) || !isfinite(fix->x_m) || !isfinite(fix->z_m)) {
        *state = (PatrolFollowState){0};
        return 0U;
    }

    const float distance = sqrtf(fix->x_m * fix->x_m + fix->z_m * fix->z_m);
    if (!isfinite(distance)) {
        *state = (PatrolFollowState){0};
        return 0U;
    }

    state->level = steering_level(fix->azimuth_deg, state->level);
    target->steering_mdeg = state->level * FOLLOW_STEP_MDEG;

    /* 先计算水平距离，再对速度分档。重新起步用未舍入距离，避免 2.15 m 提前起步。 */
    const float dm = distance * 10.0f;
    const int rounded_dm = dm >= FOLLOW_FULL_DM ? FOLLOW_FULL_DM : (int)(dm + 0.5f);
    if (rounded_dm <= FOLLOW_STOP_DM || (!state->moving && dm < FOLLOW_START_DM)) {
        state->moving = 0U;
        return 1U;
    }

    target->drive_rpm = (int16_t)(max_rpm * (rounded_dm - FOLLOW_STOP_DM) /
                                  (FOLLOW_FULL_DM - FOLLOW_STOP_DM));
    state->moving = target->drive_rpm > 0;
    return 1U;
}
