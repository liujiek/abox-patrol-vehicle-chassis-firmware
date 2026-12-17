#include "patrol_follow.h"
#include "chassis_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static PatrolFollowTarget update(PatrolFollowState* state, float x, float z, float azimuth)
{
    const PatrolFollowFix fix = {x, z, azimuth};
    PatrolFollowTarget target;
    assert(PatrolFollow_Update(state, &fix, 1000, &target));
    return target;
}

static void test_steering(void)
{
    static const int enter[] = {10, 15, 25, 35, 45};
    for (int side = -1; side <= 1; side += 2) {
        PatrolFollowState state = {0};
        for (int n = 0; n < 5; ++n) {
            float threshold = (float)enter[n];
            assert(update(&state, 0, 3, side * (threshold - 0.01f)).steering_mdeg == -side*n*6000);
            assert(update(&state, 0, 3, side * threshold).steering_mdeg == -side*(n+1)*6000);
            assert(update(&state, 0, 3, side * (threshold - 2)).steering_mdeg == -side*(n+1)*6000);
            assert(update(&state, 0, 3, side * (threshold - 2.01f)).steering_mdeg == -side*n*6000);
        }
        for (int deg = 45; deg <= 90; ++deg) {
            PatrolFollowTarget t = update(&state, 0, 3, (float)(side * deg));
            assert(t.steering_mdeg == -side*30000 && t.drive_rpm == 500);
        }
        /* A jump can skip levels, but the opposite side cannot inherit hysteresis. */
        assert(update(&state, 0, 3, side * 8.0f).steering_mdeg == -side*6000);
        assert(update(&state, 0, 3, -side * 8.0f).steering_mdeg == 0);
        assert(update(&state, 0, 3, side * 60.0f).steering_mdeg == -side*30000);
        assert(update(&state, 0, 3, -side * 44.0f).steering_mdeg == side*24000);
        assert(update(&state, 0, 3, 0).steering_mdeg == 0);
    }
}

static void test_distance(void)
{
    PatrolFollowState state = {0};
    assert(update(&state, 0, 2.19f, 0).drive_rpm == 0);
    assert(update(&state, 0, 2.20f, 0).drive_rpm == 100);
    assert(update(&state, 0, 2.10f, 0).drive_rpm == 50);
    assert(update(&state, 0, 2.00f, 0).drive_rpm == 0);
    assert(update(&state, 0, 2.10f, 0).drive_rpm == 0);
    assert(update(&state, 0, 1.00f, 0).drive_rpm == 0);
    assert(update(&state, 1.8f, 2.4f, 37).drive_rpm == 500);
    assert(update(&state, -1.8f, 2.4f, -37).drive_rpm == 500);
    assert(update(&state, 0, 2.449f, 0).drive_rpm == 200);
    assert(update(&state, 0, 2.45f, 0).drive_rpm == 250);
    for (int dm = 21; dm <= 45; ++dm) {
        int expected = dm < 40 ? (dm - 20) * 50 : 1000;
        for (int deg = -75; deg <= 75; ++deg)
            assert(update(&state, 0, dm / 10.0f, (float)deg).drive_rpm == expected);
    }
    PatrolFollowTarget target;
    const PatrolFollowFix fix = {0, 3, 0};
    assert(PatrolFollow_Update(&state, &fix, 750, &target) && target.drive_rpm == 375);
}

static void test_invalid(void)
{
    const PatrolFollowFix invalid[] = {{NAN, 3, 0}, {0, INFINITY, 0}, {0, 3, -INFINITY}};
    const PatrolFollowFix valid = {0, 3, 50};
    const int limits[] = {1000, 1000, 1000, 1000, 0, -1, CHASSIS_MAX_RPM + 1};
    const PatrolFollowFix* fixes[] = {&invalid[0], &invalid[1], &invalid[2], NULL, &valid, &valid, &valid};
    PatrolFollowState state = {0};
    for (unsigned i = 0; i < sizeof(limits)/sizeof(limits[0]); ++i) {
        PatrolFollowTarget target = update(&state, 0, 4, 55);
        assert(!PatrolFollow_Update(&state, fixes[i], limits[i], &target));
        assert(!target.drive_rpm && !target.steering_mdeg && !state.level && !state.moving);
        target = update(&state, 0, 2.1f, 9);
        assert(!target.drive_rpm && !target.steering_mdeg);
    }
}

int main(void)
{
    test_steering();
    test_distance();
    test_invalid();
    puts("PASS signed follow steering, hysteresis, distance-only speed and invalid input");
    return 0;
}
