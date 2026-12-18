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

static PatrolFollowTarget start_reverse(PatrolFollowState* state, float z, float azimuth)
{
    for (int i = 0; i < 2; ++i) {
        PatrolFollowTarget t = update(state, 0, z, azimuth);
        assert(!t.drive_rpm && t.hold_angle);
    }
    PatrolFollowTarget t = update(state, 0, z, azimuth);
    assert(t.drive_rpm < 0 && !t.hold_angle);
    return t;
}

static void test_reverse_gears(void)
{
    /* Check all initial boundaries before any hysteresis, without rounding to dm. */
    for (int mm = 500; mm < 1500; ++mm) {
        PatrolFollowState s = {0};
        int gear = 1 + (1499 - mm) / 250;
        assert(start_reverse(&s, mm / 1000.0f, 0).drive_rpm == -250 * gear);
    }
    PatrolFollowState s = {0};
    assert(start_reverse(&s, 1.49f, 0).drive_rpm == -250);
    const float enter[] = {1.25f, 1.0f, 0.75f};
    const float leave[] = {1.30f, 1.05f, 0.80f};
    for (int i = 0; i < 3; ++i) {
        int slow = -(i + 1) * 250;
        assert(update(&s, 0, enter[i], 0).drive_rpm == slow);
        assert(update(&s, 0, enter[i] - .001f, 0).drive_rpm == slow - 250);
        assert(update(&s, 0, leave[i] - .001f, 0).drive_rpm == slow - 250);
        assert(update(&s, 0, leave[i], 0).drive_rpm == slow);
        assert(update(&s, 0, enter[i] - .001f, 0).drive_rpm == slow - 250);
    }
    assert(update(&s, 0, 1.30f, 0).drive_rpm == -250);
    assert(update(&s, .3f, .4f, 0).drive_rpm == -1000);
    const PatrolFollowFix close = {0, .5f, 20};
    PatrolFollowTarget target;
    assert(PatrolFollow_Update(&s, &close, 2000, &target) && target.drive_rpm == -1000);
    assert(PatrolFollow_Update(&s, &close, 600, &target) && target.drive_rpm == -600);
    assert(!update(&s, 0, 1.50f, 0).drive_rpm);
    assert(!update(&s, 0, 2.10f, 0).drive_rpm);
    assert(update(&s, 0, 2.20f, 0).drive_rpm == 100);
    assert(!update(&s, 0, .75f, 0).drive_rpm);
    assert(!update(&s, 0, 1.50f, 0).drive_rpm);
    assert(start_reverse(&s, 1.25f, 0).drive_rpm == -250);
}

static void test_reverse_steering(void)
{
    for (int side = -1; side <= 1; side += 2) {
        PatrolFollowState s = {0};
        assert(start_reverse(&s, 1.20f, 9 * side).steering_mdeg == 0);
        const int enter[] = {10, 15, 25, 35, 45};
        for (int i = 0; i < 5; ++i) {
            float a = (float)enter[i];
            int angle = side * 6000 * (i + 1);
            assert(update(&s, 0, 1.2f, side*a).steering_mdeg == angle);
            assert(update(&s, 0, 1.2f, side*(a-2)).steering_mdeg == angle);
            assert(update(&s, 0, 1.2f, side*(a-2.01f)).steering_mdeg == angle-side*6000);
        }
        PatrolFollowTarget t = update(&s, 0, 1.2f, side * 90);
        assert(t.steering_mdeg == side * 30000 && t.drive_rpm == -500);
        assert(!update(&s, 0, 1.2f, -side * 9).steering_mdeg);
        assert(update(&s, 0, 1.2f, side * 50).steering_mdeg == side * 30000);
        assert(!update(&s, 0, 3.0f, -side * 9).steering_mdeg);
    }
}

static void test_proximity(void)
{
    PatrolFollowState s = {0};
    PatrolFollowTarget t = start_reverse(&s, .50f, 50);
    assert(t.drive_rpm == -1000);
    t = update(&s, 0, .4999f, -45);
    assert(t.hold_angle && !t.drive_rpm);
    for (int i = 0; i < 4; ++i) assert(update(&s, 0, .50f, 50).hold_angle);
    assert(update(&s, 0, .55f, 50).hold_angle);
    assert(update(&s, 0, .70f, 50).hold_angle);
    assert(update(&s, 0, .5499f, 50).hold_angle);
    assert(update(&s, 0, .55f, 50).hold_angle);
    assert(!PatrolFollow_Update(&s, NULL, 2000, &t));
    assert(update(&s, 0, .54f, 50).hold_angle);
    assert(start_reverse(&s, .55f, -20).drive_rpm == -1000);
    assert(update(&s, 0, .50f, 0).drive_rpm == -1000);
    /* Clearance outside the reverse band cannot count as an in-band sample. */
    assert(update(&s, 0, 0, 0).hold_angle);
    assert(update(&s, 0, 1.8f, 0).hold_angle);
    assert(update(&s, 0, 2.4f, 0).hold_angle);
    assert(start_reverse(&s, 1.0f, 10).drive_rpm == -500);
    assert(update(&s, 0, .49f, 0).hold_angle);
    for (int i = 0; i < 2; ++i) assert(update(&s, 0, 3, 0).hold_angle);
    assert(update(&s, 0, 3, 0).drive_rpm == 500);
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
        assert(!target.drive_rpm && !target.steering_mdeg && !state.level && !state.speed_stage);
        target = update(&state, 0, 2.1f, 9);
        assert(!target.drive_rpm && !target.steering_mdeg);
    }
}

int main(void)
{
    test_steering();
    test_distance();
    test_reverse_gears();
    test_reverse_steering();
    test_proximity();
    test_invalid();
    puts("PASS signed follow steering, reverse gears, clearance recovery and invalid input");
    return 0;
}
