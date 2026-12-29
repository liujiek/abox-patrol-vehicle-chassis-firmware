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
        for (int deg = 45; deg <= 85; ++deg) {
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
    /* Start and stop use the unrounded horizontal distance, including either edge. */
    const float below_start = nextafterf(2.00f, 0.0f);
    const float above_stop = nextafterf(1.85f, 2.00f);
    assert(update(&state, 0, below_start, 0).drive_rpm == 0);
    assert(update(&state, 0, 2.00f, 0).drive_rpm == 50);
    assert(update(&state, 0, below_start, 0).drive_rpm == 50);
    assert(update(&state, 0, above_stop, 0).drive_rpm == 50);
    assert(update(&state, 0, 1.85f, 0).drive_rpm == 0);
    assert(update(&state, 0, above_stop, 0).drive_rpm == 0);
    assert(update(&state, 0, below_start, 0).drive_rpm == 0);
    assert(update(&state, 1.2f, 1.6f, 37).drive_rpm == 50);
    assert(update(&state, 0, 2.10f, 0).drive_rpm == 50);
    assert(update(&state, 0, 2.149f, 0).drive_rpm == 50);
    assert(update(&state, 0, 2.15f, 0).drive_rpm == 100);
    assert(update(&state, 0, 2.20f, 0).drive_rpm == 100);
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
    static const int speeds[] = {0, -333, -667, -1000};
    /* Check all initial boundaries before any hysteresis, without rounding to dm. */
    for (int mm = 301; mm < 1500; ++mm) {
        PatrolFollowState s = {0};
        int gear = 1 + (1499 - mm) / 400;
        assert(start_reverse(&s, mm / 1000.0f, 0).drive_rpm == speeds[gear]);
        assert(s.speed_stage == -gear);
    }
    PatrolFollowState s = {0};
    assert(start_reverse(&s, 1.49f, 0).drive_rpm == -333);
    for (int i = 1; i <= 2; ++i) {
        const int boundary_mm = 1500 - i * 400;
        const int slow = speeds[i];
        assert(update(&s, 0, boundary_mm / 1000.0f, 0).drive_rpm == slow);
        for (int offset = -1; offset < 50; ++offset)
            assert(update(&s, 0, (boundary_mm + offset) / 1000.0f, 0).drive_rpm == speeds[i+1]);
        assert(update(&s, 0, (boundary_mm + 50) / 1000.0f, 0).drive_rpm == slow);
        assert(update(&s, 0, (boundary_mm - 1) / 1000.0f, 0).drive_rpm == speeds[i+1]);
    }
    /* No intermediate ramp on full-range changes, including a steering sign change. */
    assert(update(&s, 0, .49f, -50).drive_rpm == -1000);
    assert(s.speed_stage == -3 && s.level == -5);
    assert(update(&s, 0, 1.40f, 50).drive_rpm == -333);
    assert(s.speed_stage == -1 && s.level == 5);
    assert(update(&s, .24f, .32f, 0).drive_rpm == -1000);
    const PatrolFollowFix close = {0, .4f, 20};
    PatrolFollowTarget target;
    assert(PatrolFollow_Update(&s, &close, 2000, &target) && target.drive_rpm == -1000);
    assert(PatrolFollow_Update(&s, &close, 600, &target) && target.drive_rpm == -600);
    assert(!update(&s, 0, 1.50f, 0).drive_rpm);
    assert(!update(&s, 0, 1.90f, 0).drive_rpm);
    assert(update(&s, 0, 2.00f, 0).drive_rpm == 50);
    assert(update(&s, 0, 2.20f, 0).drive_rpm == 100);
    assert(!update(&s, 0, .75f, 0).drive_rpm);
    assert(!update(&s, 0, 1.50f, 0).drive_rpm);
    assert(start_reverse(&s, 1.25f, 0).drive_rpm == -333);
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
        PatrolFollowTarget t = update(&s, 0, 1.2f, side * 85);
        assert(t.steering_mdeg == side * 30000 && t.drive_rpm == -333);
        assert(!update(&s, 0, 1.2f, -side * 9).steering_mdeg);
        assert(update(&s, 0, 1.2f, side * 50).steering_mdeg == side * 30000);
        assert(!update(&s, 0, 3.0f, -side * 9).steering_mdeg);
    }
}

static void test_angle_stop(void)
{
    for (int side = -1; side <= 1; side += 2) {
        for (int reverse = 0; reverse <= 1; ++reverse) {
            PatrolFollowState s = {0};
            float d = reverse ? 1.2f : 3.0f;
            PatrolFollowTarget t = reverse ? start_reverse(&s, d, side * 85) :
                update(&s, 0, d, side * 85);
            assert(t.drive_rpm && !t.hold_angle && !t.request_stop);
            t = update(&s, 0, d, side * nextafterf(85.0f, 90.0f));
            assert(t.request_stop && !t.drive_rpm && t.hold_angle);
            assert(s.angle_stop == PATROL_FOLLOW_CENTERING && !s.speed_stage && !s.reverse_samples);
            for (int deg = 86; deg <= 90; ++deg) {
                t = update(&s, 0, d, side * deg);
                assert(!t.request_stop && !t.drive_rpm && t.hold_angle);
            }
            t = update(&s, 0, 3, 0);
            assert(!t.drive_rpm && !t.request_stop && t.hold_angle);
            s.angle_stop = PATROL_FOLLOW_CENTERED;
            t = update(&s, 0, d, -side * 89.99f);
            assert(!t.drive_rpm && !t.steering_mdeg && !t.request_stop);
            t = reverse ? start_reverse(&s, d, side * 85) : update(&s, 0, d, side * 85);
            assert(t.drive_rpm && s.angle_stop == PATROL_FOLLOW_TRACKING);
        }
    }
    PatrolFollowState s = {0};
    assert(update(&s, 0, 0.30f, 89).request_stop);
    s.angle_stop = PATROL_FOLLOW_CENTERED;
    assert(update(&s, 0, 3, 0).hold_angle);
    assert(update(&s, 0, 3, 0).hold_angle);
    assert(update(&s, 0, 3, 0).drive_rpm == 500);
}

static void test_proximity(void)
{
    PatrolFollowState s = {0};
    PatrolFollowTarget t = start_reverse(&s, .3001f, 50);
    assert(t.drive_rpm == -1000);
    t = update(&s, 0, .30f, -45);
    assert(t.hold_angle && !t.drive_rpm && t.request_stop);
    for (int i = 0; i < 4; ++i) {
        t = update(&s, 0, i & 1 ? .3001f : .29f, 50);
        assert(t.hold_angle && !t.request_stop && !t.drive_rpm);
    }
    assert(update(&s, 0, .35f, 50).hold_angle);
    assert(update(&s, 0, .70f, 50).hold_angle);
    assert(update(&s, 0, .3499f, 50).hold_angle);
    assert(update(&s, 0, .35f, 50).hold_angle);
    assert(!PatrolFollow_Update(&s, NULL, 2000, &t));
    assert(update(&s, 0, .34f, 50).hold_angle);
    assert(start_reverse(&s, .35f, -20).drive_rpm == -1000);
    assert(update(&s, 0, .31f, 0).drive_rpm == -1000);
    /* Clearance outside the reverse band cannot count as an in-band sample. */
    assert(update(&s, 0, 0, 0).hold_angle);
    assert(update(&s, 0, 1.8f, 0).hold_angle);
    assert(update(&s, 0, 2.4f, 0).hold_angle);
    assert(start_reverse(&s, 1.0f, 10).drive_rpm == -667);
    assert(update(&s, 0, .29f, 0).hold_angle);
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
        target = update(&state, 0, 1.9f, 9);
        assert(!target.drive_rpm && !target.steering_mdeg);
    }
}

int main(void)
{
    test_steering();
    test_distance();
    test_reverse_gears();
    test_reverse_steering();
    test_angle_stop();
    test_proximity();
    test_invalid();
    puts("PASS signed follow steering, reverse gears, clearance recovery and invalid input");
    return 0;
}
