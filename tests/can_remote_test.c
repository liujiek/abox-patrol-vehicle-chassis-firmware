#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "patrol_can_remote.h"
#include "patrol_phy_remote.h"
#include "patrol_runtime.h"
#include "remote_service.h"
#include "center_calibration.h"
#include "patrol_config.h"
#include "vehicle_power_output.h"
#include "time_base.h"
#include "chassis_cloud_protocol.h"
#include "abox_mqtt_v4.h"
#include "abox_mqtt_digest.h"
#include "fixed_point.h"

/* These dependencies must never be consulted by the offline CAN path. */
#define UNUSED __attribute__((unused))
ABoxClockSnapshot TimeBase_GetSnapshot(void)
{ assert(!"CAN2 must not require network time"); ABoxClockSnapshot s={0}; return s; }
uint8_t TimeBase_FormatUtcMs(char* p UNUSED,uint16_t n UNUSED)
{ assert(!"CAN2 must not format MQTT responses"); return 0; }
ChassisCloudStatus ChassisCloud_Parse(const char* p UNUSED,uint16_t n UNUSED,ChassisCloudCommand* c UNUSED)
{ assert(!"CAN2 must not parse MQTT"); return CHASSIS_CLOUD_INVALID; }
uint8_t ChassisCloud_RequestDigest(const ChassisCloudCommand* c UNUSED,uint8_t d[32] UNUSED)
{ assert(!"CAN2 must not hash MQTT requests"); return 0; }
int ABoxMqttDigest_NullRequest(const char* c UNUSED,int h UNUSED,uint64_t e UNUSED,uint8_t d[32] UNUSED)
{ assert(!"CAN2 must not hash MQTT requests"); return 0; }
uint16_t ABoxMqttV4_CheckExpiry(const ABoxClockSnapshot* c UNUSED,uint64_t e UNUSED)
{ assert(!"CAN2 must not require UTC expiry"); return 0; }
uint64_t ABoxMqttV4_IdempotencyProtectUntil(uint64_t e UNUSED)
{ assert(!"CAN2 must not require network replay cache"); return 0; }

static uint32_t now;
#if PATROL_T12_FOLLOW_ENABLED
static uint8_t follow_stop_pending;
static unsigned follow_stop_requests;
#endif
static uint8_t center_active, ota, reset_allowed, bus_off_active;
uint8_t OtaService_IsBusy(void) { return ota; }
uint8_t PatrolRuntimePort_CanBusOffActive(void) { return bus_off_active; }
static uint8_t maintenance_busy;
uint8_t PatrolRuntime_MaintenanceReady(void) { return !maintenance_busy; }
static uint8_t cal_phase, cal_reason;
static int32_t cal_driver_raw=-1464, cal_saved_center=-1464, cal_jog_offset;
static char cal_session[40];
static PatrolRemoteConfigV5_t config;
uint32_t HAL_GetTick(void) { return now; }
const PatrolRemoteConfigV5_t* PatrolConfig_Get(void) { return &config; }
uint8_t PatrolConfig_CalibrationCompatible(void) { return 1; }
uint8_t CenterCalibration_IsActive(void) { return center_active; }
const char* CenterCalibration_SessionId(void) { return cal_session; }
uint8_t CenterCalibration_Start(void)
{
    if (center_active) return 0U;
    center_active=1U; cal_phase=9U; cal_reason=0U;
    strcpy(cal_session,"can2-local-test");
    return 1U;
}
uint8_t CenterCalibration_GetStatus(CenterCalibrationStatus* status)
{
    if (!status) return 0U;
    memset(status,0,sizeof(*status));
    status->phase=cal_phase; status->reason=cal_reason; status->active=center_active;
    status->calibrated=config.calibrated; status->driver_raw=cal_driver_raw;
    status->encoder_raw=0U; status->jog_offset_mdeg=cal_jog_offset;
    status->saved_center_count=cal_saved_center;
    return 1U;
}
uint8_t CenterCalibration_KeepAlive(const char* id)
{ return center_active && id && !strcmp(id,cal_session); }
uint8_t CenterCalibration_Jog(const char* id, int16_t delta)
{
    if (!center_active || !id || strcmp(id,cal_session)) return 0U;
    cal_phase=1U; cal_jog_offset+=delta; return 1U;
}
uint8_t CenterCalibration_Commit(const char* id)
{
    if (!center_active || !id || strcmp(id,cal_session)) return 0U;
    cal_phase=4U; return 1U;
}
uint8_t CenterCalibration_Cancel(const char* id)
{
    if (!center_active || !id || strcmp(id,cal_session)) return 0U;
    center_active=0U; cal_phase=0U; return 1U;
}
uint8_t PatrolRuntimePort_OtaBusy(void) { return ota; }
/* This protocol-only fixture compiles no motor transport. */
static uint8_t defer_fault_stop;
uint8_t PatrolRuntime_RequestFaultStop(void) { return defer_fault_stop; }
uint8_t PatrolRuntime_ResetFault(void)
{
    if (VehiclePowerOutput_IsOn() || ota || !reset_allowed) return 0;
    RemoteService_Init(); return 1;
}
static uint8_t write_power(uint8_t on) { (void)on; return 1; }
static void healthy(void)
{
    ChassisFeedback f={0};
    f.calibrated=f.steering_online=f.drive_online=f.power_ready=1;
    f.encoder_range_valid=f.encoder_profile_ready=1; f.feedback_ms=now;
    RemoteService_UpdateFeedback(&f);
}
static void init(void)
{
    now=1000; center_active=ota=maintenance_busy=defer_fault_stop=bus_off_active=0; reset_allowed=1;
#if PATROL_T12_FOLLOW_ENABLED
    follow_stop_pending=0; follow_stop_requests=0;
#endif
    memset(&config,0,sizeof(config)); config.calibrated=1;
    VehiclePowerOutput_Init(write_power); assert(VehiclePowerOutput_Set(1));
    RemoteService_SetDriveBrake(0);
    RemoteService_Init(); PatrolCanRemote_Init(); healthy();
    PatrolPhyRemote_Init();
}
static uint8_t command(uint8_t op,uint16_t seq,int16_t rpm,int16_t angle,uint32_t received)
{
    PatrolCanFrame f={PATROL_CAN_REMOTE_COMMAND,8,{1,0,0,0,0,0,0,0}},r[3];
    f.data[1]=op; f.data[2]=(uint8_t)seq; f.data[3]=(uint8_t)(seq>>8);
    f.data[4]=(uint8_t)rpm; f.data[5]=(uint8_t)((uint16_t)rpm>>8);
    f.data[6]=(uint8_t)angle; f.data[7]=(uint8_t)((uint16_t)angle>>8);
    PatrolCanRemote_OnFrame(&f,received,now);
    assert(PatrolCanRemote_TakeReply(r,now));
    assert(r[0].id==0x521 && r[1].id==0x522 && r[2].id==0x523);
    assert(r[0].data[2]==(uint8_t)seq && r[0].data[3]==(uint8_t)(seq>>8));
    assert(r[1].data[0]==(uint8_t)seq && r[2].data[0]==(uint8_t)seq);
    return r[0].data[1];
}
static uint8_t send(uint8_t op,uint16_t seq,int16_t rpm,int16_t angle)
{ return command(op,seq,rpm,angle,now); }

typedef struct {
    uint8_t result, phase, reason, flags;
    uint16_t token, encoder;
    int32_t driver, saved;
} CalibrationReply;

static CalibrationReply calibration_command(uint8_t op,uint16_t seq,uint16_t token,
                                            int16_t argument,uint32_t received)
{
    PatrolCanFrame f={PATROL_CAN_CAL_COMMAND,8,
        {PATROL_CAN_CAL_VERSION,0,0,0,0,0,0,0}},r[3];
    f.data[1]=op;
    f.data[2]=(uint8_t)seq; f.data[3]=(uint8_t)(seq>>8);
    f.data[4]=(uint8_t)token; f.data[5]=(uint8_t)(token>>8);
    f.data[6]=(uint8_t)argument; f.data[7]=(uint8_t)((uint16_t)argument>>8);
    PatrolCanRemote_OnFrame(&f,received,now);
    assert(PatrolCanRemote_TakeReply(r,now));
    assert(r[0].id==0x531 && r[1].id==0x532 && r[2].id==0x533);
    assert(r[0].data[2]==(uint8_t)seq && r[0].data[3]==(uint8_t)(seq>>8));
    assert(r[1].data[0]==(uint8_t)seq && r[2].data[0]==(uint8_t)seq);
    return (CalibrationReply){
        .result=r[0].data[1],.phase=r[0].data[4],.reason=r[0].data[5],
        .flags=r[2].data[6],
        .token=(uint16_t)(r[0].data[6] | (uint16_t)r[0].data[7]<<8),
        .encoder=(uint16_t)(r[1].data[6] | (uint16_t)r[1].data[7]<<8),
        .driver=(int32_t)((uint32_t)r[1].data[2] | (uint32_t)r[1].data[3]<<8 |
                          (uint32_t)r[1].data[4]<<16 | (uint32_t)r[1].data[5]<<24),
        .saved=(int32_t)((uint32_t)r[2].data[2] | (uint32_t)r[2].data[3]<<8 |
                         (uint32_t)r[2].data[4]<<16 | (uint32_t)r[2].data[5]<<24)
    };
}
static const ChassisControl* state(void) { return RemoteService_State(); }

static void switches(uint8_t a, uint8_t b)
{
    PatrolCanFrame f={PATROL_PHY_REMOTE_SWITCH_ID,8,{0}};
    f.data[2]=a; f.data[3]=b;
    assert(PatrolPhyRemote_OnFrame(&f,now,now));
}
static void joystick(int16_t throttle, int16_t steer)
{
    PatrolCanFrame f={PATROL_PHY_REMOTE_JOYSTICK_ID,8,{0}};
    f.data[0]=(uint8_t)steer; f.data[1]=(uint8_t)((uint16_t)steer>>8);
    f.data[4]=(uint8_t)throttle; f.data[5]=(uint8_t)((uint16_t)throttle>>8);
    assert(PatrolPhyRemote_OnFrame(&f,now,now));
}
#if PATROL_T12_FOLLOW_ENABLED
void test_a02_t12_bridge(uint32_t start);
static const PatrolFollowFix far_left = {0.0f, 5.0f, 20.0f};
static const PatrolFollowFix near_left = {0.0f, 1.10f, 20.0f};
static const PatrolFollowFix extreme = {0,0.30f,-40};
static unsigned held_targets;
void PatrolRuntime_RequestFollowStop(uint32_t now_ms)
{
    assert(now_ms==now);
    assert(!state()->target_rpm && !state()->requested_rpm && !state()->reversal_pending);
    ++follow_stop_requests;
    follow_stop_pending=1;
}
uint8_t PatrolRuntime_FollowStopPending(void) { return follow_stop_pending; }
uint8_t PatrolRuntime_BeginFollowCenter(uint32_t now_ms)
{
    assert(!follow_stop_pending && PatrolPhyRemote_FollowCenterRequested(now_ms));
    assert(!state()->target_rpm && !state()->requested_rpm);
    return 1U;
}

void PatrolRuntime_HoldRemoteTargets(void)
{
    assert(state()->enable_request && !state()->target_rpm && !state()->requested_rpm);
    ++held_targets;
}

static void fresh_follow(void)
{
    ++now;
    PatrolPhyRemote_OnFollowFix(&far_left,now,now);
    joystick(-450,450); /* Both physical stick axes oppose the follow target. */
    assert(state()->session_active && state()->enable_request && !state()->drive_brake);
    assert(state()->target_rpm==2000 && state()->target_steering_mdeg==-12000);
}

/* A fix can cancel motion immediately, but only the stick stream can submit motion. */
static void confirm_reverse(const PatrolFollowFix* fix)
{
    for (unsigned i=0; i<3; ++i) {
        uint32_t deadline=state()->lease_deadline_ms;
        now+=10; PatrolPhyRemote_OnFollowFix(fix,now,now);
        assert(!state()->requested_rpm && !state()->target_rpm && !state()->reversal_pending);
        assert(state()->lease_deadline_ms==deadline);
        joystick(450,-450);
        if (i<2) assert(!state()->requested_rpm && !state()->target_rpm);
    }
    assert(state()->session_active && state()->enable_request && state()->requested_rpm<0);
}

static void reverse_follow_cases(void)
{
    init(); switches(2,2);
    ++now; PatrolPhyRemote_OnFollowFix(&near_left,now,now);
    const uint32_t first=now;
    for (unsigned i=0; i<3; ++i) {
        ++now; PatrolPhyRemote_OnFollowFix(&near_left,first,now); joystick(450,450);
        assert(!state()->requested_rpm);
    }
    ++now; PatrolPhyRemote_OnFollowFix(&near_left,now,now); joystick(450,450);
    assert(!state()->requested_rpm);
    ++now; PatrolPhyRemote_OnFollowFix(NULL,now,now);
    ++now; PatrolPhyRemote_OnFollowFix(&near_left,first,now); joystick(450,450);
    confirm_reverse(&near_left);
    assert(state()->target_rpm==-333 && state()->target_steering_mdeg==12000);

    const PatrolFollowFix near_right={0,0.85f,-30};
    ++now; PatrolPhyRemote_OnFollowFix(&near_right,now,now); joystick(450,450);
    assert(state()->target_rpm==-667 && state()->target_steering_mdeg==-18000);
    now+=100; PatrolPhyRemote_Tick(now,1);
    assert(state()->enable_request && !state()->target_rpm && !state()->requested_rpm);
    confirm_reverse(&near_left);
    const PatrolFollowFix stop={0,1.50f,20};
    ++now; PatrolPhyRemote_OnFollowFix(&stop,now,now);
    assert(!state()->target_rpm && !state()->requested_rpm);
    const PatrolFollowFix slow={0,1.49f,20};
    confirm_reverse(&slow);
    assert(state()->target_rpm==-333);
    ++now; switches(2,0); joystick(-450,450);
    assert(!state()->target_rpm && !state()->requested_rpm);
    ++now; joystick(0,0);
    ++now; joystick(-225,0); assert(state()->target_rpm==-1000);
    ++now; switches(2,2); confirm_reverse(&near_left);
    ++now; switches(0,2); joystick(450,450);
    assert(!state()->enable_request && !state()->session_active && !state()->requested_rpm);

    /* Three fixes qualify the request only. Reversing still needs three stopped wheel pairs. */
    init(); switches(2,2); fresh_follow();
    ChassisFeedback feedback=state()->feedback;
    feedback.steering_actual_mdeg=-5600;
    RemoteService_UpdateFeedback(&feedback);
    confirm_reverse(&near_left);
    assert(state()->reversal_pending && !state()->target_rpm && state()->requested_rpm==-333);
    for (unsigned i=0; i<3; ++i) {
        now+=10; feedback.feedback_ms=now; RemoteService_UpdateFeedback(&feedback);
        joystick(450,-450); RemoteService_SafetyTick(now);
        assert(state()->target_rpm==(i==2 ? -333 : 0));
        assert(state()->target_steering_mdeg==-5600);
    }
    ++now; joystick(450,-450);
    assert(state()->target_steering_mdeg==12000 && state()->target_rpm==-333);
    const uint32_t deadline=state()->lease_deadline_ms;
    ++now; PatrolPhyRemote_OnFollowFix(&far_left,now,now);
    assert(!state()->target_rpm && !state()->requested_rpm && state()->lease_deadline_ms==deadline);
    joystick(0,0);
    assert(state()->reversal_pending && !state()->target_rpm && state()->requested_rpm==2000);
    assert(state()->target_steering_mdeg==-5600);
    ++now; PatrolPhyRemote_OnFollowFix(&near_left,now,now);
    assert(!state()->reversal_pending && !state()->requested_rpm);
}

static void reverse_speed_cases(void)
{
    /* The first valid heartbeat applies each step, including jumps across multiple gears. */
    const PatrolFollowFix slow={0,1.49f,20};
    static const struct { float distance; int rpm; } samples[] = {
        {1.10f,-333}, {1.09f,-667}, {0.70f,-667}, {0.69f,-1000},
        {0.70f,-1000}, {0.74f,-1000}, {0.75f,-667},
        {1.10f,-667}, {1.14f,-667}, {1.15f,-333},
        {0.31f,-1000}, {1.49f,-333}, {1.50f,0}
    };
    init(); switches(2,2); confirm_reverse(&slow);
    assert(state()->target_rpm==-333);
    for (unsigned i=0; i<sizeof(samples)/sizeof(samples[0]); ++i) {
        const PatrolFollowFix fix={0,samples[i].distance,20};
        now+=10; PatrolPhyRemote_OnFollowFix(&fix,now,now); joystick(450,-450);
        assert(state()->target_rpm==samples[i].rpm && state()->requested_rpm==samples[i].rpm);
    }
}

static void reverse_proximity_cases(void)
{
    const PatrolFollowFix guarded={0,0.34f,40}, clear={0,0.35f,20};
    /* A timeout or explicit loss must not erase the 5 cm clearance requirement. */
    for (unsigned timeout=0; timeout<=1; ++timeout) {
        init(); switches(2,2); confirm_reverse(&near_left);
        ChassisFeedback feedback=state()->feedback;
        feedback.steering_actual_mdeg=5600;
        RemoteService_UpdateFeedback(&feedback);
        uint32_t deadline=state()->lease_deadline_ms;
        unsigned held=held_targets;
        ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
        assert(follow_stop_pending && follow_stop_requests==1);
        assert(held_targets>held && state()->lease_deadline_ms==deadline);
        assert(!state()->target_rpm && !state()->requested_rpm && state()->target_steering_mdeg==5600);
        ++now; joystick(450,450);
        assert(state()->target_steering_mdeg==5600 && !state()->target_rpm);
        ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
        assert(follow_stop_requests==1 && !state()->requested_rpm);
        if (timeout) {
            now+=100; PatrolPhyRemote_Tick(now,1);
        } else {
            ++now; PatrolPhyRemote_OnFollowFix(NULL,now,now);
        }
        follow_stop_pending=0;
        ++now; PatrolPhyRemote_Tick(now,1);
        for (unsigned i=0; i<3; ++i) {
            ++now; PatrolPhyRemote_OnFollowFix(&guarded,now,now); joystick(450,450);
            assert(!state()->requested_rpm && state()->target_steering_mdeg==5600);
        }
        confirm_reverse(&clear);
        assert(state()->target_rpm==-1000 && !state()->fault_latched && !state()->fault_pending);
        assert(follow_stop_requests==1);
        ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
        assert(follow_stop_requests==2 && follow_stop_pending && !state()->target_rpm);
    }

    /* Extreme proximity cancels even an already pending forward-to-reverse transition. */
    init(); switches(2,2); fresh_follow(); confirm_reverse(&near_left);
    assert(state()->reversal_pending);
    ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
    assert(follow_stop_pending && !state()->requested_rpm && !state()->reversal_pending);
    for (unsigned i=0; i<3; ++i) {
        now+=10; healthy(); RemoteService_SafetyTick(now);
        assert(!state()->target_rpm && state()->enable_request && !state()->fault_latched);
    }
}

static void follow_stop_handover(void)
{
    /* A pending stop must discard fixes up to and including its observed completion. */
    enum { TICK_FIRST, FIX_FIRST, STICK_FIRST };
    for (int first=TICK_FIRST; first<=STICK_FIRST; ++first) {
        init(); switches(2,2); fresh_follow();
        ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
        assert(follow_stop_pending && !state()->target_rpm);
        if (first==STICK_FIRST) {
            ++now; switches(2,0);
            ++now; switches(2,2);
        }
        for (unsigned i=0; i<3; ++i) {
            now+=10; PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(450,450);
            assert(!state()->requested_rpm && !state()->target_rpm);
        }
        follow_stop_pending=0;
        const uint32_t done=++now;
        if (first==TICK_FIRST) PatrolPhyRemote_Tick(now,1);
        if (first==FIX_FIRST) PatrolPhyRemote_OnFollowFix(&far_left,now,now);
        if (first==STICK_FIRST) joystick(450,450);
        ++now; PatrolPhyRemote_OnFollowFix(&far_left,done-1,now);
        ++now; PatrolPhyRemote_OnFollowFix(&far_left,done,now);
        joystick(450,450);
        assert(!state()->requested_rpm && !state()->target_rpm);
        for (unsigned i=1; i<=3; ++i) {
            now+=10; PatrolPhyRemote_OnFollowFix(&far_left,now,now);
            assert(!state()->requested_rpm);
            joystick(450,450);
            assert(state()->target_rpm==(i==3 ? 2000 : 0));
        }
    }

    /* B low cannot grant a manual target or pre-qualify neutral before the stop completes. */
    init(); switches(2,2); confirm_reverse(&near_left);
    ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
    ++now; switches(2,0);
    ++now; joystick(0,0);
    ++now; joystick(-225,180);
    assert(follow_stop_pending && !state()->target_rpm && !state()->requested_rpm);
    follow_stop_pending=0;
    ++now; PatrolPhyRemote_Tick(now,1);
    PatrolCanFrame neutral={PATROL_PHY_REMOTE_JOYSTICK_ID,8,{0}};
    assert(PatrolPhyRemote_OnFrame(&neutral,now-1,now));
    joystick(0,0); /* Same millisecond as the first observation of stopped wheels. */
    ++now; joystick(-225,180);
    assert(!state()->requested_rpm);
    ++now; joystick(0,0);
    ++now; joystick(-225,180);
    assert(state()->target_rpm==-1000 && state()->target_steering_mdeg==10000);

    /* Actual manual motion invalidates the original wheel stop. Restart its confirmation once. */
    const PatrolFollowFix guarded={0,0.34f,40};
    ++now; joystick(0,0); /* A zero target alone cannot prove that both wheels have stopped. */
    ++now; switches(2,2);
    ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
    assert(follow_stop_requests==2 && follow_stop_pending);
    for (unsigned i=0; i<3; ++i) {
        ++now; PatrolPhyRemote_OnFollowFix(&near_left,now,now); joystick(-225,180);
        assert(!state()->requested_rpm);
    }
    follow_stop_pending=0;
    ++now; PatrolPhyRemote_Tick(now,1);

    /* A neutral-only round trip preserves the stop and the 35 cm clearance requirement. */
    ++now; switches(2,0);
    ++now; joystick(0,0);
    ++now; joystick(0,0);
    ++now; switches(2,2);
    ++now; PatrolPhyRemote_OnFollowFix(&extreme,now,now);
    assert(follow_stop_requests==2 && !follow_stop_pending);
    for (unsigned i=0; i<3; ++i) {
        ++now; PatrolPhyRemote_OnFollowFix(&guarded,now,now); joystick(-225,180);
        assert(!state()->requested_rpm);
    }
    confirm_reverse(&near_left);
    assert(state()->target_rpm==-333 && follow_stop_requests==2);
}

static void follow_reversal_timeout(void)
{
    init(); switches(2,2); fresh_follow(); confirm_reverse(&near_left);
    const uint32_t start=now;
    ChassisFeedback f=state()->feedback;
    f.left_actual_rpm=21; f.right_actual_rpm=-20;
    /* Repeated fresh requests may renew the radio lease, never the six-second stop timer. */
    for (unsigned dt=40; dt<=6000; dt+=40) {
        now=start+dt; f.feedback_ms=now; RemoteService_UpdateFeedback(&f);
        switches(2,2); PatrolPhyRemote_OnFollowFix(&near_left,now,now); joystick(0,0);
        assert(state()->reversal_pending && state()->reversal_started_ms==start);
        RemoteService_SafetyTick(now);
        assert(!state()->target_rpm);
        if (dt<6000) assert(state()->enable_request && !state()->fault_latched);
    }
    assert(!state()->enable_request && state()->fault_latched);
    assert(state()->stop_reason==CHASSIS_STOP_DIRECTION_TIMEOUT);
}

static void invalid_b_cases(void)
{
    for (unsigned b=1; b<=255; ++b) {
        if (b==2) continue;
        init(); switches(2,2); fresh_follow();
        uint32_t deadline=state()->lease_deadline_ms;
        ChassisFeedback feedback=state()->feedback;
        feedback.steering_actual_mdeg=-5600;
        RemoteService_UpdateFeedback(&feedback);
        unsigned held=held_targets;
        ++now; switches(2,(uint8_t)b);
        assert(held_targets==held+1);
        assert(state()->lease_deadline_ms==deadline && !state()->requested_rpm);
        assert(!state()->target_rpm && state()->target_steering_mdeg==-5600);
        ++now; joystick(0,0);
        ++now; PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(225,180);
        assert(!state()->target_rpm && state()->target_steering_mdeg==-5600);
        ++now; switches(2,0);
        ++now; joystick(225,180); assert(!state()->target_rpm);
        ++now; joystick(0,0);
        ++now; joystick(225,180); assert(state()->target_rpm==1000);
        ++now; switches(2,(uint8_t)b); assert(!state()->target_rpm);
        ++now; switches(2,2);
        PatrolPhyRemote_OnFollowFix(&far_left,now-1,now); joystick(450,450);
        assert(!state()->target_rpm);
        fresh_follow();
        ++now; switches(0,(uint8_t)b);
        assert(!state()->enable_request && !state()->session_active && !state()->target_rpm);
    }
}

static void follow_stop_without_joystick(void)
{
    /* Entering the stop zone cancels motion without granting a new turn or lease. */
    const PatrolFollowFix close={0,1.8f,-30};
    init(); switches(2,2); fresh_follow();
    uint32_t deadline=state()->lease_deadline_ms;
    unsigned held=held_targets;
    now+=20; PatrolPhyRemote_OnFollowFix(&close,now,now);
    assert(held_targets==held);
    assert(!state()->target_rpm && !state()->requested_rpm);
    assert(state()->target_steering_mdeg==-12000 && state()->lease_deadline_ms==deadline);
    ++now; joystick(-450,450);
    assert(!state()->target_rpm && state()->target_steering_mdeg==18000);
    ++now; PatrolPhyRemote_OnFollowFix(&far_left,now,now);
    assert(!state()->target_rpm && state()->target_steering_mdeg==18000);

    /* The acquisition time, expiration and remaining lease all cross the 32-bit clock wrap. */
    init(); now=UINT32_MAX-30U; healthy(); switches(2,2); fresh_follow();
    deadline=state()->lease_deadline_ms;
    now+=99U; PatrolPhyRemote_Tick(now,1); assert(state()->target_rpm==2000);
    ++now; PatrolPhyRemote_Tick(now,1);
    assert(!state()->target_rpm && state()->enable_request && state()->lease_deadline_ms==deadline);
    fresh_follow();

    /* A pending reverse-to-forward cannot restart after a near, invalid or expired fix. */
    for (unsigned loss=0; loss<3; ++loss) {
        init(); switches(2,0); joystick(-225,0);
        ++now; switches(2,2);
        ++now; PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(0,0);
        assert(state()->reversal_pending && state()->requested_rpm==2000);
        deadline=state()->lease_deadline_ms;
        if (loss==2) {
            now+=100; PatrolPhyRemote_Tick(now,1);
        } else {
            now+=20; PatrolPhyRemote_OnFollowFix(loss ? NULL : &close,now,now);
        }
        assert(!state()->reversal_pending && !state()->requested_rpm);
        assert(state()->enable_request && state()->lease_deadline_ms==deadline);
        for (unsigned i=0; i<3; ++i) {
            now+=10; healthy(); RemoteService_SafetyTick(now);
            assert(!state()->target_rpm);
        }
        ++now; PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(0,0);
        assert(state()->reversal_pending && !state()->target_rpm);
    }
}

static void follow_collision_cases(uint8_t contact, const PatrolFollowFix* fix)
{
    init(); switches(2,2);
    if (contact==CHASSIS_COLLISION_FRONT) fresh_follow();
    else confirm_reverse(fix);
    assert(state()->target_rpm);
    RemoteService_CollisionInputs(contact,1,now);
    RemoteService_CollisionBrakeProcessed(1);
    for (unsigned n=0; n<55; ++n) {
        now+=40; healthy(); switches(2,2);
        PatrolPhyRemote_OnFollowFix(fix,now,now);
        joystick(225,180); RemoteService_SafetyTick(now); PatrolPhyRemote_Tick(now,1);
        assert(ChassisControl_CollisionBlocked(state()) && !state()->target_rpm);
    }
    for (unsigned n=0; n<27; ++n) {
        now+=40; healthy(); switches(2,2); joystick(0,0);
        RemoteService_SafetyTick(now); PatrolPhyRemote_Tick(now,1);
        assert(!state()->target_rpm);
    }
    assert(!ChassisControl_CollisionBlocked(state()));
    for (unsigned n=0; n<3; ++n) {
        ++now; PatrolPhyRemote_OnFollowFix(fix,now,now); joystick(0,0);
        assert(!state()->requested_rpm && !state()->target_rpm); /* Contact still pressed. */
    }
    RemoteService_CollisionInputs(0,1,now);
    ++now; joystick(0,0);
    assert(!state()->requested_rpm && !state()->target_rpm); /* Never reuse fixes from impact. */
    if (contact==CHASSIS_COLLISION_FRONT) fresh_follow();
    else confirm_reverse(fix);
    assert(state()->target_rpm);
}

/* Fresh fixes cannot substitute for either T12 stream or extend the lease. */
static void follow_lease_cases(const PatrolFollowFix* fix, int expected_rpm)
{
    enum { LOST_STICK, LOST_SWITCH, SWITCH_BEFORE_TICK };
    for (int loss=LOST_STICK; loss<=SWITCH_BEFORE_TICK; ++loss) {
        const int missing_stick=loss==LOST_STICK;
        init(); switches(2,2);
        uint32_t switch_deadline=now+300U;
        if (expected_rpm<0) confirm_reverse(fix);
        else fresh_follow();
        uint32_t deadline=state()->lease_deadline_ms;
        for (unsigned n=0; n<5; ++n) {
            now+=50; healthy();
            if (missing_stick) switches(2,2);
            PatrolPhyRemote_OnFollowFix(fix,now,now);
            if (!missing_stick) joystick(0,0);
            PatrolPhyRemote_Tick(now,1);
            assert(state()->target_rpm==expected_rpm);
            assert(state()->lease_deadline_ms==(missing_stick ? deadline : now+300U));
        }
        now=missing_stick ? deadline : switch_deadline;
        healthy();
        if (loss==SWITCH_BEFORE_TICK) switches(2,2); /* A late ON cannot hide the expired stream. */
        else PatrolPhyRemote_Tick(now,1);
        assert(!state()->enable_request && !state()->session_active && !state()->target_rpm);
        ++now; switches(2,2); PatrolPhyRemote_OnFollowFix(fix,now,now); joystick(0,0);
        assert(!state()->session_active && !state()->enable_request);
    }
}

static void follow_angle_cases(void)
{
    const PatrolFollowFix outside = {0, 3, -86};
    init(); switches(2,2); fresh_follow();
    confirm_reverse(&near_left);
    assert(state()->reversal_pending);
    const uint32_t deadline=state()->lease_deadline_ms;
    ++now; PatrolPhyRemote_OnFollowFix(&outside,now,now);
    assert(!state()->reversal_pending && !state()->requested_rpm && !state()->target_rpm);
    assert(follow_stop_requests==1 && state()->lease_deadline_ms==deadline);
    for (unsigned i=0; i<5; ++i) {
        now+=10; PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(450,450);
        assert(!state()->target_rpm && !PatrolPhyRemote_FollowCenterRequested(now));
    }
    follow_stop_pending=0;
    ++now; joystick(450,450);
    assert(PatrolPhyRemote_FollowCenterRequested(now) && !state()->target_steering_mdeg);
    ++now; PatrolPhyRemote_FollowCentered(now);
    PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(450,450);
    assert(!state()->target_rpm);
    ++now; PatrolPhyRemote_OnFollowFix(&outside,now,now); joystick(450,450);
    assert(follow_stop_requests==1 && !state()->target_rpm && !state()->target_steering_mdeg);
    fresh_follow();
    ++now; switches(2,0);
    ++now; joystick(0,0);
    ++now; PatrolPhyRemote_OnFollowFix(&outside,now,now); joystick(225,180);
    assert(state()->target_rpm==1000 && state()->target_steering_mdeg==10000);
    assert(follow_stop_requests==1);
}

static void physical_follow_cases(void)
{
    follow_angle_cases();
    invalid_b_cases();
    follow_stop_without_joystick();
    reverse_follow_cases();
    reverse_speed_cases();
    reverse_proximity_cases();
    follow_stop_handover();
    follow_reversal_timeout();
    /* A+B together, or B first. B alone must never turn on power. */
    for (unsigned b_first=0; b_first<=1; ++b_first) {
        init();
        if (b_first) {
            VehiclePowerOutput_Set(0); switches(0,2);
            PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(450,450);
            assert(!VehiclePowerOutput_IsOn() && !state()->session_active && !state()->enable_request);
        }
        ++now; switches(2,2); healthy(); fresh_follow();
        ++now; switches(2,2);
        assert(state()->target_rpm==2000); /* Cyclic B is a level, not a toggle. */
        ++now; switches(0,2);
        PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(450,450);
        assert(!state()->enable_request && !state()->session_active && !state()->target_rpm);
        assert(state()->auto_center_inhibited && VehiclePowerOutput_IsOn());
    }

    /* Discard pre-switch fixes and require a fresh two-axis neutral after B goes low. */
    init(); switches(2,0); joystick(225,180);
    assert(state()->target_rpm==1000 && state()->target_steering_mdeg==10000);
    ++now; switches(2,2);
    assert(!state()->target_rpm && !state()->requested_rpm);
    PatrolPhyRemote_OnFollowFix(&far_left,now-1,now); joystick(450,450);
    assert(!state()->target_rpm);
    fresh_follow();
    ++now; switches(2,0);
    assert(!state()->target_rpm && !state()->requested_rpm);
    PatrolCanFrame neutral={PATROL_PHY_REMOTE_JOYSTICK_ID,8,{0}};
    assert(PatrolPhyRemote_OnFrame(&neutral,now-1,now));
    ++now; joystick(11,0); assert(!state()->target_rpm);
    ++now; joystick(0,-11);
    ++now; joystick(225,180); assert(!state()->target_rpm && !state()->target_steering_mdeg);
    ++now; joystick(10,-10); assert(!state()->target_rpm);
    ++now; joystick(225,180);
    assert(state()->target_rpm==1000 && state()->target_steering_mdeg==10000);

    /* A forward follow request cannot bypass the previous manual reverse direction. */
    init(); switches(2,0); joystick(-225,0);
    ++now; switches(2,2);
    const PatrolFollowFix right={0.0f,3.0f,-10.0f};
    ++now; PatrolPhyRemote_OnFollowFix(&right,now,now); joystick(0,0);
    assert(state()->reversal_pending && !state()->target_rpm && state()->requested_rpm==1000);
    for (unsigned i=1; i<=3; ++i) {
        now+=10; healthy(); RemoteService_SafetyTick(now);
        assert(state()->target_rpm==(i==3 ? 1000 : 0));
        assert(!state()->target_steering_mdeg);
    }
    ++now; joystick(0,0);
    assert(state()->target_steering_mdeg==6000);

    /* A lost or explicitly invalidated fix holds zero, even with a deflected stick. */
    init(); switches(2,2);
    now+=10; PatrolPhyRemote_OnFollowFix(NULL,now,now);
    ++now; PatrolPhyRemote_OnFollowFix(&far_left,now-5,now); joystick(450,450);
    assert(!state()->target_rpm); /* Queued before the first invalidation. */
    fresh_follow();
    uint32_t fix_ms=now;
    now+=99; PatrolPhyRemote_Tick(now,1); assert(state()->target_rpm==2000);
    ++now; PatrolPhyRemote_Tick(now,1);
    assert(state()->enable_request && !state()->target_rpm && !state()->requested_rpm);
    PatrolPhyRemote_OnFollowFix(&far_left,fix_ms,now); joystick(450,450);
    assert(!state()->target_rpm);
    fresh_follow(); fix_ms=now;
    ++now; PatrolPhyRemote_OnFollowFix(NULL,now,now);
    assert(!state()->target_rpm && !state()->requested_rpm);
    ++now; PatrolPhyRemote_OnFollowFix(&far_left,fix_ms,now); joystick(450,450);
    assert(!state()->target_rpm);
    fresh_follow();

    /* A fix received across a gap must start a new distance/steering decision. */
    init(); switches(2,2); fresh_follow();
    const PatrolFollowFix near={0,2.1f,9};
    now+=100; PatrolPhyRemote_OnFollowFix(&near,now,now); joystick(225,180);
    assert(!state()->target_rpm && !state()->target_steering_mdeg);
    fresh_follow();
    const uint32_t unchanged=state()->lease_deadline_ms;
    ++now; switches(2,0);
    ++now; switches(2,2);
    assert(!state()->target_rpm && state()->lease_deadline_ms==unchanged);
    ++now; PatrolPhyRemote_OnFollowFix(&near,now,now); joystick(225,180);
    assert(!state()->target_rpm && !state()->target_steering_mdeg);

    /* Collision and the physical neutral gate still apply while B is high. */
    follow_collision_cases(CHASSIS_COLLISION_FRONT,&far_left);
    follow_collision_cases(CHASSIS_COLLISION_REAR,&near_left);
    follow_lease_cases(&far_left,2000);
    follow_lease_cases(&near_left,-333);

    init(); switches(2,2); fresh_follow(); RemoteService_ExecutionFault();
    ++now; switches(2,2); PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(450,450);
    assert(state()->fault_latched && !state()->enable_request && !state()->target_rpm);
    init(); assert(RemoteService_ApplyLocal("acquire","other-owner",1,300,200,8000,now));
    switches(2,2); PatrolPhyRemote_OnFollowFix(&far_left,now,now); joystick(450,450);
    assert(!strcmp(state()->session_id,"other-owner") && state()->target_rpm==200);
    puts("PASS T12 A+B follow, neutral handover, fix expiry, radio loss and interlocks");
}
#else
static void physical_b_ignored_cases(void)
{
    /* Every protocol B value and repeated frames leave both targets intact. */
    for (unsigned b=0; b<=2; b++) {
        init(); switches(1,0); joystick(450,180);
        uint32_t deadline=state()->lease_deadline_ms;
        for (unsigned n=0; n<5; n++) {
            now+=10; healthy(); switches(1,(uint8_t)b);
            assert(!state()->drive_brake && state()->target_rpm==2000);
            assert(state()->target_steering_mdeg==10000 && state()->enable_request);
            assert(state()->session_active && state()->lease_deadline_ms==deadline);
            assert(VehiclePowerOutput_IsOn());
        }
        joystick(225,-180);
        assert(state()->target_rpm==1000 && state()->target_steering_mdeg==-10000);
        joystick(0,0); assert(state()->target_rpm==0);
    }
    /* B cannot cancel or bypass the existing three-sample reversal gate. */
    init(); switches(1,0); joystick(450,0); joystick(-450,180);
    assert(state()->reversal_pending && state()->target_rpm==0);
    for (unsigned b=0; b<=2; b++) {
        now+=10; healthy(); switches(1,(uint8_t)b);
        assert(state()->reversal_pending && state()->requested_rpm==-2000);
        RemoteService_SafetyTick(now);
        if (b<2) assert(state()->target_rpm==0);
    }
    assert(!state()->reversal_pending && state()->target_rpm==-2000);
    switches(1,1); assert(state()->target_rpm==-2000);

    /* B also has no effect on another transport's motion or enable. */
    init(); assert(RemoteService_ApplyLocal("acquire","other-owner",1,300,200,8000,now));
    switches(0,1); switches(0,2); switches(0,0);
    assert(state()->target_rpm==200 && state()->target_steering_mdeg==8000);
    assert(state()->enable_request && !strcmp(state()->session_id,"other-owner"));

    /* A off, stale switches and missing switch traffic still stop with B lit. */
    init(); VehiclePowerOutput_Set(0); switches(1,1); healthy(); joystick(450,180);
    assert(VehiclePowerOutput_IsOn() && state()->target_rpm==2000);
    PatrolCanFrame f={PATROL_PHY_REMOTE_SWITCH_ID,7,{0}};
    assert(PatrolPhyRemote_OnFrame(&f,now,now) && state()->enable_request);
    f.dlc=8;
    assert(PatrolPhyRemote_OnFrame(&f,now-101,now) && state()->enable_request);
    assert(PatrolPhyRemote_OnFrame(&f,now-1,now) && state()->enable_request);
    now+=10; switches(0,1);
    assert(!state()->enable_request && state()->target_rpm==0 && VehiclePowerOutput_IsOn());
    now+=3000; PatrolPhyRemote_Tick(now,1); assert(VehiclePowerOutput_IsOn());
    init(); switches(1,1); joystick(450,180);
    for(unsigned n=0;n<2;n++) {
        now+=100; healthy(); joystick(450,180); assert(state()->enable_request);
    }
    now+=100; healthy(); PatrolPhyRemote_Tick(now,1);
    assert(!state()->enable_request && state()->target_rpm==0);

    /* B cannot clear a latched fault or bypass calibration requirements. */
    init(); switches(1,1); RemoteService_ExecutionFault();
    switches(1,0); joystick(450,180);
    assert(state()->fault_latched && !state()->enable_request);
    init(); switches(1,1);
    ChassisFeedback bad=state()->feedback; bad.calibrated=0; RemoteService_UpdateFeedback(&bad);
    RemoteService_SafetyTick(now); switches(1,0); joystick(450,180);
    assert(!state()->enable_request && state()->target_rpm==0);
}
#endif
static void handset_stop_cases(void)
{
    /* A is a motion permission. OFF must not change the supply at any delay. */
    init(); VehiclePowerOutput_Set(0); switches(0,0);
    assert(!VehiclePowerOutput_IsOn());
    switches(2,0); healthy(); joystick(225,180);
    assert(state()->enable_request && state()->target_rpm && state()->target_steering_mdeg);
    now+=40; switches(0,0);
    assert(state()->stop_reason==CHASSIS_STOP_EXPLICIT && state()->auto_center_inhibited);
    assert(!state()->enable_request && !state()->session_active);
    assert(!state()->target_steering_mdeg && !state()->target_rpm && !state()->requested_rpm);
    for (unsigned n=0; n<200; ++n) {
        now+=40; healthy(); switches(0,0); joystick(450,450); PatrolPhyRemote_Tick(now,1);
        assert(VehiclePowerOutput_IsOn() && !state()->session_active && !state()->enable_request);
        assert(!state()->target_rpm && !state()->target_steering_mdeg && state()->auto_center_inhibited);
    }
    switches(2,0); assert(state()->session_active && state()->enable_request);
    assert(!state()->target_rpm && !state()->target_steering_mdeg);
    PatrolCanFrame old_stick={PATROL_PHY_REMOTE_JOYSTICK_ID,8,{180,0,0,0,225,0,0,0}};
    assert(PatrolPhyRemote_OnFrame(&old_stick,now-20,now));
    assert(!state()->target_rpm && !state()->target_steering_mdeg);

    /* An early ON is discarded, not queued for when the two executors finish. */
    switches(0,0); maintenance_busy=1;
    now+=40; healthy(); switches(2,0); joystick(450,450);
    assert(!state()->session_active && VehiclePowerOutput_IsOn());
    maintenance_busy=0; now+=40; healthy(); switches(2,0); joystick(450,450);
    assert(!state()->session_active && !state()->enable_request);
    PatrolCanFrame old_off={PATROL_PHY_REMOTE_SWITCH_ID,8,{0}};
    PatrolPhyRemote_OnFrame(&old_off,now-20,now);
    switches(2,0); assert(!state()->session_active);
    switches(0,0); switches(2,0); joystick(225,0);
    assert(state()->session_active && state()->target_rpm==1000);
    switches(0,0);
    assert(send(PATROL_CAN_POWER_OFF,10,0,0)==PATROL_CAN_OK);
    now+=4000; PatrolPhyRemote_Tick(now,1);
    assert(!VehiclePowerOutput_IsOn());

    /* A may be released while waiting for fresh feedback, before acquire. */
    init(); VehiclePowerOutput_Set(0); now+=500; switches(2,0);
    assert(VehiclePowerOutput_IsOn() && !state()->session_active);
    switches(0,0); healthy();
    assert(state()->auto_center_inhibited && VehiclePowerOutput_IsOn());

    /* No Tick between a keyboard STOP and the next stick sample. */
    init(); switches(2,0); joystick(225,180);
    assert(send(PATROL_CAN_STOP,11,0,0)==PATROL_CAN_OK);
    joystick(450,450); switches(2,0); joystick(450,450);
    assert(!state()->session_active && !state()->enable_request && state()->auto_center_inhibited);
    assert(!state()->target_rpm && !state()->target_steering_mdeg && VehiclePowerOutput_IsOn());

    /* Renew cannot extend an expired lease even if the switch stream is fresh. */
    init(); switches(2,0); joystick(225,180);
    now+=PATROL_PHY_REMOTE_LEASE_MS; healthy(); switches(2,0); joystick(450,450);
    assert(!state()->session_active && !state()->enable_request);
    puts("PASS T12 OFF holds power, blocks motion/centering and rejects early re-enable");
}

static void handset_other_owner_cases(void)
{
    init(); switches(2,0); joystick(225,180); switches(0,0);
    now+=1000; healthy();
    assert(send(PATROL_CAN_ARM,1,0,0)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_TARGET,2,120,3000)==PATROL_CAN_OK);
    switches(0,0); joystick(-450,-450); PatrolPhyRemote_Tick(now,1);
    assert(state()->enable_request && state()->target_rpm==120 && state()->target_steering_mdeg==3000);
    assert(send(PATROL_CAN_STOP,3,0,0)==PATROL_CAN_OK);

    /* Exercise the shared session used by non-keyboard owners, without MQTT transport. */
    assert(RemoteService_ApplyLocal("acquire","other-owner",1,300,200,8000,now));
    switches(0,0); joystick(-450,-450); PatrolPhyRemote_Tick(now,1);
    assert(!strcmp(state()->session_id,"other-owner") && state()->enable_request);
    assert(state()->target_rpm==200 && state()->target_steering_mdeg==8000);
    assert(VehiclePowerOutput_IsOn());
    puts("PASS T12 OFF leaves the keyboard and other owners independent");
}

static void fault_power_cases(void)
{
    uint8_t on;
    init(); VehiclePowerOutput_Set(0); switches(2,0); healthy(); joystick(0,0);
    now+=40; switches(0,0);
    defer_fault_stop=1; RemoteService_ExecutionFault();
    assert(state()->fault_pending && !state()->fault_latched);
    for (unsigned n=0; n<2; ++n) {
        /* Test the interlock even when a new power request has a current generation. */
        VehiclePowerOutput_Set(0);
        now+=40; healthy(); switches(0,0); switches(2,0); joystick(450,180);
        assert(!state()->session_active && !state()->enable_request && !VehiclePowerOutput_IsOn());
        assert(send(PATROL_CAN_POWER_ON,(uint16_t)(11+n),0,0)==PATROL_CAN_SAFETY);
        assert(RemoteService_PowerOnPrepared(VehiclePowerOutput_StopGeneration(),&on)==-2);
        assert(!on && !VehiclePowerOutput_IsOn());
        RemoteService_CompleteFaultStop();
        assert(state()->fault_latched && state()->stop_reason==CHASSIS_STOP_EXECUTION_FAULT);
    }
    assert(send(PATROL_CAN_RESET_FAULT,13,0,0)==PATROL_CAN_OK);
    now+=40; healthy(); switches(2,0); joystick(225,0);
    assert(!state()->enable_request && !VehiclePowerOutput_IsOn());
    switches(0,0); switches(2,0); healthy(); joystick(0,0);
    assert(state()->enable_request && VehiclePowerOutput_IsOn());
    init(); VehiclePowerOutput_Set(0); bus_off_active=1; switches(2,0);
    assert(!VehiclePowerOutput_IsOn() && !state()->enable_request);
    bus_off_active=0;
    ChassisFeedback recovering=state()->feedback;
    recovering.can_bus_off=1; RemoteService_UpdateFeedback(&recovering);
    switches(2,0); assert(!VehiclePowerOutput_IsOn());
    switches(0,0); switches(2,0); joystick(225,180);
    assert(VehiclePowerOutput_IsOn() && !state()->enable_request && !state()->session_active);
    now+=40; healthy(); switches(2,0);
    assert(state()->enable_request && !state()->target_rpm && !state()->target_steering_mdeg);
    puts("PASS pending/latched fault blocks power and held A cannot restart after reset");
}

static void drive_speed_cases(void)
{
    for (int sign=-1; sign<=1; sign+=2) {
        init(); switches(1,0); joystick(sign*225,sign*450);
        assert(state()->target_rpm==sign*1000 && state()->target_steering_mdeg==sign*25000);
        joystick(sign*450,sign*450);
        assert(state()->target_rpm==sign*2000 && state()->target_steering_mdeg==sign*25000);
        joystick(sign*32767,sign*32767);
        assert(state()->target_rpm==sign*2000 && state()->target_steering_mdeg==sign*25000);

        init(); assert(send(PATROL_CAN_ARM,1,0,0)==PATROL_CAN_OK);
        assert(send(PATROL_CAN_TARGET,2,sign*2000,sign*30000)==PATROL_CAN_OK);
        assert(state()->target_rpm==sign*2000 && state()->target_steering_mdeg==sign*30000);
        uint32_t deadline=state()->lease_deadline_ms;
        assert(send(PATROL_CAN_TARGET,3,sign*2001,0)==PATROL_CAN_INVALID);
        assert(state()->target_rpm==sign*2000 && state()->lease_deadline_ms==deadline);
        assert(!RemoteService_ApplyLocal("renew","can2-keyboard",100,300,sign*2001,0,now));
        assert(state()->target_rpm==sign*2000);
    }
}

static void calibration_cases(void)
{
    CalibrationReply r;
    init();
    r=calibration_command(PATROL_CAN_CAL_QUERY,1,0,0,now);
    assert(r.result==PATROL_CAN_CAL_OK && r.token==0U && r.driver==-1464);
    assert(!PatrolCanRemote_CalibrationPrepareActive());
    assert(calibration_command(PATROL_CAN_CAL_START,2,0,0,now).result==PATROL_CAN_CAL_SAFETY);
    assert(calibration_command(PATROL_CAN_CAL_PREPARE,3,0,0,now).result==PATROL_CAN_CAL_OK);
    assert(PatrolCanRemote_CalibrationPrepareActive());
    r=calibration_command(PATROL_CAN_CAL_START,4,0,0,now);
    assert(r.result==PATROL_CAN_CAL_OK && r.token!=0U && r.phase==9U);
    assert(!PatrolCanRemote_CalibrationPrepareActive());
    uint16_t token=r.token;
    assert(calibration_command(PATROL_CAN_CAL_JOG,5,0,200,now).result==PATROL_CAN_CAL_TOKEN);
    r=calibration_command(PATROL_CAN_CAL_JOG,5,token,200,now);
    assert(r.result==PATROL_CAN_CAL_OK && r.phase==1U);
    assert(calibration_command(PATROL_CAN_CAL_JOG,5,token,-200,now).result==PATROL_CAN_CAL_SEQUENCE);
    assert(calibration_command(PATROL_CAN_CAL_COMMIT,6,token,0,now).result==PATROL_CAN_CAL_OK);
    assert(calibration_command(PATROL_CAN_CAL_QUERY,7,token,0,now).result==PATROL_CAN_CAL_OK);
    assert(calibration_command(PATROL_CAN_CAL_CANCEL,8,token,0,now).result==PATROL_CAN_CAL_OK);
    assert(!center_active);

    init(); center_active=1U;
    strcpy(cal_session,"web-session");
    PatrolCanRemote_Tick(now+PATROL_CAN_CAL_LEASE_MS,0U);
    assert(center_active);
    cal_session[0]='\0';
    assert(calibration_command(PATROL_CAN_CAL_START,10,0,0,now).result==PATROL_CAN_CAL_SAFETY);
    center_active=0U;
    assert(calibration_command(PATROL_CAN_CAL_PREPARE,11,0,0,now).result==PATROL_CAN_CAL_OK);
    r=calibration_command(PATROL_CAN_CAL_START,12,0,0,now);
    assert(r.result==PATROL_CAN_CAL_OK);
    token=r.token; now+=PATROL_CAN_CAL_LEASE_MS;
    PatrolCanRemote_Tick(now,0U);
    assert(!center_active);
}

static void maintenance_exclusion_cases(void)
{
    init();
    maintenance_busy=1U;
    assert(calibration_command(PATROL_CAN_CAL_PREPARE,1,0,0,now).result==PATROL_CAN_CAL_SAFETY);
    assert(!state()->feedback.motion_inhibited);
    maintenance_busy=0U;
    assert(calibration_command(PATROL_CAN_CAL_PREPARE,1,0,0,now).result==PATROL_CAN_CAL_OK);
    assert(state()->feedback.motion_inhibited && !state()->session_active);
    ChassisFeedback stale=state()->feedback; stale.motion_inhibited=0U;
    RemoteService_UpdateFeedback(&stale);
    assert(state()->feedback.motion_inhibited); /* pre-PREPARE snapshot cannot release ownership */
    RemoteService_Init();
    assert(state()->feedback.motion_inhibited); /* ordinary service reinit cannot steal maintenance */
    RemoteService_UpdateFeedback(&stale);
    assert(send(PATROL_CAN_ARM,2,0,0)==PATROL_CAN_SAFETY);
    assert(!RemoteService_ApplyLocal("acquire","web",1,300,0,0,now));
    switches(1,0); joystick(200,200);
    assert(!state()->session_active && !state()->enable_request);
    PatrolPhyRemote_Tick(now,1U);
    assert(send(PATROL_CAN_STOP,3,0,0)==PATROL_CAN_OK);
    assert(!state()->feedback.motion_inhibited);
    switches(1,0); joystick(200,200);
    assert(!state()->session_active); /* a held A cannot resume after maintenance */
    switches(0,0); switches(1,0);
    assert(state()->session_active);

    init();
    assert(calibration_command(PATROL_CAN_CAL_PREPARE,1,0,0,now).result==PATROL_CAN_CAL_OK);
    now+=PATROL_CAN_CAL_LEASE_MS;
    PatrolCanRemote_Tick(now,1U);
    assert(!PatrolCanRemote_CalibrationPrepareActive() && !state()->feedback.motion_inhibited);
    assert(!VehiclePowerOutput_IsOn() && !state()->enable_request);
    puts("PASS maintenance excludes all ordinary owners, keeps STOP, requires handset release and expires safely");
}

static void collision_handset_cases(void)
{
    init(); switches(1,0); joystick(225,180);
    now += 10; healthy();
    RemoteService_CollisionInputs(CHASSIS_COLLISION_FRONT,1,now);
    RemoteService_CollisionBrakeProcessed(1); /* This protocol fixture has no real motor executor. */
    uint32_t impact = now;
    for (unsigned dt = 0; dt < 1000; dt += 40) {
        now = impact + dt; healthy(); switches(1,0); joystick(0,0); RemoteService_SafetyTick(now);
        assert(ChassisControl_CollisionBlocked(state()));
        assert(state()->enable_request && state()->session_active && state()->target_rpm == 0);
        assert(!state()->fault_pending && !state()->fault_latched);
    }
    for (unsigned dt = 0; dt <= 1000; dt += 40) {
        now = impact + 1000 + dt; healthy(); switches(1,0); joystick(0,0); RemoteService_SafetyTick(now);
        assert(ChassisControl_CollisionBlocked(state()));
    }
    now += 40; healthy(); switches(1,0); joystick(0,0); RemoteService_SafetyTick(now);
    assert(!ChassisControl_CollisionBlocked(state()) && state()->enable_request);
    joystick(225,0); assert(state()->target_rpm == 0); /* Front remains pressed. */
    joystick(-225,0); assert(state()->target_rpm == 0 && state()->reversal_pending);
    for (unsigned i=0;i<3;i++) { now+=40; healthy(); switches(1,0); joystick(-225,0); RemoteService_SafetyTick(now); }
    assert(state()->target_rpm == -1000 && !state()->fault_latched && VehiclePowerOutput_IsOn());
    RemoteService_CollisionInputs(0,1,now);
    puts("PASS real T12 sequential 1s/strictly-over-1s recovery, enabled zero, front reverse-only and fresh reversal");
}
int main(void)
{
    init(); assert(send(PATROL_CAN_QUERY,1,0,0)==PATROL_CAN_OK); assert(!state()->enable_request);
    assert(send(PATROL_CAN_TARGET,2,50,5000)==PATROL_CAN_NOT_ARMED);
    assert(send(PATROL_CAN_ARM,3,0,1)==PATROL_CAN_INVALID);
    assert(send(PATROL_CAN_ARM,10,0,0)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_TARGET,11,0,-5000)==PATROL_CAN_OK);
    assert(state()->target_steering_mdeg==-5000 && state()->target_rpm==0);
    uint32_t deadline=state()->lease_deadline_ms;
    assert(send(PATROL_CAN_TARGET,11,500,30000)==PATROL_CAN_SEQUENCE);
    assert(send(PATROL_CAN_TARGET,9,500,30000)==PATROL_CAN_SEQUENCE);
    assert(state()->lease_deadline_ms==deadline && state()->target_steering_mdeg==-5000);
    assert(command(PATROL_CAN_TARGET,12,0,0,now-101)==PATROL_CAN_STALE);
    now+=301; healthy(); RemoteService_SafetyTick(now); PatrolCanRemote_Tick(now,1);
    assert(!state()->session_active && !state()->enable_request && state()->auto_center_inhibited);
    assert(send(PATROL_CAN_TARGET,13,50,5000)==PATROL_CAN_NOT_ARMED);
    assert(send(PATROL_CAN_ARM,65534,0,0)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_TARGET,65535,0,5000)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_TARGET,0,0,-5000)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_STOP,65534,500,30000)==PATROL_CAN_OK);
    assert(!state()->enable_request && state()->target_rpm==0);

    init(); center_active=1; assert(send(PATROL_CAN_ARM,1,0,0)==PATROL_CAN_SAFETY);
    assert(send(PATROL_CAN_POWER_ON,2,0,0)==PATROL_CAN_SAFETY);
    center_active=0; ota=1; assert(send(PATROL_CAN_ARM,3,0,0)==PATROL_CAN_SAFETY);
    ota=0;
    for (unsigned gate=0;gate<8;gate++) {
        healthy(); ChassisFeedback f=state()->feedback;
        switch(gate) {
        case 0:f.calibrated=0;break; case 1:f.steering_online=0;break;
        case 2:f.drive_online=0;break; case 3:f.feedback_ms=now-251;break;
        case 4:f.drive_fault=1;break; case 5:f.can_bus_off=1;break;
        case 6:f.encoder_profile_ready=0;break; case 7:f.encoder_range_valid=0;break;
        }
        RemoteService_UpdateFeedback(&f);
        assert(send(PATROL_CAN_ARM,(uint16_t)(10+gate),0,0)==PATROL_CAN_SAFETY);
        assert(!state()->session_active && !state()->enable_request);
    }
    healthy();
    {
        ChassisFeedback f=state()->feedback;
        f.steering_actual_mdeg=10000; f.encoder_actual_mdeg=13000;
        RemoteService_UpdateFeedback(&f);
        assert(send(PATROL_CAN_ARM,30,0,0)==PATROL_CAN_OK);
        assert(send(PATROL_CAN_TARGET,31,100,10000)==PATROL_CAN_OK);
        assert(state()->enable_request && state()->target_rpm==100);
        assert(send(PATROL_CAN_STOP,32,0,0)==PATROL_CAN_OK);
    }
    healthy(); assert(RemoteService_ApplyLocal("acquire","other-owner",1,300,0,0,now));
    assert(send(PATROL_CAN_ARM,50,0,0)==PATROL_CAN_OWNER);
    assert(!strcmp(state()->session_id,"other-owner"));
    assert(send(PATROL_CAN_POWER_OFF,0,0,0)==PATROL_CAN_OK);
    assert(!VehiclePowerOutput_IsOn() && !state()->enable_request);

    init(); assert(send(PATROL_CAN_ARM,1,0,0)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_TARGET,2,50,0)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_TARGET,3,-50,0)==PATROL_CAN_OK);
    assert(state()->target_rpm==0 && state()->reversal_pending);
    assert(send(PATROL_CAN_TARGET,4,0,0)==PATROL_CAN_OK);
    assert(!state()->reversal_pending && state()->active_direction==1);
    assert(send(PATROL_CAN_TARGET,5,-50,0)==PATROL_CAN_OK);
    RemoteService_SafetyTick(now); RemoteService_SafetyTick(now);
    assert(state()->zero_confirmations==0);
    for (unsigned n=0;n<3;n++) { now+=10; healthy(); RemoteService_SafetyTick(now); }
    assert(state()->target_rpm==-50 && !state()->reversal_pending);
    PatrolCanRemote_Tick(now,0);
    assert(state()->fault_latched && !state()->enable_request);
    assert(send(PATROL_CAN_POWER_OFF,6,0,0)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_RESET_FAULT,7,0,0)==PATROL_CAN_OK);
    assert(!state()->fault_latched);

    init(); assert(send(PATROL_CAN_ARM,1,0,0)==PATROL_CAN_OK);
    assert(send(PATROL_CAN_TARGET,2,50,0)==PATROL_CAN_OK);
    for (unsigned n=0;n<=60;n++) {
        ChassisFeedback f=state()->feedback; f.left_actual_rpm=f.right_actual_rpm=30;
        f.feedback_ms=now; RemoteService_UpdateFeedback(&f);
        assert(send(PATROL_CAN_TARGET,(uint16_t)(3+n),-50,0)==PATROL_CAN_OK);
        RemoteService_SafetyTick(now);
        if(n<60) {
            assert(!state()->fault_latched && state()->reversal_pending);
            now+=100;
        }
    }
    assert(state()->fault_latched && state()->stop_reason==CHASSIS_STOP_DIRECTION_TIMEOUT);
    assert(!state()->enable_request);
    /* The physical T12 path also retains its session/target at 3 degrees. */
    init();
    {
        ChassisFeedback f=state()->feedback;
        f.steering_actual_mdeg=10000; f.encoder_actual_mdeg=13000;
        RemoteService_UpdateFeedback(&f);
        switches(1,0); joystick(225,180);
        now+=10U; RemoteService_SafetyTick(now); PatrolPhyRemote_Tick(now,1U);
        assert(state()->enable_request && state()->session_active && state()->target_rpm==1000);
        assert(state()->target_steering_mdeg==10000 && !state()->fault_latched);
        assert(!strcmp(state()->session_id,"phy-remote"));
    }
    drive_speed_cases();
#if PATROL_T12_FOLLOW_ENABLED
    init();
    switches(2,2);
    test_a02_t12_bridge(now);
    physical_follow_cases();
#else
    physical_b_ignored_cases();
#endif
    handset_stop_cases();
    handset_other_owner_cases();
    fault_power_cases();
    calibration_cases();
    maintenance_exclusion_cases();
    collision_handset_cases();
    puts("CAN2 motion and native center-calibration bridge: PASS");
    return 0;
}
