#include "patrol_phy_remote.h"

#include <string.h>
#include <math.h>

#include "center_calibration.h"
#include "patrol_runtime.h"
#include "patrol_runtime_port.h"
#include "remote_service.h"
#include "vehicle_power_output.h"

/* >>>>> PHY-REMOTE: START >>>>> */
#define PATROL_PHY_REMOTE_SESSION         "phy-remote"
#define PATROL_PHY_REMOTE_FULL_SCALE      450
#define PATROL_PHY_REMOTE_MAX_ANGLE_MDEG  25000  /* +/-25 deg, matches keyboard default */
#define PATROL_PHY_REMOTE_MAX_RPM         CHASSIS_MAX_RPM
static uint32_t control_seq;
static uint8_t armed;
static uint8_t last_enable;
static uint8_t release_required;
static uint8_t waiting_for_stop;
static uint8_t switch_seen;
static uint32_t last_switch_ms;

#if PATROL_T12_FOLLOW_ENABLED
typedef enum { T12_MANUAL, T12_FOLLOW, T12_WAIT_NEUTRAL, T12_INVALID_B } T12Mode;
static struct {
    PatrolFollowTarget target;
    uint32_t updated_ms;
    PatrolFollowState state;
    uint8_t mode : 6;
    uint8_t manual_motion : 1;
    uint8_t waiting_for_wheels : 1;
    uint8_t valid;
} follow;
_Static_assert(sizeof(follow) <= 16U, "V3 T12 follow state exceeds RAM budget");
#endif

static void disarm(void)
{
    armed = last_enable = 0U;
#if PATROL_T12_FOLLOW_ENABLED
    memset(&follow, 0, sizeof(follow));
#endif
}

// 检查实体 T12 是否持有当前共享控制会话。必须同时存在活动会话且 session_id 匹配 phy-remote，避免停止或续租其他控制方的会话。
static uint8_t owns(const ChassisControl* c)
{
    return c->session_active && !strcmp(c->session_id, PATROL_PHY_REMOTE_SESSION);
}

// 续租与周期检查使用同一门禁，避免 STOP 与下一次 Tick 之间的摇杆帧重新使能。
static uint8_t lease_valid(const ChassisControl* c, uint32_t now_ms)
{
    return switch_seen && (uint32_t)(now_ms - last_switch_ms) < PATROL_PHY_REMOTE_LEASE_MS &&
        VehiclePowerOutput_IsOn() && owns(c) && c->enable_request &&
        (int32_t)(now_ms - c->lease_deadline_ms) < 0 && ChassisControl_SafetyReady(c, now_ms);
}

// 故障停机和维护分别管理动力。拒绝整个开启沿，避免周期帧在复位后自行上电。
static uint8_t handset_blocked(const ChassisControl* c)
{
    if (c->fault_pending || c->fault_latched || c->feedback.motion_inhibited ||
        CenterCalibration_IsActive() || (c->session_active && !owns(c))) {
        disarm();
        release_required = 1U;
        return 1U;
    }
    return 0U;
}

// 撤销实体遥控目标并释放其本地武装状态。通过统一 stop 仲裁清除目标，后续执行器负责有序停机；本函数不直接操作驱动器寄存器。
static void stop_remote(uint32_t now_ms)
{
    /* "stop" always takes effect and releases our session; targets go to zero
     * and the shared executor performs its bounded stop sequence. */
    (void)RemoteService_ApplyLocal("stop", PATROL_PHY_REMOTE_SESSION, 0, 0, 0, 0, now_ms);
    disarm();
    waiting_for_stop = 1U;
    release_required = 1U;
}

#if PATROL_T12_FOLLOW_ENABLED
/* 撤销行走与待换向只使用当前租约剩余时间，B 和定位都不能续租。 */
static void zero_drive(const ChassisControl* c, uint8_t hold_angle, uint32_t now_ms)
{
    int32_t angle = hold_angle ? c->feedback.steering_actual_mdeg : c->target_steering_mdeg;
    if (angle > CHASSIS_MAX_STEERING_MDEG) angle = CHASSIS_MAX_STEERING_MDEG;
    if (angle < -CHASSIS_MAX_STEERING_MDEG) angle = -CHASSIS_MAX_STEERING_MDEG;
    if (!lease_valid(c, now_ms) ||
        !RemoteService_ApplyLocal("renew", PATROL_PHY_REMOTE_SESSION, ++control_seq,
                                  c->lease_deadline_ms - now_ms, 0, angle, now_ms)) {
        stop_remote(now_ms);
        return;
    }
    if (hold_angle) PatrolRuntime_HoldRemoteTargets();
}

/* 切换来源或丢失定位时丢弃旧目标、待换向和滞回状态。保持当前车轮角度，
 * 避免零转角指令导致主动回中。 */
static void hold_mode(T12Mode mode, uint32_t now_ms)
{
    /* 切换 B 或断流会丢弃定位计数，但不能解除停车和 35 cm 回差。 */
    if (PatrolRuntime_FollowStopPending()) follow.waiting_for_wheels = 1U;
    follow.mode = mode;
    follow.valid = 0U;
    follow.updated_ms = now_ms;
    follow.state = (PatrolFollowState){
        /* 断流先保角，恢复定位后仍须完成回中。切到手动则撤销回中。 */
        .angle_stop = mode == T12_FOLLOW && follow.state.angle_stop == PATROL_FOLLOW_CENTERING ?
            PATROL_FOLLOW_CENTERING : PATROL_FOLLOW_TRACKING,
        .clearance_remaining = follow.state.clearance_remaining ? PATROL_FOLLOW_CONFIRMATIONS : 0U
    };
    follow.target = (PatrolFollowTarget){.hold_angle = 1U};
    zero_drive(RemoteService_State(), 1U, now_ms);
}

/* 仅接受实测的 B 编码。异常值保持零速，恢复到手动也要重新确认摇杆回中。 */
static void select_mode(uint8_t b, uint32_t now_ms)
{
    T12Mode next;
    if (b == 0U) next = follow.mode == T12_MANUAL ? T12_MANUAL : T12_WAIT_NEUTRAL;
    else if (b == 2U) next = T12_FOLLOW;
    else next = T12_INVALID_B;
    if (next == follow.mode) return;
    hold_mode(next, now_ms);
    /* 手动行驶使先前的停稳确认失效。重新切入跟随时仍保留 35 cm 的距离保护。 */
    if (armed && next == T12_FOLLOW && follow.manual_motion) {
        follow.manual_motion = 0U;
        follow.waiting_for_wheels = 1U;
        PatrolRuntime_RequestFollowStop(now_ms);
    }
}

static void invalidate_fix(uint32_t now_ms)
{
    if (follow.valid) hold_mode(T12_FOLLOW, now_ms);
    else follow.updated_ms = now_ms; /* 首个有效样本也不能早于失效事件。 */
}

/* 以首次观察到停稳的时刻为界。停车期间采集、之后才送到的定位或回中帧不能放行。 */
static void check_wheel_stop(uint32_t now_ms)
{
    if (follow.waiting_for_wheels && !PatrolRuntime_FollowStopPending()) {
        follow.waiting_for_wheels = 0U;
        /* 超角期间只允许回中，不会用停车前的定位恢复行走。 */
        if (follow.state.angle_stop == PATROL_FOLLOW_CENTERING) return;
        follow.valid = 0U;
        follow.updated_ms = now_ms;
    }
}

uint8_t PatrolPhyRemote_FollowCenterRequested(uint32_t now_ms)
{
    return armed && follow.mode == T12_FOLLOW && follow.valid && !follow.waiting_for_wheels &&
        follow.state.angle_stop == PATROL_FOLLOW_CENTERING &&
        now_ms - follow.updated_ms < PATROL_T12_FOLLOW_FIX_TIMEOUT_MS &&
        lease_valid(RemoteService_State(), now_ms);
}

void PatrolPhyRemote_FollowCentered(uint32_t now_ms)
{
    follow.state.angle_stop = PATROL_FOLLOW_CENTERED;
    follow.valid = 0U;
    follow.updated_ms = now_ms; /* 到位前已采集的定位不能触发行走。 */
}

static void check_follow_input(const ChassisControl* c, uint32_t now_ms)
{
    check_wheel_stop(now_ms);
    if (follow.mode == T12_FOLLOW && (ChassisControl_CollisionBlocked(c) ||
        (follow.valid && (uint32_t)(now_ms - follow.updated_ms) >= PATROL_T12_FOLLOW_FIX_TIMEOUT_MS)))
        invalidate_fix(now_ms);
}

/* 新运动仍由 0x10B 实体遥控心跳提交。旧样本不跨模式或会话。 */
void PatrolPhyRemote_OnFollowFix(const PatrolFollowFix* fix, uint32_t received_ms, uint32_t now_ms)
{
    const ChassisControl* c = RemoteService_State();
    if (!armed || follow.mode != T12_FOLLOW || !lease_valid(c, now_ms)) return;
    check_wheel_stop(now_ms);
    if (!fix || ChassisControl_CollisionBlocked(c)) {
        invalidate_fix(now_ms);
        return;
    }
    if ((int32_t)(received_ms - follow.updated_ms) <= 0 ||
        (uint32_t)(now_ms - received_ms) >= PATROL_T12_FOLLOW_FIX_TIMEOUT_MS) {
        check_follow_input(c, now_ms);
        return;
    }
    /* 若新定位先于超时检查到达，不能继承失效前的行走与转向滞回。 */
    if (follow.valid && now_ms - follow.updated_ms >= PATROL_T12_FOLLOW_FIX_TIMEOUT_MS) {
        invalidate_fix(now_ms);
        if (!armed) return;
    }
    /* 停稳前只接收超角保护所需的定位，不能积攒倒车、极近恢复样本。 */
    if (follow.waiting_for_wheels && follow.state.angle_stop != PATROL_FOLLOW_CENTERING &&
        !(fabsf(fix->azimuth_deg) > PATROL_FOLLOW_LIMIT_DEG)) return;
    const uint8_t was_holding = follow.target.hold_angle;
    if (!PatrolFollow_Update(&follow.state, fix, PATROL_T12_FOLLOW_MAX_RPM, &follow.target) ||
        ((c->collision & CHASSIS_COLLISION_REAR) && follow.state.reverse_samples) ||
        ((c->collision & CHASSIS_COLLISION_FRONT) && follow.target.drive_rpm > 0)) {
        /* 触边持续受压时也不能预存该方向的目标或倒车确认帧。 */
        hold_mode(T12_FOLLOW, now_ms);
        return;
    }
    follow.updated_ms = received_ms;
    follow.valid = 1U;
    if (follow.target.request_stop) {
        zero_drive(c, 1U, now_ms);
        if (armed) {
            follow.waiting_for_wheels = 1U;
            PatrolRuntime_RequestFollowStop(now_ms);
        }
        return;
    }
    /* 等待倒车、极近或倒车退出时保持轮角。跨方向跳变立即撤销旧请求，
     * 同方向的待换向请求不得重复清零，否则会重置 6 秒换向计时。 */
    const int rpm = follow.target.drive_rpm;
    if (!rpm && c->active_direction < 0) follow.target.hold_angle = 1U;
    if ((follow.target.hold_angle && !was_holding) || rpm * c->requested_rpm < 0)
        zero_drive(c, 1U, now_ms);
    else if (!rpm && (c->target_rpm || c->requested_rpm))
        zero_drive(c, follow.target.hold_angle, now_ms);
}
#endif

// 将 T12 有符号摇杆量换算为转向目标。按满量程 450 映射到正负 25000 mdeg，并钳位异常超幅输入。
static int32_t map_steering(int16_t raw)
{
    // 与防撞恢复使用同一中位死区，避免确认回中后把微小漂移重新解释为转向动作。
    if (raw >= -CHASSIS_COLLISION_NEUTRAL_RAW && raw <= CHASSIS_COLLISION_NEUTRAL_RAW) return 0;
    int32_t value = ((int32_t)raw * PATROL_PHY_REMOTE_MAX_ANGLE_MDEG) /
                    PATROL_PHY_REMOTE_FULL_SCALE;
    if (value > PATROL_PHY_REMOTE_MAX_ANGLE_MDEG) value = PATROL_PHY_REMOTE_MAX_ANGLE_MDEG;
    if (value < -PATROL_PHY_REMOTE_MAX_ANGLE_MDEG) value = -PATROL_PHY_REMOTE_MAX_ANGLE_MDEG;
    return value;
}

// 将 T12 油门摇杆量换算为车体目标转速。按满量程 450 映射到 CHASSIS_MAX_RPM，输出钳位于当前正负 2000 rpm 上限。
static int16_t map_rpm(int16_t raw)
{
    if (raw >= -CHASSIS_COLLISION_NEUTRAL_RAW && raw <= CHASSIS_COLLISION_NEUTRAL_RAW) return 0;
    int32_t value = ((int32_t)raw * PATROL_PHY_REMOTE_MAX_RPM) /
                    PATROL_PHY_REMOTE_FULL_SCALE;
    if (value > PATROL_PHY_REMOTE_MAX_RPM) value = PATROL_PHY_REMOTE_MAX_RPM;
    if (value < -PATROL_PHY_REMOTE_MAX_RPM) value = -PATROL_PHY_REMOTE_MAX_RPM;
    return (int16_t)value;
}

// 清空 T12 接收和接管状态。首次有效 A 开启帧仍可请求上电。
void PatrolPhyRemote_Init(void)
{
    control_seq = 0U;
    disarm();
    release_required = waiting_for_stop = 0U;
    switch_seen = 0U;
    last_switch_ms = 0U;
}

// A 独占本遥控器的使能申请。B 只在已获授权的 T12 会话内切换目标。
uint8_t PatrolPhyRemote_OnFrame(const PatrolCanFrame* frame, uint32_t received_ms, uint32_t now_ms)
{
    if (frame == 0) return 0U;

    if (frame->id != PATROL_PHY_REMOTE_SWITCH_ID && frame->id != PATROL_PHY_REMOTE_JOYSTICK_ID)
        return 0U;
    /* Neither an old switch nor a queued stick sample may cross an A edge. */
    if (frame->dlc != 8U || (uint32_t)(now_ms - received_ms) > 100U ||
        (switch_seen && (int32_t)(received_ms - last_switch_ms) < 0))
        return 1U;

    if (frame->id == PATROL_PHY_REMOTE_SWITCH_ID) {
#if PATROL_T12_FOLLOW_ENABLED
        /* 即使开关帧先于下一次安全周期到达，也不能用它掩盖已发生的断流。 */
        if (armed && switch_seen && owns(RemoteService_State()) &&
            now_ms - last_switch_ms >= PATROL_PHY_REMOTE_LEASE_MS)
            stop_remote(now_ms);
#endif
        switch_seen = 1U;
        last_switch_ms = received_ms;
    }
    const ChassisControl* c = RemoteService_State();
    if (handset_blocked(c)) return 1U;
    if (frame->id == PATROL_PHY_REMOTE_SWITCH_ID) {
        if (frame->data[2] == 0U) {
            /* Also inhibit centering if A is released during power-up, before acquire. */
            if (last_enable) stop_remote(now_ms);
            release_required = 0U;
            return 1U;
        }
        if (release_required) return 1U;
        if (!last_enable) {
            /* The recovery gate needs powered samples. An active Bus-Off
             * blocks power; the full gate still blocks acquire and renew. */
            if ((waiting_for_stop && !PatrolRuntime_MaintenanceReady()) ||
                c->feedback.ota_busy || PatrolRuntimePort_OtaBusy() ||
                PatrolRuntimePort_CanBusOffActive() ||
                (!VehiclePowerOutput_IsOn() && !VehiclePowerOutput_Set(1U))) {
                release_required = 1U;
                return 1U;
            }
            waiting_for_stop = 0U;
            last_enable = 1U;
        }
        /* A fresh ON may need several frames for power and feedback to become ready. */
        if (!armed && VehiclePowerOutput_IsOn() &&
            RemoteService_ApplyLocal("acquire", PATROL_PHY_REMOTE_SESSION,
                                     ++control_seq, PATROL_PHY_REMOTE_LEASE_MS, 0, 0, now_ms)) {
            armed = 1U;
        }
#if PATROL_T12_FOLLOW_ENABLED
        if (armed) select_mode(frame->data[3], now_ms);
#endif
        return 1U;
    }

    if (frame->id == PATROL_PHY_REMOTE_JOYSTICK_ID) {
        int16_t raw_steer = (int16_t)((uint16_t)frame->data[0] | ((uint16_t)frame->data[1] << 8));
        int16_t raw_throttle = (int16_t)((uint16_t)frame->data[4] | ((uint16_t)frame->data[5] << 8));
        // 未接管时也可完成防撞回中确认，但必须是 A 开启且开关流新鲜的实体手柄。
        if (last_enable && switch_seen == 1U &&
            (uint32_t)(now_ms - last_switch_ms) < PATROL_PHY_REMOTE_LEASE_MS)
            RemoteService_CollisionJoystick(raw_steer, raw_throttle, received_ms, now_ms);
        if (armed) {
            if (!lease_valid(c, now_ms)) {
                stop_remote(now_ms);
                return 1U;
            }
            int16_t rpm = map_rpm(raw_throttle);
            int32_t angle = map_steering(raw_steer);
#if PATROL_T12_FOLLOW_ENABLED
            check_follow_input(c, now_ms);
            if (!armed) return 1U;
            if (follow.mode != T12_MANUAL) {
                if (follow.mode == T12_WAIT_NEUTRAL && !follow.waiting_for_wheels &&
                    (int32_t)(received_ms - follow.updated_ms) > 0 &&
                    rpm == 0 && angle == 0)
                    follow.mode = T12_MANUAL;
                rpm = follow.target.drive_rpm;
                /* 三组实测停车确认前保持已冻结的角度，下一次心跳再提交反向转角。 */
                angle = follow.target.hold_angle || rpm * c->active_direction < 0 ?
                        c->target_steering_mdeg : follow.target.steering_mdeg;
                if (follow.state.angle_stop == PATROL_FOLLOW_CENTERING &&
                    follow.valid && !follow.waiting_for_wheels &&
                    PatrolRuntime_BeginFollowCenter(now_ms))
                    angle = 0;
            } else if (rpm && follow.state.clearance_remaining) follow.manual_motion = 1U;
#endif
            if (!RemoteService_ApplyLocal("renew", PATROL_PHY_REMOTE_SESSION,
                                          ++control_seq, PATROL_PHY_REMOTE_LEASE_MS, rpm, angle, now_ms)) {
                stop_remote(now_ms);
            }
        }
        return 1U;
    }

    return 0U;
}

// 周期检查 T12 租约、开关流和安全条件。正常停车不切断动力。
void PatrolPhyRemote_Tick(uint32_t now_ms, uint8_t transport_healthy)
{
    const ChassisControl* c = RemoteService_State();
    if (handset_blocked(c) || !armed) return;
    if (!transport_healthy || !lease_valid(c, now_ms)) {
        stop_remote(now_ms);
        return;
    }
#if PATROL_T12_FOLLOW_ENABLED
    check_follow_input(c, now_ms);
#endif
}
/* <<<<< PHY-REMOTE: END <<<<< */
