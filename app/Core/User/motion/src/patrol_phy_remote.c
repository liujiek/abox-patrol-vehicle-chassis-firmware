#include "patrol_phy_remote.h"

#include <string.h>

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
        armed = last_enable = 0U;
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
    armed = last_enable = 0U;
    waiting_for_stop = 1U;
    release_required = 1U;
}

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
    armed = 0U;
    last_enable = release_required = waiting_for_stop = 0U;
    switch_seen = 0U;
    last_switch_ms = 0U;
}

// A 关闭撤销运动并禁止回中，保留动力输出。B 字节不执行动作。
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
            if (!RemoteService_ApplyLocal("renew", PATROL_PHY_REMOTE_SESSION,
                                          ++control_seq, PATROL_PHY_REMOTE_LEASE_MS,
                                          map_rpm(raw_throttle), map_steering(raw_steer),
                                          now_ms)) {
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
    }
}
/* <<<<< PHY-REMOTE: END <<<<< */
