#include "bench_steering.h"
#include "steering_angle.h"
#include "vehicle_steering_profile.h"
#include <limits.h>
#include <string.h>

/* Once disabled, drain a pending read and send NMT within the remaining stop budget. */
#define STOP_FINISH_MS 100U
#define BENCH_STEERING_ENVELOPE_MDEG VEHICLE_STEERING_TRIP_MDEG

/* Values retain existing diagnostic codes and ordered transitions. */
typedef enum
{
    STEER_STEP_START_NODE = 0,
    STEER_STEP_READ_MINIMUM = 1,
    STEER_STEP_READ_MAXIMUM = 2,
    STEER_STEP_WRITE_MODE = 3,
    STEER_STEP_READ_MODE = 4,
    STEER_STEP_WRITE_MAX_SPEED = 5,
    STEER_STEP_READ_MAX_SPEED = 6,
    STEER_STEP_WRITE_PROFILE_SPEED = 7,
    STEER_STEP_READ_PROFILE_SPEED = 8,
    STEER_STEP_HOLD_POSITION = 9,
    STEER_STEP_SHUTDOWN = 10,
    STEER_STEP_READ_READY = 11,
    STEER_STEP_SWITCH_ON = 12,
    STEER_STEP_READ_SWITCHED = 13,
    STEER_STEP_ENABLE = 14,
    STEER_STEP_READ_ENABLED = 15,
    STEER_STEP_ACTIVE = 16,
    STEER_STEP_TARGET = 17,
    STEER_STEP_TRIGGER = 18,
    STEER_STEP_CLEAR_TRIGGER = 19,
    STEER_STEP_TARGET_COMPLETE = 20,
    STEER_STEP_STOP = 21,
    STEER_STEP_READ_DISABLED = 22,
    STEER_STEP_STOP_COMPLETE = 23,
    STEER_STEP_WRITE_FIRST_LIMIT = 24,
    STEER_STEP_READ_FIRST_LIMIT = 25,
    STEER_STEP_WRITE_SECOND_LIMIT = 26,
    STEER_STEP_READ_SECOND_LIMIT = 27,
    STEER_STEP_LIMITS_COMPLETE = 28,
    STEER_STEP_WRITE_PROFILE_SPEED_ACTIVE = 29,
    STEER_STEP_READ_PROFILE_SPEED_ACTIVE = 30,
    STEER_STEP_PROFILE_SPEED_ACTIVE_COMPLETE = 31,
} BenchSteeringStep;

enum { VERIFY_NONE, VERIFY_STATUS, VERIFY_MODE, VERIFY_TARGET, VERIFY_OBJECT, VERIFY_ACK_LOW, VERIFY_DRAIN };

// 仅活动期目标、轮廓速度和定位触发允许失应答核验；准备、限位、使能和停机握手继续使用原有失败路径。
static uint8_t motion_write(const BenchSteering* b)
{
    return b->phase == BENCH_ACTIVE && !b->read &&
        (b->step == STEER_STEP_TARGET || b->step == STEER_STEP_TRIGGER ||
         b->step == STEER_STEP_CLEAR_TRIGGER || b->step == STEER_STEP_WRITE_PROFILE_SPEED_ACTIVE);
}

static void cancel_queued_target(BenchSteering* b)
{
#if PATROL_T12_FOLLOW_ENABLED
    /* 607A 已选出而定位尚未触发。下次即使请求相同计数，也必须重新发起定位。 */
    if (b->step == STEER_STEP_TRIGGER || (b->step == STEER_STEP_TARGET && b->pending))
        b->applied = INT32_MIN;
#endif
    b->step = STEER_STEP_ACTIVE;
    b->target_pending = b->stop_confirmed = 0U;
}

// 结束当前已确认步骤。核验与正常 ACK 共用相同推进规则，保留单个最新目标，不建立补发运动指令队列。
static void complete_step(BenchSteering* b, uint32_t now)
{
    uint8_t old_step = b->step;
    b->pending = b->verify = 0U;
    b->step++;
    if (b->step == STEER_STEP_TRIGGER) b->pp_ack_low = 0U;
    if (b->phase == BENCH_STOPPING && b->step == STEER_STEP_STOP_COMPLETE && !b->stop_confirmed)
        b->stop_ms = now;
    if (b->step == STEER_STEP_LIMITS_COMPLETE) {
        b->limits_aligned = 1U;
        b->cached_minimum = b->minimum;
        b->cached_maximum = b->maximum;
        b->step = STEER_STEP_WRITE_MODE;
    }
    if (b->step == STEER_STEP_READ_PROFILE_SPEED + 1U ||
        b->step == STEER_STEP_PROFILE_SPEED_ACTIVE_COMPLETE) {
        b->applied_profile_rpm = b->speed_write_rpm;
        if (b->step == STEER_STEP_PROFILE_SPEED_ACTIVE_COMPLETE)
            b->step = b->target_pending ? STEER_STEP_TARGET : STEER_STEP_ACTIVE;
    }
    if (b->step == STEER_STEP_ACTIVE || b->step == STEER_STEP_TARGET_COMPLETE) {
        b->phase = BENCH_ACTIVE;
        b->step = STEER_STEP_ACTIVE;
    }
    if (b->phase == BENCH_ACTIVE && b->stop_confirmed == 2U) {
        /* A trigger already sent must be cleared; an old target write must never launch its old trigger. */
        if (old_step == STEER_STEP_TRIGGER) b->step = STEER_STEP_CLEAR_TRIGGER;
        else if (b->step == STEER_STEP_TRIGGER || b->step == STEER_STEP_TARGET || b->step == STEER_STEP_ACTIVE)
            cancel_queued_target(b);
    }
}

// 将运动写入的未知结果转为限时只读核验。保留原步骤和已发送值，绝不重发丢 ACK 的写入；stop_ms 在活动期临时保存核验起点。
static void begin_verify(BenchSteering* b, uint32_t now)
{
    b->pending = 0U;
    b->verify = VERIFY_STATUS;
    b->stop_ms = now;
}

// 检查请求的转向软限位是否属于已支持档位。只接受代码中明确列举的毫度档位，避免未验证的幅度直接进入定位流程。
static uint8_t valid_limit(uint16_t limit)
{
    return (limit == 1000 || limit == 3000 || limit == 5000 || limit == 20000 || limit == 30000) ? 1U : 0U;
}

// 按目标误差与当前位置选择转向轮廓速度。接近目标或软限位时使用慢速，其次中速，否则使用最大速度；速度来自统一 profile 常量，不在此改变配置。
static uint16_t profile_speed(int32_t target_mdeg, int32_t actual_mdeg)
{
    int64_t error = (int64_t)target_mdeg - actual_mdeg;
    int64_t magnitude = error < 0 ? -error : error;
    int64_t edge = actual_mdeg < 0 ? -(int64_t)actual_mdeg : actual_mdeg;

    /* The last 3 degrees before a commanded soft limit are creep-only.  This
       leaves the existing 0.5 degree hard-trip margin for faults, rather than
       routinely consuming it as a braking allowance. */
    if (edge >= VEHICLE_STEERING_PROFILE_EDGE_CREEP_MDEG ||
        magnitude <= VEHICLE_STEERING_PROFILE_NEAR_TARGET_MDEG)
        return VEHICLE_STEERING_PROFILE_CREEP_RPM;
    if (edge >= VEHICLE_STEERING_PROFILE_EDGE_MID_MDEG ||
        magnitude <= VEHICLE_STEERING_PROFILE_MID_TARGET_MDEG)
        return VEHICLE_STEERING_PROFILE_MID_RPM;
    return VEHICLE_STEERING_PROFILE_MAX_RPM;
}

// 两个已发送定位触发之间至少间隔固定周期，避免持续摇杆输入把每次任务机会都变成触发事务。
static uint8_t trigger_interval_ready(const BenchSteering* b, uint32_t now_ms)
{
    return (uint32_t)(now_ms - b->last_trigger_ms) >= BENCH_STEERING_TRIGGER_INTERVAL_MS ? 1U : 0U;
}

// 锁存转向执行器首个故障并置切电请求。撤销待响应事务并进入故障阶段；重复故障不会覆盖最初的故障编号。
static void fail(BenchSteering *b, uint32_t reason)
{
    /* Cross-executor emergency stopping must not replace the first cause. */
    if (b->phase == BENCH_FAULT)
        return;
    b->pending = 0;
    b->verify = 0U;
    b->fault = reason;
    b->cut_power = 1;
    b->phase = BENCH_FAULT;
}

// 发送、收帧和周期调度共用同一总期限。确认撤使能后，收尾时限不能延长整次停车。
static uint8_t phase_expired(BenchSteering *b, uint32_t now)
{
    if (b->phase == BENCH_PREPARING && now - b->started_ms >= BENCH_PREPARE_MS)
        fail(b, 5U);
    else if (b->phase == BENCH_STOPPING &&
             (now - b->started_ms >= BENCH_STOP_MS ||
              ((b->stop_confirmed || b->step == STEER_STEP_STOP_COMPLETE) &&
               now - b->stop_ms >= STOP_FINISH_MS)))
        fail(b, 3U);
    else
        return 0U;
    return 1U;
}

// 清空转向执行器全部运行状态。仅操作状态结构，不写驱动器；需要保留的已对齐限位缓存由启动函数显式恢复。
void BenchSteering_Init(BenchSteering *b)
{
    memset(b, 0, sizeof(*b));
}
// 启动正常转向位置模式握手。要求空闲且软限位档位合法；保存实测保持位置、运行中位及标定中位，后续逐项读写验证驱动器对象。
uint8_t BenchSteering_Start(BenchSteering *b, int32_t actual, int32_t center, int32_t calibration_center,
                            uint16_t limit, uint32_t now)
{
    uint8_t aligned = b->limits_aligned;
    int32_t minimum = b->cached_minimum, maximum = b->cached_maximum;
    if (b->phase != BENCH_IDLE || !valid_limit(limit))
        return 0;
    BenchSteering_Init(b);
    b->limits_aligned = aligned;
    b->cached_minimum = minimum;
    b->cached_maximum = maximum;
    b->calibration_center = calibration_center;
    b->phase = BENCH_PREPARING;
    b->started_ms = now;
    b->last_trigger_ms = now - BENCH_STEERING_TRIGGER_INTERVAL_MS;
    b->center = center;
    b->hold = actual;
    b->minimum = INT32_MIN;
    b->maximum = INT32_MAX;
    b->limit_mdeg = limit;
    b->applied = INT32_MIN;
    return 1;
}
// 启动中位标定专用转向握手。仅允许合法范围和空闲执行器，置 preserve_limits 保留现有驱动限位；不能替代普通运动的标定与坐标门禁。
uint8_t BenchSteering_StartCommissioning(BenchSteering *b, int32_t actual, int32_t center, uint32_t limit,
                                         uint32_t now)
{
    if (limit == 0U || limit > INT32_MAX || b->phase != BENCH_IDLE)
        return 0U;
    BenchSteering_Init(b);
    b->preserve_limits = 1U;
    b->calibration_center = center;
    b->phase = BENCH_PREPARING;
    b->started_ms = now;
    b->last_trigger_ms = now - BENCH_STEERING_TRIGGER_INTERVAL_MS;
    b->center = center;
    b->hold = actual;
    b->minimum = INT32_MIN;
    b->maximum = INT32_MAX;
    b->limit_mdeg = limit > UINT16_MAX ? UINT16_MAX : (uint16_t)limit;
    b->applied = INT32_MIN;
    return 1U;
}
// 请求转向撤使能或故障切电。普通停车进入有期限的撤使能确认；准备过程中限位尚未成对对齐则判故障，避免继续使用半更新的限位。
void BenchSteering_Stop(BenchSteering *b, uint32_t now, uint8_t cut_power)
{
    if (cut_power)
    {
        fail(b, 1U);
        return;
    }
    if (b->phase == BENCH_IDLE || b->phase == BENCH_FAULT || b->phase == BENCH_STOPPING)
        return;
    /* PREPARING can be aborted with shutdown even before limits are aligned.
       A later start must re-read and rewrite the complete limit pair. */
    b->pending = 0;
    b->verify = b->pp_ack_low = b->target_pending = 0U;
    b->phase = BENCH_STOPPING;
    b->step = STEER_STEP_STOP;
    b->started_ms = now; /* Fixed until IDLE. stop_ms switches to the finish timer on confirmation. */
    b->stop_ms = now;
    b->stop_confirmed = 0;
}
// 记录转向 CAN 请求发送失败。交由统一故障入口锁存，不能以一次报文提交失败推断驱动器处于安全状态。
void BenchSteering_TxFailed(BenchSteering *b)
{
    fail(b, 2U);
}

void BenchSteering_CollisionDiscard(BenchSteering* b)
{
    b->pending = b->verify = 0U;
    if (b->phase == BENCH_ACTIVE) {
        if (b->step != STEER_STEP_CLEAR_TRIGGER) b->step = STEER_STEP_ACTIVE;
        b->stop_confirmed = b->step == STEER_STEP_CLEAR_TRIGGER ? 2U : 0U;
        b->target_pending = 0U;
    }
}

void BenchSteering_CollisionHold(BenchSteering* b)
{
    if (b->phase != BENCH_ACTIVE) return;
    /* stop_confirmed is only a stop flag in STOPPING; value 2 here owns collision supersession. */
    b->stop_confirmed = 2U;
    if (!b->pending && !b->verify && (b->step == STEER_STEP_ACTIVE ||
        b->step == STEER_STEP_TARGET || b->step == STEER_STEP_TRIGGER))
        cancel_queued_target(b);
}
#if PATROL_T12_FOLLOW_ENABLED
uint8_t BenchSteering_DiscardHeldWrite(BenchSteering* b)
{
    if (b->phase != BENCH_ACTIVE || b->stop_confirmed != 2U || b->read ||
        (b->step != STEER_STEP_TARGET && b->step != STEER_STEP_TRIGGER)) return 0U;
    cancel_queued_target(b);
    b->pending = 0U;
    return 1U;
}
#endif
// 根据请求、安全条件和时间推进转向执行器。检查目标范围、计数转换、准备与事务期限；活动阶段按误差切换轮廓速度，停止阶段保留专用确认期限。
void BenchSteering_Tick(BenchSteering *b, uint32_t now, uint8_t requested, uint8_t safe,
                        int32_t angle, int32_t actual_angle)
{
    if (b->phase == BENCH_IDLE || b->phase == BENCH_FAULT)
        return;
    if (!safe)
    {
        BenchSteering_Stop(b, now, 1U);
        return;
    }
    if (!requested)
        BenchSteering_Stop(b, now, 0U);
    if (b->verify)
    {
        if (now - b->stop_ms >= BENCH_WRITE_VERIFY_MS) {
            fail(b, 12U);
        } else if (b->verify != VERIFY_DRAIN && b->pending &&
                   now - b->sent_ms >= BENCH_VERIFY_READ_MS) {
            /* Do not reuse the timed-out object. Keep sole SDO ownership while
             * draining so a late response cannot satisfy a newer request. */
            b->pending = 0U;
            b->verify = VERIFY_DRAIN;
        }
        return;
    }
    if (phase_expired(b, now)) return;
    if (b->phase != BENCH_STOPPING)
    {
        if (angle < -(int32_t)b->limit_mdeg || angle > b->limit_mdeg ||
            !SteeringAngle_ToControllerCount(angle, b->center, VEHICLE_STEERING_COUNTS_MILLI,
                                             VEHICLE_STEERING_DIRECTION, b->minimum, b->maximum, &b->desired))
        {
            fail(b, 4U);
            return;
        }
        b->profile_rpm = profile_speed(angle, actual_angle);
        if (b->phase == BENCH_ACTIVE && b->step == STEER_STEP_ACTIVE)
        {
            b->target_pending = b->desired != b->applied;
            if (b->profile_rpm != b->applied_profile_rpm)
                b->step = STEER_STEP_WRITE_PROFILE_SPEED_ACTIVE;
            else if (b->target_pending && trigger_interval_ready(b, now))
                b->step = STEER_STEP_TARGET;
        }
    }
    if (b->pending && motion_write(b) && now - b->sent_ms >= BENCH_WRITE_ACK_WAIT_MS)
        begin_verify(b, now);
    else if (b->pending && now - b->sent_ms >= BENCH_SDO_TIMEOUT_MS)
        fail(b, 6U);
}

// 构造当前转向步骤的 NMT 或 SDO 请求。只控制 Node 1，依次处理限位、模式、速度、保持位置、使能、定位触发及停止；只允许一个在途事务。
uint8_t BenchSteering_Take(BenchSteering *b, uint32_t now, PatrolCanFrame *f)
{
    int32_t value = 0;
    if (b->pending || b->phase == BENCH_IDLE || b->phase == BENCH_FAULT ||
        b->verify == VERIFY_DRAIN || b->step == STEER_STEP_ACTIVE)
        return 0;
    if (phase_expired(b, now)) return 0U;
    if (!b->verify && b->step == STEER_STEP_TRIGGER && !b->pp_ack_low) {
        b->verify = VERIFY_ACK_LOW;
        b->stop_ms = now;
    }
    if (b->verify) {
        if (now - b->stop_ms >= BENCH_WRITE_VERIFY_MS) { fail(b, 12U); return 0U; }
        b->index = b->verify == VERIFY_MODE ? 0x6061U :
            b->verify == VERIFY_TARGET ? 0x607AU :
            b->verify == VERIFY_OBJECT ? (b->step == STEER_STEP_WRITE_PROFILE_SPEED_ACTIVE ? 0x6081U : 0x6040U) : 0x6041U;
        b->subindex = 0U;
        b->read = 1U;
        b->width = b->index == 0x6061U ? 1U :
            (b->index == 0x607AU || b->index == 0x6081U ? 4U : 2U);
        b->expected = 0x27U;
        *f = PatrolCanopen_SdoRead(1U, b->index, 0U);
        b->pending = 1U;
        b->sent_ms = now;
        return 1U;
    }
    if (b->step == STEER_STEP_START_NODE || b->step == STEER_STEP_STOP_COMPLETE)
    {
        memset(f, 0, sizeof(*f));
        f->dlc = 2;
        f->data[0] = b->step == STEER_STEP_START_NODE ? 1 : 0x80;
        f->data[1] = 1;
        if (b->step == STEER_STEP_STOP_COMPLETE)
            b->phase = BENCH_IDLE;
        else
            b->step++;
        return 1;
    }
    b->read = 0;
    b->subindex = 0;
    b->width = 2;
    switch (b->step)
    {
    case STEER_STEP_READ_MINIMUM:
        b->index = 0x201A;
        b->read = 1;
        b->width = 4;
        break;
    case STEER_STEP_READ_MAXIMUM:
        b->index = 0x2019;
        b->read = 1;
        b->width = 4;
        break;
    case STEER_STEP_WRITE_MODE:
        if (b->tpdo_check < 2U) {
            b->index = b->tpdo_check == 0U ? 0x1800 : 0x1A00;
            b->subindex = 1;
            b->width = 4;
            b->read = 1;
            b->expected = b->tpdo_check == 0U ? 0x181 : 0x60410010;
            break;
        }
        b->index = 0x6060;
        b->width = 1;
        value = 1;
        break;
    case STEER_STEP_READ_MODE:
        b->index = 0x6061;
        b->read = 1;
        b->width = 1;
        b->expected = 1;
        break;
    case STEER_STEP_WRITE_MAX_SPEED:
    case STEER_STEP_WRITE_PROFILE_SPEED:
    case STEER_STEP_WRITE_PROFILE_SPEED_ACTIVE:
        b->index = b->step == STEER_STEP_WRITE_MAX_SPEED ? 0x6080 : 0x6081;
        b->width = 4;
        value = b->step == STEER_STEP_WRITE_MAX_SPEED ? VEHICLE_STEERING_PROFILE_MAX_RPM : b->profile_rpm;
        if (b->index == 0x6081) b->speed_write_rpm = (uint16_t)value;
        break;
    case STEER_STEP_READ_MAX_SPEED:
    case STEER_STEP_READ_PROFILE_SPEED:
    case STEER_STEP_READ_PROFILE_SPEED_ACTIVE:
        b->index = b->step == STEER_STEP_READ_MAX_SPEED ? 0x6080 : 0x6081;
        b->width = 4;
        b->read = 1;
        b->expected = b->index == 0x6080 ? VEHICLE_STEERING_PROFILE_MAX_RPM : b->speed_write_rpm;
        break;
    case STEER_STEP_HOLD_POSITION:
        b->index = 0x607A;
        b->width = 4;
        value = b->hold;
        break;
    case STEER_STEP_SHUTDOWN:
    case STEER_STEP_SWITCH_ON:
    case STEER_STEP_ENABLE:
        b->index = 0x6040;
        value = b->step == STEER_STEP_SHUTDOWN ? 6 : b->step == STEER_STEP_SWITCH_ON ? 7 : 15;
        break;
    case STEER_STEP_READ_READY:
    case STEER_STEP_READ_SWITCHED:
    case STEER_STEP_READ_ENABLED:
        b->index = 0x6041;
        b->read = 1;
        b->expected = b->step == STEER_STEP_READ_READY      ? 0x21
                      : b->step == STEER_STEP_READ_SWITCHED ? 0x23
                                                            : 0x27;
        break;
    case STEER_STEP_TARGET:
        b->index = 0x607A;
        b->width = 4;
        value = b->desired;
        b->applied = value;
        b->target_pending = 0U;
        break;
    case STEER_STEP_TRIGGER:
    case STEER_STEP_CLEAR_TRIGGER:
        b->index = 0x6040;
        /* Vendor PP control bit 5 replaces the active set-point immediately.
           Queued positioning (0x1F) delays boundary retreat and return-to-center. */
        value = b->step == STEER_STEP_TRIGGER ? 0x3F : 0x2F;
        if (b->step == STEER_STEP_TRIGGER) b->last_trigger_ms = now;
        break;
    case STEER_STEP_STOP:
        b->index = 0x6040;
        value = 6;
        break;
    case STEER_STEP_READ_DISABLED:
        b->index = 0x6041;
        b->read = 1;
        break;
    case STEER_STEP_WRITE_FIRST_LIMIT:
    case STEER_STEP_READ_FIRST_LIMIT:
    case STEER_STEP_WRITE_SECOND_LIMIT:
    case STEER_STEP_READ_SECOND_LIMIT:
        b->index = ((b->step < STEER_STEP_WRITE_SECOND_LIMIT) == b->upper_first) ? 0x2019 : 0x201A;
        b->width = 4;
        b->read = b->step & 1;
        value = b->index == 0x2019 ? b->maximum : b->minimum;
        b->expected = value;
        break;
    default:
        fail(b, 7U);
        return 0;
    }
    if (b->read)
        *f = PatrolCanopen_SdoRead(1, b->index, b->subindex);
    else if (b->width == 1)
        *f = PatrolCanopen_SdoWrite8(1, b->index, 0, (uint8_t)value);
    else if (b->width == 2)
        *f = PatrolCanopen_SdoWrite16(1, b->index, 0, (uint16_t)value);
    else
        *f = PatrolCanopen_SdoWrite32(1, b->index, 0, value);
    b->pending = 1;
    b->sent_ms = now;
    return 1;
}

// 校验并消费当前转向事务的驱动器响应。确认索引、长度、模式、状态字和写回值；按状态推进限位对齐及定位握手，不能把 ACK 当成真实转角到位。
uint8_t BenchSteering_OnFrame(BenchSteering *b, const PatrolCanFrame *f, uint32_t now)
{
    int32_t value;
    uint8_t width;
    /* Mapping was read back this session before enabling. Only a post-shutdown
       status can confirm disable; keep any in-flight SDO owned until drained. */
    if (f->id == 0x181 && f->dlc >= 2 && f->dlc <= 8 && b->tpdo_check == 2 &&
        b->phase == BENCH_STOPPING && b->step == STEER_STEP_READ_DISABLED &&
        !b->stop_confirmed && now - b->started_ms < BENCH_STOP_MS) {
        uint16_t status = (uint16_t)f->data[0] | (uint16_t)f->data[1] << 8;
        if (status & 8U) { fail(b, 9U); return 1; }
        if ((status & 0x6FU) == 0x21U || (status & 0x6FU) == 0x23U ||
            (status & 0x6FU) == 0x40U) {
            b->stop_confirmed = 1;
            b->stop_ms = now;
            if (!b->pending) b->step = STEER_STEP_STOP_COMPLETE;
        }
        return 1;
    }
    if (b->verify == VERIFY_DRAIN) {
        /* The read was abandoned; consume only its matching late response.
         * No new request is emitted until the absolute verification expires. */
        return (uint8_t)(f->id == 0x581U && f->dlc >= 4U && f->dlc <= 8U &&
                         f->data[1] == (uint8_t)b->index &&
                         f->data[2] == (uint8_t)(b->index >> 8) &&
                         f->data[3] == b->subindex);
    }
    if (!b->pending || f->id != 0x581 || f->dlc < 4 || f->dlc > 8 || f->data[1] != (uint8_t)b->index ||
        f->data[2] != (uint8_t)(b->index >> 8) || f->data[3] != b->subindex)
        return 0;
    if (b->verify) {
        if (now - b->stop_ms >= BENCH_WRITE_VERIFY_MS) {
            fail(b, 12U); return 1U;
        }
        if (b->pending && now - b->sent_ms >= BENCH_VERIFY_READ_MS) {
            b->pending = 0U;
            b->verify = VERIFY_DRAIN;
            return 1U;
        }
        if (f->data[0] == 0x80U) {
            if (f->dlc == 8U) fail(b, 12U);
            return 1U;
        }
        if (!PatrolCanopen_ParseSdoValue(f, 1U, b->index, 0U, &value, &width) || width != b->width) return 1U;
        b->pending = 0U;
        if (b->verify == VERIFY_STATUS || b->verify == VERIFY_ACK_LOW) {
            if ((value & 0x6FU) != 0x27U || (value & 8U)) { fail(b, 12U); return 1U; }
            if (b->verify == VERIFY_ACK_LOW) {
                if (!(value & 0x1000U)) {
                    b->pp_ack_low = 1U;
                    b->verify = 0U;
#if PATROL_T12_FOLLOW_ENABLED
                    /* 等待旧触发前的状态上传已收齐。取消后不可再据此发出旧触发。 */
                    if (b->stop_confirmed == 2U) cancel_queued_target(b);
#endif
                }
                return 1U; /* Poll a previous high ACK only within the absolute bound. */
            }
            if (b->step == STEER_STEP_TRIGGER && (!b->pp_ack_low || !(value & 0x1000U))) return 1U;
            if (b->step == STEER_STEP_CLEAR_TRIGGER && (value & 0x1000U)) return 1U;
            b->verify = VERIFY_MODE;
        } else if (b->verify == VERIFY_MODE) {
            if (value != 1) { fail(b, 12U); return 1U; }
            b->verify = VERIFY_TARGET;
        } else if (b->verify == VERIFY_TARGET) {
            int32_t target = b->applied == INT32_MIN ? b->hold : b->applied;
            if (value != target) { fail(b, 12U); return 1U; }
            if (b->step == STEER_STEP_TARGET) complete_step(b, now);
            else b->verify = VERIFY_OBJECT;
        } else {
            int32_t expected = b->step == STEER_STEP_WRITE_PROFILE_SPEED_ACTIVE ? b->speed_write_rpm :
                b->step == STEER_STEP_TRIGGER ? 0x3F : 0x2F;
            if (value != expected) { fail(b, 12U); return 1U; }
            complete_step(b, now);
        }
        return 1U;
    }
    if (motion_write(b) && now - b->sent_ms >= BENCH_WRITE_ACK_WAIT_MS && f->data[0] != 0x80U) {
        begin_verify(b, now);
        return 1U;
    }
    if (phase_expired(b, now)) return 1U;
    if (now - b->sent_ms >= BENCH_SDO_TIMEOUT_MS)
    {
        fail(b, 6U);
        return 1;
    }
    if (f->data[0] == 0x80)
    {
        if (f->dlc == 8)
            fail(b, (uint32_t)f->data[4] | (uint32_t)f->data[5] << 8 | (uint32_t)f->data[6] << 16 |
                        (uint32_t)f->data[7] << 24);
        return 1;
    }
    if (b->read)
    {
        if (!PatrolCanopen_ParseSdoValue(f, 1, b->index, b->subindex, &value, &width) || width != b->width)
            return 1;
        if (b->step == STEER_STEP_WRITE_MODE && b->tpdo_check < 2U) {
            /* bit 30 only declares RTR policy; bit 31 must remain enabled. */
            uint32_t actual = (uint32_t)value;
            if (b->tpdo_check == 0U) actual &= ~0x40000000UL;
            if (actual != (uint32_t)b->expected) { fail(b, 10U); return 1; }
            b->tpdo_check++;
            b->pending = 0;
            return 1;
        }
        if (b->step == STEER_STEP_READ_MINIMUM)
            b->previous_minimum = value;
        else if (b->step == STEER_STEP_READ_MAXIMUM)
        {
            int32_t envelope_low, envelope_high;
            if (b->preserve_limits)
            {
                if (b->previous_minimum >= value || b->hold < b->previous_minimum || b->hold > value)
                {
                    fail(b, 8U);
                    return 1;
                }
                b->minimum = b->previous_minimum;
                b->maximum = value;
                b->limits_aligned = 1U;
                b->cached_minimum = b->minimum;
                b->cached_maximum = b->maximum;
                b->pending = 0;
                b->step = STEER_STEP_WRITE_MODE;
                return 1;
            }
            /* A driver with both RAM limits at zero has no usable envelope.
             * Normal arming already requires a calibrated, stationary runtime
             * coordinate and fresh cross-checked feedback. Bootstrap that one
             * known empty pair through the same bounded write/readback path.
             * Commissioning above must continue to preserve existing limits;
             * an uncalibrated provisional origin cannot define new limits.
             * Cached limits below still reject an unexpected live epoch loss. */
            if ((b->previous_minimum >= value &&
                 (b->previous_minimum != 0 || value != 0)) ||
                !SteeringAngle_ToControllerCount(-BENCH_STEERING_ENVELOPE_MDEG, b->center,
                                                 VEHICLE_STEERING_COUNTS_MILLI, VEHICLE_STEERING_DIRECTION,
                                                 INT32_MIN, INT32_MAX, &envelope_low) ||
                !SteeringAngle_ToControllerCount(BENCH_STEERING_ENVELOPE_MDEG, b->center,
                                                 VEHICLE_STEERING_COUNTS_MILLI, VEHICLE_STEERING_DIRECTION,
                                                 INT32_MIN, INT32_MAX, &envelope_high))
            {
                fail(b, 8U);
                return 1;
            }
            if (b->limits_aligned)
            {
                if (b->previous_minimum != b->cached_minimum || value != b->cached_maximum)
                {
                    fail(b, 8U);
                    return 1;
                }
                b->minimum = b->cached_minimum;
                b->maximum = b->cached_maximum;
            }
            else
            {
                /* The old controller limits are historical settings. This RAM-armed
                   bench capability applies the product test envelope for this power epoch. */
                b->minimum = envelope_low;
                b->maximum = envelope_high;
            }
            if (b->minimum >= b->maximum || b->hold < b->minimum || b->hold > b->maximum ||
                b->desired < b->minimum || b->desired > b->maximum)
            {
                fail(b, 8U);
                return 1;
            }
            if (!b->limits_aligned)
            {
                b->upper_first = b->minimum >= value;
                b->pending = 0;
                b->step = STEER_STEP_WRITE_FIRST_LIMIT;
                return 1;
            }
        }
        else if (b->index == 0x6041)
        {
            uint16_t state = (uint16_t)value & 0x6F;
            if ((value & 8) || (b->step == STEER_STEP_READ_DISABLED ? (!b->stop_confirmed && state == 0x27) : state != b->expected))
            {
                if (value & 8)
                    fail(b, 9U);
                else
                    b->pending = 0; /* Poll state again; bounded by prepare/stop deadline. */
                return 1;
            }
        }
        else if (value != b->expected)
        {
            fail(b, 10U);
            return 1;
        }
    }
    else if (f->data[0] != 0x60)
        return 1;
    complete_step(b, now);
    return 1;
}

uint8_t BenchSteering_ShutdownReady(const BenchSteering *b)
{
    return b->phase == BENCH_STOPPING && b->step == STEER_STEP_STOP && !b->pending;
}

// 查询转向停止过程是否已取得撤使能确认。用于运行层区分等待驱动器确认与最后完成步骤，避免提前释放执行器归属。
uint8_t BenchSteering_StopFinishReady(const BenchSteering *b)
{
    return b->phase == BENCH_STOPPING && b->step == STEER_STEP_STOP_COMPLETE && !b->pending;
}
