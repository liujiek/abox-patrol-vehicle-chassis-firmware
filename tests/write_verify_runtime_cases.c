#define CENTER_HOST_REAL_DIAGNOSTICS
#define CENTER_HOST_REAL_CONTROL
#define FAULT_STOP_REAL_REMOTE
#define FAULT_STOP_CUSTOM_TRANSPORT
#if PATROL_T12_FOLLOW_ENABLED
#define FAULT_STOP_CUSTOM_LOCKS
#endif
#include "center_runtime_stubs.h"
#include "patrol_phy_remote.h"
#include "time_base.h"

// 本地遥控测试只使用单调毫秒，不创建网络时间授权或真实输出。
uint32_t HAL_GetTick(void) { return mock_now; }
// 不为本地模拟创造受信 UTC。
ABoxClockSnapshot TimeBase_GetSnapshot(void) { ABoxClockSnapshot s = {0}; return s; }
// 只提供链接所需的时间格式接口，不访问真实系统时钟。
uint8_t TimeBase_FormatUtcMs(char* output, uint16_t size)
{ return (uint8_t)(snprintf(output, size, "0") > 0); }
// 测试输出端口可用性，与真实接触器状态无关。
uint8_t VehiclePowerOutput_IsAvailable(void) { return 1U; }

typedef struct { PatrolCanFrame frame; uint32_t at; } Sent;
static Sent frames[3000];
static unsigned count, handled, triggers, dropped;
static int32_t target, profile, max_speed, wheel[2], trigger_targets[20], measured_position;
enum { LIMIT_COUNTS = 82679 }; /* 30.5 degrees at 2710.8 counts per degree. */
static uint8_t prepare_reads[2];
static const int32_t* measured_rpm;
static uint32_t encoder_count, steering_disable_at;
static uint16_t control_word[2], drop_index;
static uint8_t enabled[2], capacity, drop_node, omit_write, lose_verify_read, stuck_ack;
static uint8_t ack, bad_readback;
static uint8_t filter_value, wrong_mode, bad_width;
static int32_t drop_value;
static uint8_t drop_diagnostic_read, dropped_read;

// 模拟生产 Runtime 的邮箱提交；核验期间只能读，安全停机可以独立提交 shutdown/零速。
void PatrolRuntimePort_AbortCanTx(void) {}
// 只读模拟邮箱剩余容量。
uint8_t PatrolRuntimePort_CanTxReady(void) { return capacity != 0U; }
// 捕获真正提交的帧，区分排队目标与已发送目标。
uint8_t PatrolRuntimePort_SendCan(const PatrolCanFrame* f)
{
    assert(capacity && count < sizeof(frames)/sizeof(frames[0]));
    if (g_motion.bench.verify || g_motion.drive.verify) assert(f->data[0] == 0x40U);
    frames[count++] = (Sent){*f, mock_now};
    --capacity;
    return 1U;
}

// 把驱动器模拟值编码成真实宽度 SDO 响应；状态字使用现场 DLC6，不以写 ACK 代替状态确认。
static void upload_reply(PatrolCanFrame f, uint32_t now, int32_t value, uint8_t width)
{
    f.id -= 0x80U;
    f.data[0] = width == 1U ? 0x4FU : width == 2U ? 0x4BU : 0x43U;
    f.dlc = 4U + width;
    for (unsigned i = 0U; i < 4U; ++i) f.data[4U+i] = (uint8_t)((uint32_t)value >> (8U*i));
    PatrolRuntime_OnCanFrame(&f, now);
}

// 驱动器模拟可以独立丢 ACK、丢整个写入或丢核验响应，区分“已执行但没应答”和“从未执行”。
static void respond(void)
{
    unsigned end = count;
    while (handled < end) {
        PatrolCanFrame f = frames[handled++].frame;
        if (f.id == 0U) continue;
        uint8_t node = (uint8_t)(f.id - 0x600U);
        uint16_t index = f.data[1] | (uint16_t)f.data[2] << 8;
        assert(node == 1U || node == 2U);
        if (f.data[0] == 0x40U) {
            if (drop_diagnostic_read && !dropped_read && node == 1U && index == 0x6064U &&
                !g_motion.bench.verify && !g_motion.drive.verify) { dropped_read = 1U; continue; }
            if (lose_verify_read && (g_motion.bench.verify || g_motion.drive.verify)) continue;
            int32_t value = 0;
            uint8_t width = 4U;
            if (index == 0x6041U) {
                width = 2U;
                if (node == 1U && steering_disable_at && mock_now >= steering_disable_at &&
                    control_word[0] == 6U) enabled[0] = 0U;
                const uint16_t word = control_word[node-1U];
                value = node == 1U ? (enabled[0] ? 0x2237 : word == 7U ? 0x2233 : 0x2231) :
                    (enabled[1] ? 0x37 : word == 7U ? 0x13 : 0x1011);
                /* Only executor-owned uploads count toward the three handshake checks. */
                if (node == 1U ? g_motion.bench.phase == BENCH_PREPARING && g_motion.bench.pending :
                                 g_motion.drive.phase == BENCH_PREPARING && g_motion.drive.pending) {
                    static const uint16_t sequence[] = {6U, 7U, 15U};
                    uint8_t* step = &prepare_reads[node-1U];
                    assert(*step < 3U && word == sequence[*step]);
                    ++*step;
                }
                if (node == 1U && (ack || stuck_ack)) value |= 0x1000;
            } else if (index == 0x6061U) { width = 1U; value = wrong_mode ? 0 : node == 1U ? 1 : 3; }
            else if (index == 0x201AU) value = -LIMIT_COUNTS;
            else if (index == 0x2019U) value = LIMIT_COUNTS;
            else if (index == 0x1800U && f.data[3] == 1U) value = 0x181;
            else if (index == 0x1A00U && f.data[3] == 1U) value = 0x60410010;
            else if (index == 0x6080U) value = max_speed;
            else if (index == 0x6040U) { width = 2U; value = control_word[node-1U]; }
            else if (index == 0x607AU) value = target + (bad_readback && g_motion.bench.verify ? 1 : 0);
            else if (index == 0x6081U) value = profile;
            else if (index == 0x6064U) value = measured_position;
            else if (index == 0x60FFU) value = wheel[0];
            else if (index == 0x68FFU) value = wheel[1];
            else if (index == 0x6069U || index == 0x6869U)
                value = enabled[1] ? measured_rpm[index == 0x6869U] : 0;
            else if (index >= 0x2000U && index <= 0x2006U) width = 2U;
            if (bad_width && (g_motion.bench.verify || g_motion.drive.verify)) width = width == 4U ? 2U : 4U;
            upload_reply(f, mock_now + 1U, value, width);
            continue;
        }
        int32_t value = (int32_t)((uint32_t)f.data[4] | (uint32_t)f.data[5] << 8 |
            (uint32_t)f.data[6] << 16 | (uint32_t)f.data[7] << 24);
        uint8_t drop = !dropped && node == drop_node && index == drop_index && (!filter_value || value == drop_value);
        if (!drop || !omit_write) {
            if (index == 0x6040U) {
                control_word[node-1U] = (uint16_t)value;
                if (value == 6 && (node != 1U || !steering_disable_at)) enabled[node-1U] = 0U;
                if (value == 15) enabled[node-1U] = 1U;
                if (node == 1U && value == 0x3F) {
                    assert(!ack && triggers < sizeof(trigger_targets)/sizeof(trigger_targets[0]));
                    trigger_targets[triggers++] = target;
                    ack = 1U;
                }
                if (node == 1U && value == 0x2F) ack = 0U;
            } else if (index == 0x6060U) assert(value == (node == 1U ? 1 : 3));
#if PATROL_T12_FOLLOW_ENABLED
            else if (index == 0x201AU || index == 0x2019U) {
                assert(node == 1U && g_motion.bench.phase == BENCH_PREPARING);
                assert(value == (index == 0x201AU ? -LIMIT_COUNTS : LIMIT_COUNTS));
            }
#endif
            else if (index == 0x6080U) max_speed = value;
            else if (index == 0x607AU) target = value;
            else if (index == 0x6081U) profile = value;
            else if (index == 0x60FFU) wheel[0] = value;
            else if (index == 0x68FFU) wheel[1] = value;
            else assert(0);
        }
        if (drop) { ++dropped; continue; }
        f.id -= 0x80U; f.data[0] = 0x60U; f.dlc = 8U;
        memset(f.data+4, 0, 4);
        PatrolRuntime_OnCanFrame(&f, mock_now + 1U);
    }
}

// 使用真实诊断、控制仲裁、Runtime 和双执行器；仅 CAN/时钟/配置端口模拟，不把主机结果当作实车验收。
static void fixture(void)
{
    memset(&g_motion, 0, sizeof(g_motion));
    memset(&mock_config, 0, sizeof(mock_config));
    count = handled = triggers = dropped = 0U;
    max_speed = prepare_reads[0] = prepare_reads[1] = 0U;
    drop_node = omit_write = lose_verify_read = stuck_ack = ack = bad_readback = 0U;
    filter_value = wrong_mode = bad_width = 0U; drop_value = 0;
    drop_diagnostic_read = dropped_read = 0U;
    drop_index = 0U; mock_now = 1000U; mock_power = mock_profile_ready = 1U;
    mock_ota = mock_bus_off = 0U; capacity = 3U;
    target = measured_position = 0; profile = 180; wheel[0] = 300; wheel[1] = -300;
    measured_rpm = wheel; encoder_count = steering_disable_at = 0U;
    enabled[0] = enabled[1] = 1U; control_word[0] = 0x2FU; control_word[1] = 0x0FU;
    mock_config.calibrated = 1U;
    mock_config.steering_counts_per_degree_milli = VEHICLE_STEERING_COUNTS_MILLI;
    mock_config.absolute_counts_per_degree_milli = VEHICLE_ABSOLUTE_COUNTS_MILLI;
    mock_config.steering_direction = mock_config.absolute_direction = 1;
    PatrolRuntime_Init(); RemoteService_Init();
    PatrolDiagnostics* d = &g_motion.diagnostics;
    d->steering_heartbeat_seen = d->drive_heartbeat_seen = 1U;
    d->steering_heartbeat_state = 5U; d->drive_heartbeat_state = 0x7FU;
    d->steering_heartbeat_ms = d->drive_heartbeat_ms = mock_now;
    d->steering_status_word = 0x2237U; d->drive_status_word = 0x37U;
    d->steering_status_ms = d->drive_status_ms = mock_now;
    d->steering_position_seen = d->left_rpm_seen = d->right_rpm_seen = d->encoder_seen = 1U;
    d->steering_position_ms = d->left_rpm_ms = d->right_rpm_ms = d->encoder_ms = mock_now;
    d->encoder_config_valid = 1U;
    d->left_actual_rpm = 300; d->right_actual_rpm = -300;
    g_motion.coordinate.valid = 1U;
    assert(BenchSteering_Start(&g_motion.bench, 0, 0, 0, 30000U, mock_now));
    g_motion.bench.limits_aligned = 1U;
    g_motion.bench.cached_minimum = g_motion.bench.minimum = -LIMIT_COUNTS;
    g_motion.bench.cached_maximum = g_motion.bench.maximum = LIMIT_COUNTS;
    g_motion.bench.phase = BENCH_ACTIVE; g_motion.bench.step = 16U; g_motion.bench.applied = 0;
    g_motion.bench.applied_profile_rpm = 180U;
    g_motion.drive.phase = BENCH_ACTIVE; g_motion.drive.step = 12U;
    g_motion.drive.applied = g_motion.drive.writing = 300; g_motion.drive.direction = 1;
    g_motion.drive.applied_left = g_motion.drive.applied_right = 300;
    PatrolRuntime_UpdateFeedback(mock_now);
    assert(ChassisControl_SafetyReady(RemoteService_State(), mock_now));
    assert(RemoteService_ApplyLocal("acquire","verify-test",1U,1000U,300,0,mock_now));
}

// 连续接收在线和编码器采样，其他状态和轮速必须通过真实诊断 SDO 更新，不能直接为待测门禁续期。
static void tick(uint32_t now)
{
    mock_now = now; capacity = 3U;
    PatrolCanFrame heartbeat = {0}; heartbeat.dlc = 1U; heartbeat.id = 0x701U; heartbeat.data[0] = 5U;
    PatrolRuntime_OnCanFrame(&heartbeat, now);
    heartbeat.id = 0x702U; heartbeat.data[0] = 0x7FU;
    PatrolRuntime_OnCanFrame(&heartbeat, now);
    PatrolDiagnostics_OnEncoderCount(&g_motion.diagnostics, encoder_count, now);
    PatrolRuntime_Tick(); respond();
    RemoteService_SafetyTick(now + 1U);
}

// 在模拟遥控仍持续输入时核对最新目标取代待执行旧值；seq 仍走真实 RemoteService/ChassisControl 仲裁。
static void request(uint32_t seq, int16_t rpm, int32_t angle)
{
    assert(RemoteService_ApplyLocal("renew","verify-test",seq,1000U,rpm,angle,mock_now));
}

// 统计特定运动写入的实际提交次数，用以证明丢 ACK 的运动写入没有被重放。
static unsigned writes(uint8_t node, uint16_t index, int32_t value)
{
    unsigned total = 0U;
    for (unsigned i = 0U; i < count; ++i) {
        const PatrolCanFrame* f = &frames[i].frame;
        uint16_t key = f->data[1] | (uint16_t)f->data[2] << 8;
        int32_t sent = (int32_t)((uint32_t)f->data[4] | (uint32_t)f->data[5] << 8 |
            (uint32_t)f->data[6] << 16 | (uint32_t)f->data[7] << 24);
        if (f->id == 0x600U+node && key == index && f->data[0] != 0x40U && sent == value) ++total;
    }
    return total;
}

// 使用真实 T12 接收路径，持续发送摇杆帧以检查关 A 后和停车中再次开 A 时都不恢复目标。
static void handset(uint8_t a, uint8_t steering, uint8_t throttle)
{
    PatrolCanFrame toggle = {PATROL_PHY_REMOTE_SWITCH_ID, 8, {0}};
    PatrolCanFrame stick = {PATROL_PHY_REMOTE_JOYSTICK_ID, 8, {steering, 0, 0, 0, throttle, 0}};
    toggle.data[2] = a;
    assert(PatrolPhyRemote_OnFrame(&toggle, mock_now, mock_now));
    assert(PatrolPhyRemote_OnFrame(&stick, mock_now, mock_now));
    PatrolPhyRemote_Tick(mock_now, 1U);
}

static const ChassisControl* release_handset(uint8_t steering, uint8_t throttle)
{
    const ChassisControl* c = RemoteService_State();
    RemoteService_Revoke();
    PatrolPhyRemote_Init();
    handset(2U, steering, throttle);
    assert(c->session_active && c->enable_request);
    assert((!steering || c->target_steering_mdeg) && (!throttle || c->target_rpm));
    handset(0U, steering, throttle);
    assert(c->stop_reason == CHASSIS_STOP_EXPLICIT && !c->enable_request && !c->session_active);
    return c;
}

// 行走目标归零后右轮仍在滑行。转向撤使能的延迟为模拟值，不代表现场实际退出使能的时刻。
static void test_normal_dual_stop(uint8_t early_on, uint32_t steering_delay_ms)
{
    static const int32_t coasting[2] = {20, -21}, slow[2] = {20, -20};
    fixture();
    PatrolDiagnostics* d = &g_motion.diagnostics;
    assert(SteeringAngle_ToControllerCount(5000, 0, VEHICLE_STEERING_COUNTS_MILLI, 1,
        -82680, 82680, &measured_position));
    d->steering_position_count = measured_position;
    encoder_count = d->encoder_count = 276U;
    measured_rpm = coasting;
    const uint32_t stop_at = mock_now + 10U;
    steering_disable_at = stop_at + steering_delay_ms;
    g_motion.drive_turn = early_on; /* Both previous owner orders must lead with the zero pair. */
    const ChassisControl* c = release_handset(90U, 68U);
    uint8_t pairs = 0U;
    uint32_t left_ms = 0U, right_ms = 0U;
    for (uint32_t t = stop_at; t <= 8000U; t += 10U) {
        if (t == 1270U) measured_rpm = slow;
        tick(t);
        if (t % 40U == 0U) handset(early_on && t >= 1120U && t < 2200U ? 2U : 0U, 90U, 68U);
        assert(mock_power && !c->fault_pending && !c->fault_latched);
        assert(!c->session_active && !c->enable_request && c->auto_center_inhibited);
        assert(!g_motion.auto_center.requested && !g_motion.auto_center.failed && !triggers);
        if (t == 1010U) {
            assert(count == 1U && writes(2U, 0x60FFU, 0) == 1U);
            assert(!g_motion.drive.pending && !g_motion.drive.zero_ms && !wheel[0] && wheel[1]);
        } else if (t == 1020U) {
            assert(count == 2U && writes(2U, 0x68FFU, 0) == 1U);
            assert(!g_motion.drive.pending && g_motion.drive.zero_ms == t + 1U && !wheel[1]);
        } else if (t == 1030U) {
            assert(count == 3U && writes(1U, 0x6040U, 6) == 1U);
            assert(!g_motion.bench.pending && !g_motion.drive.confirmations);
            assert(g_motion.bench.stop_ms == stop_at && g_motion.drive.started_ms == stop_at);
        } else if (t == 1190U) {
            assert(enabled[0] && g_motion.bench.phase == BENCH_STOPPING);
            assert(writes(2U, 0x60FFU, 0) == 1U && writes(2U, 0x68FFU, 0) == 1U);
            assert(d->left_rpm_ms > g_motion.drive.zero_ms && d->right_rpm_ms > g_motion.drive.zero_ms);
            assert(d->left_actual_rpm == 20 && d->right_actual_rpm == -21);
        }
        if (t < steering_disable_at) {
            assert(enabled[0] && d->steering_status_word == 0x2237U);
            assert(g_motion.bench.phase == BENCH_STOPPING && g_motion.bench.stop_ms == stop_at);
        }
        if (t == stop_at + 650U && t < steering_disable_at)
            assert(g_motion.drive.phase == BENCH_IDLE && !enabled[1] && pairs == 3U);
        if (t == steering_disable_at + 100U)
            assert(g_motion.bench.phase == BENCH_IDLE && !enabled[0]);
        if (t < 1270U) assert(!g_motion.drive.confirmations && enabled[1]);
        if (g_motion.drive.confirmations != pairs) {
            assert(g_motion.drive.confirmations == pairs + 1U);
            assert(g_motion.drive.left_ms > left_ms && g_motion.drive.right_ms > right_ms);
            left_ms = g_motion.drive.left_ms;
            right_ms = g_motion.drive.right_ms;
            ++pairs;
        }
        if (pairs < 3U) assert(enabled[1] && !writes(2U, 0x6040U, 6));
    }
    assert(pairs == 3U && writes(2U, 0x6040U, 6) == 1U);
    assert(!enabled[0] && !enabled[1] && !wheel[0] && !wheel[1]);
    assert(g_motion.bench.phase == BENCH_IDLE && g_motion.drive.phase == BENCH_IDLE);
    assert(c->feedback.steering_actual_mdeg > 4900 && c->feedback.encoder_actual_mdeg > 4900);
    assert(PatrolRuntime_MaintenanceReady());
    for (uint32_t t = 8010U; t <= 9200U; t += 10U) {
        tick(t);
        if (t % 40U == 0U) handset(2U, 0U, 0U);
        assert(mock_power && !c->fault_pending && !c->fault_latched);
        if (t >= 8040U) assert(c->session_active && c->enable_request);
        assert(!c->target_rpm && !c->target_steering_mdeg && !wheel[0] && !wheel[1]);
    }
    assert(g_motion.bench.phase == BENCH_ACTIVE && g_motion.drive.phase == BENCH_ACTIVE);
    assert(g_motion.bench.tpdo_check == 2U && g_motion.bench.limits_aligned);
    for (uint8_t node = 1U; node <= 2U; ++node) {
        assert(prepare_reads[node-1U] == 3U && enabled[node-1U]);
        assert(writes(node, 0x6040U, 6) == 2U); /* Stop and prepare. */
        assert(writes(node, 0x6040U, 7) == 1U && writes(node, 0x6040U, 15) == 1U);
    }
    assert(writes(2U, 0x60FFU, 0) == 2U && writes(2U, 0x68FFU, 0) == 2U);
    for (uint32_t t = 9210U; t <= 9500U; t += 10U) {
        tick(t);
        if (t % 40U == 0U) handset(2U, 45U, 90U);
    }
    assert(c->target_rpm == 400 && c->target_steering_mdeg == 2500);
    assert(wheel[0] == 400 && wheel[1] == -360); /* 5 degree feedback reduces the right wheel. */
    assert(triggers == 2U && trigger_targets[0] == 0 && trigger_targets[1] == 6777);
    printf("PASS T12 left zero, right zero, steering shutdown, verified re-enable, delay=%lu ms early ON=%u\n",
        (unsigned long)steering_delay_ms, early_on);
}

// 零速写丢应答不能启动三组停车确认。200 ms 事务超时后由故障停机接管两个节点。
static void test_handset_zero_ack_loss(uint16_t index)
{
    fixture();
    const uint32_t lost_at = index == 0x60FFU ? 1010U : 1020U;
    const uint32_t deadline = lost_at + 200U;
    drop_node = 2U;
    drop_index = index;
    const ChassisControl* c = release_handset(0U, 68U);
    for (uint32_t t = 1010U; t <= 1600U; t += 10U) {
        tick(t);
        assert(!c->session_active && !c->enable_request && !c->target_rpm);
        assert(!g_motion.drive.confirmations && !g_motion.drive.zero_ms);
        if (t >= lost_at && t < deadline) {
            assert(dropped == 1U && g_motion.drive.pending && !g_motion.drive.verify);
            assert(writes(2U, index, 0) == 1U && !writes(2U, 0x6040U, 6));
            assert(!c->fault_pending && !c->fault_latched);
        } else if (t == deadline) {
            MotionFaultRecord fault;
            assert(c->fault_pending && PatrolRuntime_GetFault(&fault));
            assert(fault.at_ms == t && fault.drive_fault == 4U);
            assert(writes(1U, 0x6040U, 6) && writes(2U, 0x6040U, 6));
        }
    }
    assert(c->fault_latched && c->stop_reason == CHASSIS_STOP_EXECUTION_FAULT);
    assert(!mock_power && !enabled[0] && !enabled[1] && !wheel[0] && !wheel[1]);
    printf("PASS T12 zero ACK loss 0x%04X: no stop confirmation, both axes fault stopped\n", index);
}

// 右轮始终未达到低速阈值。转向可以先完成，行走的 5 秒期限不得从右零速 ACK 重新起算。
static void test_handset_coasting_timeout(void)
{
    static const int32_t coasting[] = {20, -21};
    fixture();
    measured_rpm = coasting;
    const uint32_t stop_at = mock_now + 10U;
    const uint32_t deadline = stop_at + 5000U;
    const ChassisControl* c = release_handset(0U, 68U);
    for (uint32_t t = stop_at; t < deadline; t += 10U) {
        tick(t);
        assert(!c->fault_pending && !c->fault_latched && !g_motion.drive.confirmations);
        assert(g_motion.drive.phase == BENCH_STOPPING && enabled[1]);
    }
    assert(g_motion.bench.phase == BENCH_IDLE && !enabled[0] && !writes(2U, 0x6040U, 6));
    tick(deadline);
    MotionFaultRecord fault;
    assert(c->fault_pending && PatrolRuntime_GetFault(&fault));
    assert(fault.at_ms == deadline && fault.drive_fault == 6U);
    assert(fault.left_rpm == 20 && fault.right_rpm == -21);
    for (uint32_t t = deadline + 10U; t <= deadline + 200U; t += 10U) tick(t);
    assert(c->fault_latched && !mock_power && !enabled[1]);
    puts("PASS T12 coasting: steering disabled, drive faults at 5000 ms from stop");
}

// 模拟转向持续返回 0x2237 至停车 5000 ms 期限。故障停机最终撤使能也不能自行解除锁存。
static void test_handset_disable_timeout(void)
{
    fixture();
    const uint32_t stop_at = mock_now + 10U;
    const uint32_t deadline = stop_at + 5000U;
    steering_disable_at = deadline + 160U;
    const ChassisControl* c = release_handset(0U, 0U);
    for (uint32_t t = stop_at; t <= 8000U; t += 10U) {
        tick(t);
        if (t % 40U == 0U) handset(0U, 0U, 0U);
        if (t < deadline) assert(!c->fault_pending && !c->fault_latched);
        if (t == deadline) {
            MotionFaultRecord fault;
            assert(c->fault_pending && PatrolRuntime_GetFault(&fault));
            assert(fault.at_ms == t && fault.reason == CHASSIS_STOP_EXPLICIT && !fault.gates);
            assert(fault.bench_step == 22U && fault.bench_fault == 3U);
            assert(fault.steer_sw == 0x2237U && enabled[0]);
            assert(fault.drive_phase == BENCH_IDLE && !fault.drive_fault && fault.drive_sw == 0x1011U);
            assert(!fault.left_rpm && !fault.right_rpm && g_motion.drive.confirmations == 3U);
        }
    }
    assert(c->fault_latched && c->stop_reason == CHASSIS_STOP_EXECUTION_FAULT);
    assert(!mock_power && !enabled[0] && !enabled[1]);
    for (uint32_t t = 8010U; t <= 8800U; t += 10U) {
        tick(t);
        if (t % 40U == 0U) handset(2U, 90U, 68U);
        assert(c->fault_latched && !c->enable_request && !c->session_active && !mock_power);
    }
    assert(!writes(1U, 0x6040U, 15) && !writes(2U, 0x6040U, 15));
    puts("PASS T12 timeout: late disable confirmation and fresh A cannot clear the fault");
}

// 已执行的目标/触发/清触发丢 ACK 后，通过状态、模式、目标和控制字核验恢复；原始触发最多一次。
static void test_steering_lost_ack(uint16_t index, int32_t value)
{
    fixture(); drop_node = 1U; drop_index = index;
    if (index == 0x6040U) { filter_value = 1U; drop_value = value; }
    request(2U,300,4000);
    for (uint32_t t=1010U; t<1600U; t+=10U) tick(t);
    assert(dropped == 1U && !RemoteService_State()->fault_latched && !RemoteService_State()->fault_pending);
    assert(triggers == 1U && writes(1U,0x6040U,0x3F) == 1U && ack == 0U);
    assert(g_motion.bench.phase == BENCH_ACTIVE && !g_motion.bench.verify);
    printf("PASS steering missing ACK 0x%04X: read-only proof; no trigger replay\n", index);
}

// 核验中的目标先完成本轮触发；期间收到的唯一最新目标在随后一轮执行，不补发中间值。
static void test_latest_steering(void)
{
    fixture(); drop_node = 1U; drop_index = 0x607AU;
    request(2U,300,4000); uint8_t changed = 0U;
    for (uint32_t t=1010U; t<1600U; t+=10U) {
        tick(t);
        if (!changed && dropped && g_motion.bench.verify && g_motion.bench.verify != 5U) {
            request(3U,300,8000); changed = 1U;
        }
    }
    int32_t latest;
    assert(SteeringAngle_ToControllerCount(8000,0,VEHICLE_STEERING_COUNTS_MILLI,1,-82680,82680,&latest));
    assert(changed && dropped && triggers == 2U);
    assert(trigger_targets[0] != latest && trigger_targets[1] == latest);
    assert(!RemoteService_State()->fault_latched && target == latest);
    puts("PASS committed steering goal completes before the single latest target runs");
}

// 行走左右目标分别丢 ACK，必须核对完整目标对和驱动状态；核验后采用最新遥控速度。
static void test_drive_lost_ack(uint16_t index)
{
    fixture(); drop_node = 2U; drop_index = index;
    request(2U,600,0); uint8_t changed = 0U;
    for (uint32_t t=1010U; t<1600U; t+=10U) {
        tick(t);
        if (!changed && g_motion.drive.verify) { request(3U,400,0); changed = 1U; }
    }
    assert(changed && dropped && !RemoteService_State()->fault_latched);
    assert(wheel[0] == 400 && wheel[1] == -400 && g_motion.drive.applied == 400);
    assert(writes(2U,index,index == 0x60FFU ? 600 : -600) == 1U);
    if (index == 0x60FFU) assert(!writes(2U,0x68FFU,-600));
    printf("PASS drive missing ACK 0x%04X: full pair verified; latest speed only\n", index);
}

// 真实 Runtime 使用实际电机转角而非摇杆目标；差速左/右写丢 ACK 均按冻结目标对核验。
static void test_differential_runtime(uint16_t lost_index, int turn)
{
    fixture(); drop_node = lost_index ? 2U : 0U; drop_index = lost_index;
    assert(SteeringAngle_ToControllerCount(turn*20000,0,VEHICLE_STEERING_COUNTS_MILLI,1,
        -82680,82680,&measured_position));
    g_motion.diagnostics.steering_position_count = measured_position;
    PatrolRuntime_UpdateFeedback(mock_now);
    /* Deliberately command the opposite steering angle to distinguish feedback from target. */
    request(2U,2000,-turn*20000);
    for (uint32_t t=1010U;t<1700U;t+=10U) tick(t);
    assert(!RemoteService_State()->fault_latched && !RemoteService_State()->fault_pending);
    assert(wheel[0]==(turn<0?1300:2000) && wheel[1]==(turn>0?-1300:-2000));
    assert(!g_motion.drive.verify && g_motion.drive.applied==2000);
    if (lost_index) {
        assert(dropped==1U);
        assert(writes(2U,0x60FFU,turn<0?1300:2000)==1U);
        assert(writes(2U,0x68FFU,turn>0?-1300:-2000)==1U);
    }
    printf("PASS actual-angle differential turn=%d lost ACK=0x%04X: frozen pair verified\n",turn,lost_index);
}

#if PATROL_T12_FOLLOW_ENABLED
/* 模拟 CANopen 选帧后、邮箱提交前由更高优先级的 T12 / 安全任务撤销目标。 */
static uint16_t cancel_before_send;
void PatrolRuntimePort_Enter(void) {}
void PatrolRuntimePort_Exit(void)
{
    uint16_t key = cancel_before_send;
    if (!key) return;
    if (key == 0x60FFU || key == 0x68FFU) {
        if (!g_motion.drive.pending || g_motion.drive.index != key || !g_motion.drive.writing) return;
    } else if (!g_motion.bench.pending || g_motion.bench.index != key) return;
    cancel_before_send = 0U;
    if (key == 0x6040U) handset(2U, 90U, 225U);
    else PatrolPhyRemote_OnFollowFix(NULL, mock_now, mock_now);
}

// 由真实 T12 路径申请会话。模拟定位和手柄输入，不直接向控制器写目标。
static void follow_start(void)
{
    RemoteService_Revoke();
    PatrolPhyRemote_Init();
    const PatrolCanFrame ab = {PATROL_PHY_REMOTE_SWITCH_ID, 8, {0, 0, 2, 2}};
    assert(PatrolPhyRemote_OnFrame(&ab, mock_now, mock_now));
    assert(RemoteService_State()->enable_request && !RemoteService_State()->target_rpm);
}

static void follow_sample(uint32_t now, const PatrolFollowFix* fix)
{
    const PatrolCanFrame ab = {PATROL_PHY_REMOTE_SWITCH_ID, 8, {0, 0, 2, 2}};
    const PatrolCanFrame stick = {PATROL_PHY_REMOTE_JOYSTICK_ID, 8, {180, 0, 0, 0, 45}};
    mock_now = now;
    assert(PatrolPhyRemote_OnFrame(&ab, now, now));
    PatrolPhyRemote_OnFollowFix(fix, now, now);
    assert(PatrolPhyRemote_OnFrame(&stick, now, now));
    PatrolPhyRemote_Tick(now, 1U);
}

static void test_follow_cancel_in_flight(void)
{
    static const uint16_t indices[] = {0x607A, 0x6041, 0x6040, 0x60FF, 0x68FF};
    const PatrolFollowFix far = {2, 3.5f, 30};
    for (unsigned i=0; i<sizeof(indices)/sizeof(indices[0]); ++i) {
        fixture();
        follow_start();
        cancel_before_send = indices[i];
        for (uint32_t t=1010; t<1500; t+=10) {
            if (cancel_before_send) follow_sample(t, &far);
            else if (indices[i] == 0x6040U) { mock_now=t; handset(2U, 90U, 225U); }
            else follow_sample(t, NULL);
            tick(t);
        }
        assert(!cancel_before_send && !ack && !wheel[0] && !wheel[1]);
        assert(!RemoteService_State()->fault_latched && !RemoteService_State()->fault_pending);
        if (indices[i] == 0x60FFU) assert(!writes(2, 0x60FF, 2000));
        else if (indices[i] == 0x68FFU) assert(!writes(2, 0x68FF, -2000));
        else {
            if (indices[i] == 0x607AU) assert(writes(1, 0x607A, 0) == 1U);
            for (unsigned j=0; j<triggers; ++j) assert(!trigger_targets[j]);
        }
    }
    /* 已送出的 3F 丢 ACK：保留只读核验，再清低触发并恢复保持角。 */
    fixture(); follow_start();
    drop_node=1U; drop_index=0x6040U; filter_value=1U; drop_value=0x3F;
    for (uint32_t t=1010; t<1610; t+=10) {
        follow_sample(t, dropped ? NULL : &far);
        tick(t);
    }
    assert(dropped && triggers==2U && trigger_targets[0] && !trigger_targets[1]);
    assert(!ack && !wheel[0] && !wheel[1] && !RemoteService_State()->fault_latched);
    puts("PASS follow: discard old writes before submit, preserve in-flight verification and clear trigger");
}

typedef struct {
    PatrolFollowFix fix;
    int32_t actual_mdeg, target_mdeg, rpm, left, right;
} FollowPair;

static void check_follow_pair(FollowPair pair)
{
    fixture();
    assert(SteeringAngle_ToControllerCount(pair.actual_mdeg, 0, VEHICLE_STEERING_COUNTS_MILLI,
                                           1, -82680, 82680, &measured_position));
    g_motion.diagnostics.steering_position_count = measured_position;
    PatrolRuntime_UpdateFeedback(mock_now);
    follow_start();
    for (uint32_t t = 1010U; t <= 2000U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, &pair.fix);
        tick(t);
    }
    assert(!RemoteService_State()->fault_latched && !RemoteService_State()->fault_pending);
    assert(RemoteService_State()->target_steering_mdeg == pair.target_mdeg);
    assert(RemoteService_State()->target_rpm == pair.rpm && g_motion.drive.applied == pair.rpm);
    assert(wheel[0] == pair.left && wheel[1] == pair.right);
    assert(writes(2U, 0x60FFU, pair.left) && writes(2U, 0x68FFU, pair.right));
}

// 跟随只给单一外轮基准。让模拟反馈暂时与目标相反，检查实际提交的转速和内轮方向。
static void test_follow_differential(void)
{
    static const FollowPair cases[] = {
        {{ 2.649f, 1.408f,  62},      0, -30000,  1000,  1000, -1000},
        {{-2.649f, 1.408f, -62},  -6000,  30000,  1000,   900, -1000},
        {{ 2.649f, 1.408f,  62},   6000, -30000,  1000,  1000,  -900},
        {{ 2.649f, 1.408f,  62}, -20000, -30000,  1000,   650, -1000},
        {{-2.649f, 1.408f, -62},  20000,  30000,  1000,  1000,  -650},
        /* 后退三档，每档均测两个方向。内轮乘比例后向零截断。 */
        {{0.24f, 0.32f, 36.87f},  20000, 24000, -1000, -1000,  650},
        {{0.30f, 0.40f, 36.87f},  -6000, 24000, -1000,  -900, 1000},
        {{0.48f, 0.64f, 36.87f}, -20000, 24000,  -667,  -433,  667},
        {{0.60f, 0.80f, 36.87f},   6000, 24000,  -667,  -667,  600},
        {{0.75f, 1.00f, 36.87f},  -6000, 24000,  -333,  -299,  333},
        {{0.84f, 1.12f, 36.87f},  20000, 24000,  -333,  -333,  216}
    };
    for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        FollowPair pair = cases[i];
        check_follow_pair(pair);
        if (pair.rpm >= 0) continue;
        pair.fix.x_m = -pair.fix.x_m;
        pair.fix.azimuth_deg = -pair.fix.azimuth_deg;
        pair.actual_mdeg = -pair.actual_mdeg;
        pair.target_mdeg = -pair.target_mdeg;
        /* 左右互换后还要变换右轮 0x68FF 的安装符号。 */
        pair.left = -cases[i].right;
        pair.right = -cases[i].left;
        check_follow_pair(pair);
    }
    puts("PASS follow: forward and three reverse speeds, both turns with 90%/65% inner wheel");
}

// 比较原始方位角，边界仍可行驶。超界先保角停车，再由双角反馈确认回中。
static void test_follow_bearing_limit(int sign, uint8_t mismatch)
{
    const PatrolFollowFix edge = {sign * 2.989f, 0.261f, sign * 85.0f};
    const PatrolFollowFix outside = {sign * 2.993f, 0.209f, sign * 86.0f};
    const int32_t coasting[] = {20, -21}, stopped[] = {20, -20};
    const ChassisControl* c = RemoteService_State();
    const PatrolDiagnostics* d = &g_motion.diagnostics;
    fixture();
    follow_start();
    /* 10° 电机角与 12° 编码器角恰好允许启动。再多一个编码器计数则必须拒绝。 */
    measured_position = 27108;
    encoder_count = 663U + mismatch;
    for (uint32_t t = 1010U; t <= 2000U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, &edge);
        tick(t);
    }
    assert(c->feedback.steering_actual_mdeg == 10000 && c->target_steering_mdeg == -sign * 30000);
    assert(c->target_rpm == 1000 && wheel[0] == 1000 && wheel[1] == -900);
    const unsigned left_zero = writes(2U, 0x60FFU, 0), right_zero = writes(2U, 0x68FFU, 0);
    const unsigned center_writes = writes(1U, 0x607AU, 0);
    uint32_t left_ms = 0U, right_ms = 0U;
    unsigned pairs = 0U;
    measured_rpm = coasting;
    /* 不发 0x10B，定位自身必须先撤销行走。 */
    mock_now = 2010U;
    PatrolPhyRemote_OnFollowFix(&outside, mock_now, mock_now);
    assert(!c->requested_rpm && !c->target_rpm && c->target_steering_mdeg == 10000);
    for (uint32_t t = 2010U; t <= 3100U; t += 10U) {
        if (t == 2410U) measured_rpm = stopped;
        /* 负角用例在滑行期间就返回 85°，不能提前恢复运动。 */
        if (t > 2010U && t % 20U == 10U)
            follow_sample(t, sign < 0 && t >= 2210U ? &edge : &outside);
        /* 只数双零写入应答后、当前 Tick 可见的左右两路新反馈。 */
        if (left_ms && pairs < 3U && d->left_rpm_ms > left_ms && d->right_rpm_ms > right_ms) {
            left_ms = d->left_rpm_ms;
            right_ms = d->right_rpm_ms;
            pairs = abs(d->left_actual_rpm) <= 20 && abs(d->right_actual_rpm) <= 20 ? pairs + 1U : 0U;
        }
        tick(t);
        if (!left_ms && !wheel[0] && !wheel[1]) {
            assert(writes(2U, 0x60FFU, 0) == left_zero + 1U && writes(2U, 0x68FFU, 0) == right_zero + 1U);
            left_ms = right_ms = t + 1U;
        }
        assert(!c->requested_rpm && !c->target_rpm && !c->reversal_pending);
        if (left_ms) assert(!wheel[0] && !wheel[1]);
        if (pairs < 3U) {
            assert(!c->fault_pending && !c->fault_latched && !g_motion.auto_center.moving);
            assert(g_motion.bench.desired == measured_position && writes(1U, 0x607AU, 0) == center_writes);
        }
    }
    assert(pairs == 3U);
    if (mismatch) {
        assert(c->fault_latched && c->stop_reason == CHASSIS_STOP_ANGLE_MISMATCH);
        assert(!mock_power && !enabled[0] && !enabled[1] && writes(1U, 0x607AU, 0) == center_writes);
        puts("PASS follow: bearing stop rejects auto-center above 2 degrees");
        return;
    }
    assert(PatrolRuntime_AutoCenterActive() && g_motion.auto_center.moving);
    assert(writes(1U, 0x607AU, 0) > center_writes && triggers && !trigger_targets[triggers-1U]);
    /* 电机角每 40 ms 一组，中间单刷编码器不能重复计数。第 3 组编码器略超 1°，必须重新累计。 */
    const PatrolCanFrame center = {0x281U, 4, {0}};
    measured_position = 0;
    for (uint32_t t = 3110U; t <= 3700U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, sign < 0 && t < 3320U ? &edge : &outside);
        if (t % 40U == 0U) PatrolRuntime_OnCanFrame(&center, t);
        encoder_count = t >= 3200U && t < 3240U ? 56U : 55U;
        tick(t);
        assert(c->enable_request && enabled[0] && enabled[1] && !c->fault_latched && !c->fault_pending);
        assert(!c->requested_rpm && !c->target_rpm && !wheel[0] && !wheel[1]);
        assert(!c->target_steering_mdeg && !g_motion.bench.desired);
        if (t < 3320U) assert(PatrolRuntime_AutoCenterActive());
    }
    assert(!PatrolRuntime_AutoCenterActive() && !target && !trigger_targets[triggers-1U]);
    for (uint32_t t = 3710U; t <= 4100U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, &edge);
        tick(t);
    }
    assert(c->target_steering_mdeg == -sign * 30000 && c->target_rpm == 1000);
    assert(wheel[0] == 1000 && wheel[1] == -1000 && !c->fault_latched);
    printf("PASS follow: %d degrees, stopped pairs, center confirmation, hold and recovery\n", sign * 86);
}

// 倒车已申请但尚未放行时越界。先从 10° 回到 5°，便于区分保持当前角和回跳原始角。
static void follow_bearing_midway(void)
{
    const PatrolFollowFix reverse = {0, 1, 0}, outside = {0.996f, 0.087f, 85.01f};
    const ChassisControl* c = RemoteService_State();
    fixture();
    g_motion.diagnostics.steering_position_count = measured_position = 27108;
    g_motion.diagnostics.encoder_count = encoder_count = 552U;
    PatrolRuntime_UpdateFeedback(mock_now);
    follow_start();
    for (uint32_t t = 1010U; t <= 1050U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, &reverse);
        tick(t);
    }
    assert(c->reversal_pending && c->requested_rpm < 0 && !c->target_rpm);
    mock_now = 1060U;
    PatrolPhyRemote_OnFollowFix(&outside, mock_now, mock_now);
    assert(!c->reversal_pending && !c->requested_rpm && !c->target_rpm);
    for (uint32_t t = 1060U; t <= 2000U; t += 10U) {
        if (t == 1810U) { measured_position = 13554; encoder_count = 276U; }
        if (t % 20U == 10U) follow_sample(t, &outside);
        tick(t);
        assert(!c->requested_rpm && !c->target_rpm && wheel[0] >= 0 && wheel[1] <= 0);
    }
    assert(PatrolRuntime_AutoCenterActive() && triggers && !trigger_targets[triggers-1U]);
    assert(c->feedback.steering_actual_mdeg == 5000);
}

static void test_follow_bearing_interrupt(uint8_t manual)
{
    follow_bearing_midway();
    const ChassisControl* c = RemoteService_State();
    for (uint32_t t = 2010U; t <= 2400U; t += 10U) {
        mock_now = t;
        if (manual) handset(2U, 90U, 225U); /* 摇杆未回中，不能直接接管。 */
        else follow_sample(t, NULL);
        tick(t);
        assert(!PatrolRuntime_AutoCenterActive() && c->target_steering_mdeg == 5000);
        assert(!c->target_rpm && !wheel[0] && !wheel[1] && !c->fault_pending && !c->fault_latched);
    }
    assert(enabled[0] && enabled[1] && trigger_targets[triggers-1U] == measured_position);
    printf("PASS follow: bearing cancels reverse, %s holds measured steering\n", manual ? "B off" : "invalid fix");
}

// 回中时单轮再次滑动须重新停稳。短暂定位丢失后即使标签回到正前方，也要先完成回中。
static void test_follow_bearing_resume(uint8_t rolling)
{
    const PatrolFollowFix forward = {0, 3.0f, 0}, outside = {2.993f, 0.209f, 86};
    const int32_t coasting[] = {20, -21}, stopped[] = {20, -20};
    follow_bearing_midway();
    const ChassisControl* c = RemoteService_State();
    const PatrolDiagnostics* d = &g_motion.diagnostics;
    const unsigned left_zero = writes(2U, 0x60FFU, 0), right_zero = writes(2U, 0x68FFU, 0);
    uint32_t left_ms = 0U, right_ms = 0U;
    unsigned pairs = 0U;
    for (uint32_t t = 2010U; t <= 3100U; t += 10U) {
        if (rolling) measured_rpm = t < 2410U ? coasting : stopped;
        if (t % 20U == 10U) follow_sample(t, rolling ? &outside : t == 2010U ? NULL : &forward);
        if (left_ms && pairs < 3U && d->left_rpm_ms > left_ms && d->right_rpm_ms > right_ms) {
            left_ms = d->left_rpm_ms;
            right_ms = d->right_rpm_ms;
            pairs = abs(d->left_actual_rpm) <= 20 && abs(d->right_actual_rpm) <= 20 ? pairs + 1U : 0U;
        }
        tick(t);
        assert(!c->requested_rpm && !c->target_rpm && !wheel[0] && !wheel[1]);
        assert(!c->fault_pending && !c->fault_latched && c->enable_request);
        assert(!g_motion.bench.desired || g_motion.bench.desired == measured_position);
        if (rolling && !left_ms && writes(2U, 0x68FFU, 0) > right_zero) {
            assert(writes(2U, 0x60FFU, 0) > left_zero);
            left_ms = right_ms = t + 1U;
        }
        if (rolling && t >= 2210U && pairs < 3U)
            assert(g_motion.bench.desired == measured_position && target == measured_position);
    }
    assert(!rolling || pairs == 3U);
    assert(PatrolRuntime_AutoCenterActive() && !g_motion.bench.desired && !target);
    measured_rpm = wheel;
    measured_position = encoder_count = 0U;
    for (uint32_t t = 3110U; t <= 3700U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, &forward);
        tick(t);
        if (PatrolRuntime_AutoCenterActive()) assert(!c->requested_rpm && !wheel[0] && !wheel[1]);
    }
    assert(!PatrolRuntime_AutoCenterActive() && wheel[0] == 1000 && wheel[1] == -1000);
    printf("PASS follow: %s requires re-centering before fresh forward motion\n",
           rolling ? "21 rpm during return" : "transient invalid fix");
}

typedef struct { float distance; int32_t rpm; } FollowSpeedStep;

// 同向跨档直接更新。两条 SDO 可以分开发送，过程中任一轮都不能经过软件插入的中间转速。
static void check_follow_steps(const FollowSpeedStep* steps, unsigned length)
{
    fixture();
    follow_start();
    const ChassisControl* c = RemoteService_State();
    for (unsigned i = 0U; i < length; ++i) {
        const PatrolFollowFix fix = {0, steps[i].distance, 0};
        const int32_t prior = wheel[0], next = steps[i].rpm;
        const uint32_t end = mock_now + (i ? 200U : 1000U);
        for (uint32_t t = mock_now + 10U; t <= end; t += 10U) {
            if (t % 20U == 10U) follow_sample(t, &fix);
            tick(t);
            if (i) {
                assert(c->target_rpm == next);
                assert(wheel[0] == prior || wheel[0] == next);
                assert(wheel[1] == -prior || wheel[1] == -next);
            }
        }
        assert(!c->fault_pending && !c->fault_latched && c->enable_request);
        assert(wheel[0] == next && wheel[1] == -next);
    }
}

static void test_follow_speed_steps(void)
{
    static const FollowSpeedStep forward[] = {
        {1.999f, 0}, {2.00f, 100}, {2.10f, 100}, {2.20f, 200},
        {2.449f, 400}, {2.45f, 500}, {3.00f, 1000}, {4.00f, 2000},
        {1.90f, 100}, {1.851f, 100}, {1.85f, 0}, {1.90f, 0},
        {1.999f, 0}, {2.00f, 100}, {1.50f, 0}
    };
    static const FollowSpeedStep reverse[] = {
        {1.499f, -333}, {1.10f, -333}, {0.70f, -667}, {0.69f, -1000}, {0.74f, -1000},
        {0.75f, -667}, {1.14f, -667}, {1.15f, -333}, {0.31f, -1000},
        {1.40f, -333}, {0.40f, -1000}, {1.50f, 0}
    };
    check_follow_steps(forward, sizeof(forward)/sizeof(forward[0]));
    puts("PASS follow: forward start at 2.00 m, stop at 1.85 m and original higher speed steps");
    check_follow_steps(reverse, sizeof(reverse)/sizeof(reverse[0]));
    puts("PASS follow: reverse gear jumps, 5 cm hysteresis and immediate stop at 1.50 m");
}

// 左轮刚收到倒车命令即进入极近区。即使还没有新手柄帧，也必须撤销旧的右轮命令并保持实测角。
static void test_follow_proximity_stop(void)
{
    const PatrolFollowFix reverse = {0, 1.0f, 20}, close = {0, 0.30f, -45};
    const PatrolFollowFix guarded = {0, 0.34f, -45}, clear = {0, 0.35f, 20};
    fixture();
    assert(SteeringAngle_ToControllerCount(-6000, 0, VEHICLE_STEERING_COUNTS_MILLI,
                                           1, -82680, 82680, &measured_position));
    g_motion.diagnostics.steering_position_count = measured_position;
    PatrolRuntime_UpdateFeedback(mock_now);
    const ChassisControl* c = RemoteService_State();
    follow_start();
    for (uint32_t t = 1010U; t <= 2000U && wheel[0] >= 0; t += 10U) {
        follow_sample(t, &reverse);
        tick(t);
    }
    assert(c->target_steering_mdeg == 12000 && wheel[0] == -600 && !wheel[1]);
    const int32_t held = c->feedback.steering_actual_mdeg;
    mock_now += 10U;
    PatrolPhyRemote_OnFollowFix(&close, mock_now, mock_now);
    assert(!c->target_rpm && !c->requested_rpm && c->target_steering_mdeg == held);
    tick(mock_now);
    const uint32_t resume = mock_now + 500U;
    for (uint32_t t = mock_now + 10U; t < resume + 300U; t += 10U) {
        if (t % 20U == resume % 20U) follow_sample(t, t < resume ? &guarded : &clear);
        tick(t);
        assert(c->enable_request && enabled[0] && enabled[1] && !c->fault_latched && !c->fault_pending);
        if (t < resume) assert(c->target_steering_mdeg == held && !c->target_rpm);
        if (t >= resume && t < resume + 40U) assert(!wheel[0] && !wheel[1] && !c->requested_rpm);
        if (t == resume + 40U) assert(c->target_rpm == -1000);
    }
    assert(!writes(2U, 0x68FFU, 667));
    assert(c->target_rpm == -1000 && wheel[0] == -900 && wheel[1] == 1000);
    puts("PASS follow: proximity cancels half a reverse pair, holds angle, resumes without rearming");
}

// 建立已经双轮确认、实测仍在倒车的初始状态。之后独立控制实测轮速，不再让零速写直接改变实测值。
static void follow_reverse_running(void)
{
    const PatrolFollowFix reverse = {0, 0.5f, 0};
    fixture();
    follow_start();
    for (uint32_t t = 1010U; t <= 2000U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, &reverse);
        tick(t);
    }
    assert(wheel[0] == -1000 && wheel[1] == 1000);
    assert(g_motion.diagnostics.left_actual_rpm == -1000 && g_motion.diagnostics.right_actual_rpm == 1000);
}

// 标签立即退回 35 cm。按两路真实诊断时间戳独立计算应有的停车进度，同一轮反馈不得被重复计数。
static void test_follow_proximity_feedback(uint8_t interrupted)
{
    static const int32_t coasting[] = {-20, 21}, slow[] = {-20, 20};
    const PatrolFollowFix close = {0, 0.30f, 0}, clear = {0, 0.35f, 0};
    const PatrolFollowFix guarded = {0, 0.34f, 0}, far = {0, 3.0f, 0};
    follow_reverse_running();
    const ChassisControl* c = RemoteService_State();
    const PatrolDiagnostics* d = &g_motion.diagnostics;
    const unsigned left_zero = writes(2U, 0x60FFU, 0), right_zero = writes(2U, 0x68FFU, 0);
    uint32_t left_ms = 0U, right_ms = 0U;
    unsigned pairs = 0U, fixes = 0U;
    uint8_t reset = 0U, lost_fix = 0U, guarded_fixes = 0U;
    measured_rpm = coasting;
    if (interrupted) {
        drop_node = 2U; drop_index = 0x68FFU; /* 右零速 ACK 丢失，必须先核验写入。 */
    }
    for (uint32_t t = 2010U; t <= 3600U; t += 10U) {
        if (t == 2410U) measured_rpm = slow;
        if (t % 20U == 10U) {
            if (interrupted && t >= 2130U && t < 2210U) {
                follow_sample(t, &far); /* 突跳到前进区也不能抢先提交换向。 */
            } else if (interrupted && t >= 2210U && t < 2270U) {
                mock_now = t;
                /* 停稳前的回中不能解锁手动，随后推杆也应保持零速。 */
                handset(2U, 0U, t == 2250U ? 225U : 0U);
            } else if (interrupted && fixes == 2U && !lost_fix) {
                follow_sample(t, NULL);
                lost_fix = 1U;
                fixes = 0U;
            } else if (lost_fix && guarded_fixes < 4U) {
                follow_sample(t, &guarded); /* 失效后连续 34 cm 不能绕开 35 cm 恢复门限。 */
                ++guarded_fixes;
            } else {
                follow_sample(t, t == 2010U ? &close : &clear);
                if (pairs == 3U) ++fixes;
            }
        }
        /* 本轮 Tick 只能消费上轮已经收到的反馈。两组达标后故意令右轮再超限一次。 */
        const unsigned prior_pairs = pairs;
        if (left_ms && pairs < 3U && d->left_rpm_ms > left_ms && d->right_rpm_ms > right_ms) {
            left_ms = d->left_rpm_ms;
            right_ms = d->right_rpm_ms;
            if (abs(d->left_actual_rpm) <= 20 && abs(d->right_actual_rpm) <= 20) {
                if (++pairs == 2U && !reset) measured_rpm = coasting;
            } else {
                if (pairs == 2U) { reset = 1U; measured_rpm = slow; }
                pairs = 0U;
            }
        }
        tick(t);
        if (prior_pairs == 2U && pairs == 3U) {
            /* 安全周期观察到停车完成后，晚到的旧定位仍不能计入恢复。 */
            PatrolPhyRemote_Tick(t + 1U, 1U);
            PatrolPhyRemote_OnFollowFix(&clear, t - 10U, t + 1U);
        }
        if (!left_ms && !wheel[0] && !wheel[1] && !g_motion.drive.pending && !g_motion.drive.verify) {
            assert(writes(2U, 0x60FFU, 0) == left_zero + 1U && writes(2U, 0x68FFU, 0) == right_zero + 1U);
            left_ms = right_ms = t + 1U;
        }
        assert(enabled[0] && enabled[1] && c->enable_request && !c->fault_pending && !c->fault_latched);
        assert(c->active_direction == -1 && g_motion.drive.direction == -1);
        assert(PatrolRuntime_FollowStopPending() == (pairs < 3U));
        if (fixes < 3U) {
            assert(!c->requested_rpm && !c->target_rpm);
            if (left_ms) assert(!wheel[0] && !wheel[1]);
        } else assert(c->target_rpm == -1000);
    }
    assert(reset && pairs == 3U && fixes >= 3U && dropped == interrupted && lost_fix == interrupted);
    assert(wheel[0] == -1000 && wheel[1] == 1000);
    printf("PASS follow: three stopped pairs then three fresh fixes, interrupted=%u\n", interrupted);
}

// 连续极近、短时定位丢失和恢复都不能给未完成的停车重新计时。
static void test_follow_proximity_timeout(void)
{
    static const int32_t coasting[] = {-21, 20};
    const PatrolFollowFix close = {0, 0.29f, 0};
    follow_reverse_running();
    measured_rpm = coasting;
    const ChassisControl* c = RemoteService_State();
    const uint32_t stop_at = mock_now + 10U;
    for (uint32_t t = stop_at; t <= stop_at + 6300U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, t == stop_at + 1000U ? NULL : &close);
        tick(t);
        assert(!c->target_rpm && !c->requested_rpm);
        if (t < stop_at + 6000U) assert(!c->fault_pending && !c->fault_latched && enabled[0] && enabled[1]);
        else assert(c->fault_pending || c->fault_latched);
    }
    assert(c->fault_latched && !mock_power && !enabled[0] && !enabled[1] && !wheel[0] && !wheel[1]);
    assert(c->stop_reason == CHASSIS_STOP_EXECUTION_FAULT);
    puts("PASS follow: repeated proximity does not extend the 6 s stop deadline");
}

// 两种停车原因叠加时重新确认双零，最早的停车期限不能被覆盖。
static void test_follow_combined_stops(void)
{
    const uint32_t start = UINT32_MAX - 2000U;
    for (int first = 0; first < 3; ++first) {
        BenchDrive b = {.phase = BENCH_ACTIVE, .step = 12U, .direction = -1};
        if (first == 0) BenchDrive_CollisionHold(&b, start);
        if (first == 1) BenchDrive_Tick(&b, start, 1, 1, 333, -250, 250, start, start);
        if (first == 2) assert(BenchDrive_BeginFollowStop(&b, start));
        assert(b.reversing && b.started_ms == start);
        if (first == 2) BenchDrive_CollisionHold(&b, start + 5000U);
        else assert(BenchDrive_BeginFollowStop(&b, start + 5000U));
        assert(BenchDrive_FollowStopping(&b) && b.started_ms == start);
        BenchDrive_Tick(&b, start + 5999U, 1, 1, -333, -250, 250, start, start);
        assert(!b.cut_power && !b.desired && !b.writing);
        BenchDrive_Tick(&b, start + 6000U, 1, 1, -333, -250, 250, start, start);
        assert(b.phase == BENCH_FAULT && b.cut_power && b.fault == 6U);
    }
}

// 极近停车还在等轮速时关闭 A，交回原有双轴撤使能流程，定位恢复也不能自行重启。
static void test_follow_proximity_disarm(void)
{
    static const int32_t coasting[] = {-20, 21};
    const PatrolFollowFix close = {0, 0.29f, 0}, clear = {0, 0.50f, 0};
    const PatrolCanFrame off = {PATROL_PHY_REMOTE_SWITCH_ID, 8, {0, 0, 0, 2}};
    follow_reverse_running();
    measured_rpm = coasting;
    const ChassisControl* c = RemoteService_State();
    for (uint32_t t = 2010U; t <= 3200U; t += 10U) {
        if (t < 2210U) follow_sample(t, &close);
        else {
            mock_now = t;
            assert(PatrolPhyRemote_OnFrame(&off, t, t));
            PatrolPhyRemote_OnFollowFix(&clear, t, t);
            assert(!c->session_active && !c->enable_request);
        }
        if (t == 2410U) measured_rpm = wheel;
        tick(t);
        assert(!c->fault_pending && !c->fault_latched && !c->requested_rpm && !c->target_rpm);
        if (t < 2410U) assert(enabled[1]);
    }
    assert(!wheel[0] && !wheel[1] && !enabled[0] && !enabled[1] && mock_power);
    assert(!PatrolRuntime_FollowStopPending());
    puts("PASS follow: A off supersedes proximity stop and disables both motors");
}

// 第一次打开 A+B 时，极近定位可能先于任一轴的使能握手完成。准备时的双零不能代替随后确认停车。
static void test_follow_proximity_during_prepare(uint8_t during_drive)
{
    static const int32_t coasting[] = {-21, 20};
    const PatrolFollowFix close = {0, 0.30f, 0}, clear = {0, 0.35f, 0};
    fixture();
    BenchSteering_Init(&g_motion.bench);
    BenchDrive_Init(&g_motion.drive);
    RemoteService_Init();
    enabled[0] = enabled[1] = 0U;
    control_word[0] = control_word[1] = 6U;
    wheel[0] = wheel[1] = 0;
    g_motion.diagnostics.steering_status_word = 0x2231U;
    g_motion.diagnostics.drive_status_word = 0x1011U;
    g_motion.diagnostics.left_actual_rpm = g_motion.diagnostics.right_actual_rpm = 0;
    PatrolRuntime_UpdateFeedback(mock_now);
    follow_start();
    const ChassisControl* c = RemoteService_State();
    const BenchPhase* phase = during_drive ? &g_motion.drive.phase : &g_motion.bench.phase;
    for (uint32_t t = 1010U; t < 2000U && *phase != BENCH_PREPARING; t += 10U) {
        follow_sample(t, NULL);
        tick(t);
    }
    assert(*phase == BENCH_PREPARING);
    const uint32_t stop_at = mock_now + 10U;
    measured_rpm = coasting;
    for (uint32_t t = stop_at; t < stop_at + 1800U; t += 10U) {
        if (t == stop_at + 1000U) measured_rpm = wheel;
        if ((t - stop_at) % 20U == 0U) follow_sample(t, t == stop_at ? &close : &clear);
        tick(t);
        assert(c->enable_request && !c->fault_pending && !c->fault_latched);
        if (t < stop_at + 1000U) {
            assert(PatrolRuntime_FollowStopPending());
            assert(!c->requested_rpm && !c->target_rpm && !wheel[0] && !wheel[1]);
        }
        if (t == stop_at + 990U) {
            assert(enabled[0] && enabled[1] && prepare_reads[0] == 3U && prepare_reads[1] == 3U);
            assert(writes(2U, 0x60FFU, 0) == 2U && writes(2U, 0x68FFU, 0) == 2U);
        }
    }
    assert(!PatrolRuntime_FollowStopPending() && wheel[0] == -1000 && wheel[1] == 1000);
    printf("PASS follow: queued proximity during %s preparation\n", during_drive ? "drive" : "steering");
}

// 先保持一轮 21 rpm，再放行。直接跟踪模拟 CAN 的双零写和两路独立采样，不能用定位帧代替轮速确认。
static void test_follow_reversal(int direction, uint8_t timeout)
{
    const PatrolFollowFix forward = {0, 3, 0}, reverse = {0, 1, 0};
    const int32_t coasting[] = {20 * direction, -21 * direction};
    const int32_t stopped[] = {20 * direction, -20 * direction};
    const int32_t expected = direction > 0 ? -667 : 1000;
    fixture();
    follow_start();
    const ChassisControl* c = RemoteService_State();
    const PatrolDiagnostics* d = &g_motion.diagnostics;
    for (uint32_t t = 1010U; t <= 2000U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, direction > 0 ? &forward : &reverse);
        tick(t);
    }
    assert(wheel[0] == (direction > 0 ? 1000 : -667) && wheel[1] == -wheel[0]);
    const unsigned left_zero = writes(2U, 0x60FFU, 0), right_zero = writes(2U, 0x68FFU, 0);
    uint32_t left_ms = 0U, right_ms = 0U, started = 0U;
    unsigned pairs = 0U;
    measured_rpm = coasting;
    for (uint32_t t = 2010U; t <= (timeout ? 8400U : 3600U); t += 10U) {
        if (!timeout && t == 2400U) measured_rpm = stopped;
        if (t % 20U == 10U) follow_sample(t, direction > 0 ? &reverse : &forward);
        tick(t);
        if (!started && c->reversal_pending) started = c->reversal_started_ms;
        if (!left_ms && !wheel[0] && !wheel[1]) {
            assert(writes(2U, 0x60FFU, 0) > left_zero && writes(2U, 0x68FFU, 0) > right_zero);
            left_ms = right_ms = t + 1U; /* 两个零速 ACK 均已收到。 */
        }
        if (left_ms && d->left_rpm_ms > left_ms && d->right_rpm_ms > right_ms) {
            left_ms = d->left_rpm_ms;
            right_ms = d->right_rpm_ms;
            if (abs(d->left_actual_rpm) <= 20 && abs(d->right_actual_rpm) <= 20) ++pairs;
            else pairs = 0U;
        }
        if (!left_ms) assert(direction * wheel[0] >= 0 && direction * wheel[1] <= 0);
        else if (pairs < 3U) assert(!wheel[0] && !wheel[1]);
        if (started && t >= started + 6000U) assert(c->fault_pending || c->fault_latched);
        else assert(!c->fault_pending && !c->fault_latched);
    }
    assert(started && left_ms);
    if (timeout) {
        assert(c->stop_reason == CHASSIS_STOP_DIRECTION_TIMEOUT && c->fault_latched);
        assert(!enabled[0] && !enabled[1] && !mock_power && !wheel[0] && !wheel[1]);
    } else {
        assert(pairs >= 3U && wheel[0] == expected && wheel[1] == -expected);
        assert(enabled[0] && enabled[1] && !c->reversal_pending && !g_motion.drive.reversing);
    }
    printf("PASS follow: dual zero and three fresh pairs, prior direction=%d timeout=%u\n", direction, timeout);
}

// 换向等待期间回到死区，后续第三组停车反馈不得恢复已经撤销的倒车请求。
static void test_follow_cancel_reversal(void)
{
    const PatrolFollowFix reverse = {0, 1, 0}, stopped = {0, 1.50f, 0};
    uint8_t cancelled = 0U;
    fixture();
    follow_start();
    for (uint32_t t = 1010U; t <= 2400U; t += 10U) {
        if (g_motion.drive.reversing && g_motion.drive.confirmations == 2U) cancelled = 1U;
        follow_sample(t, cancelled ? &stopped : &reverse);
        tick(t);
        if (cancelled) assert(!wheel[0] && !wheel[1] && !RemoteService_State()->requested_rpm);
    }
    assert(cancelled && !g_motion.drive.reversing && !g_motion.drive.applied);
    assert(enabled[0] && enabled[1] && !RemoteService_State()->fault_latched);
    puts("PASS follow: stop at 1.50 m cancels reverse before final wheel confirmation");
}

// 模拟 50 Hz 定位在相邻速度档间波动。左右轮都必须得到更新，停车后不得沿用旧目标。
static void test_follow_speed_updates(void)
{
    fixture();
    assert(SteeringAngle_ToControllerCount(-18000, 0, VEHICLE_STEERING_COUNTS_MILLI,
                                           1, -82680, 82680, &measured_position));
    g_motion.diagnostics.steering_position_count = measured_position;
    PatrolRuntime_UpdateFeedback(mock_now);
    follow_start();
    for (uint32_t t = 1010U; t < 1410U; t += 10U) {
        if (t % 20U == 10U) {
            const float distance = t % 40U == 10U ? 3.0f : 3.1f;
            PatrolFollowFix fix = {distance * 0.5f, distance * 0.8660254f, 30.0f};
            follow_sample(t, &fix);
        }
        tick(t);
    }
    assert(writes(2U, 0x60FFU, 650) + writes(2U, 0x60FFU, 715) > 1U);
    assert(writes(2U, 0x68FFU, -1000) + writes(2U, 0x68FFU, -1100) > 1U);
    PatrolFollowFix stopped = {0.9f, 1.558846f, 30.0f}; /* D = 1.80 m */
    for (uint32_t t = 1410U; t < 1710U; t += 10U) {
        if (t % 20U == 10U) follow_sample(t, &stopped);
        tick(t);
    }
    assert(!wheel[0] && !wheel[1] && !g_motion.drive.applied);
    assert(!RemoteService_State()->fault_latched && !RemoteService_State()->fault_pending);
    puts("PASS follow: 50 Hz speed updates reach both wheels, then zero");
}

// B 只换目标来源，切回手动不能让未回中的摇杆带动车辆。关 A 仍须双轴有序停车。
static void test_follow_handset_handover(void)
{
    fixture();
    follow_start();
    const PatrolFollowFix forward = {0, 4, 0};
    for (uint32_t t = 1010U; t < 1200U; t += 10U) {
        follow_sample(t, &forward);
        tick(t);
    }
    assert(wheel[0] == 2000 && wheel[1] == -2000);
    for (uint32_t t = 1200U; t < 1400U; t += 10U) {
        mock_now = t;
        handset(2U, 90U, 225U);
        tick(t);
    }
    assert(!wheel[0] && !wheel[1] && enabled[0] && enabled[1]);
    handset(2U, 0U, 0U);
    for (uint32_t t = 1400U; t < 1600U; t += 10U) {
        mock_now = t;
        handset(2U, 0U, 225U);
        tick(t);
    }
    assert(wheel[0] == 1000 && wheel[1] == -1000);
    for (uint32_t t = 1600U; t < 1800U; t += 10U) {
        follow_sample(t, &forward);
        tick(t);
    }
    assert(wheel[0] == 2000 && wheel[1] == -2000);
    const PatrolCanFrame off = {PATROL_PHY_REMOTE_SWITCH_ID, 8, {0, 0, 0, 2}};
    assert(PatrolPhyRemote_OnFrame(&off, mock_now, mock_now));
    for (uint32_t t = 1800U; t < 2600U; t += 10U) tick(t);
    assert(!RemoteService_State()->enable_request && !RemoteService_State()->fault_latched);
    assert(!wheel[0] && !wheel[1] && !enabled[0] && !enabled[1] && mock_power);
    puts("PASS T12: follow -> neutral -> manual -> follow -> A off with both motors disabled");
}
#endif

// 不执行写入、核验漏响应、错误回读或旧 ACK 一直为高时均须安全停机，不能靠新遥控帧解除故障。
static void test_verification_failure(unsigned kind)
{
    fixture(); drop_node = 1U; drop_index = 0x607AU;
    omit_write = kind == 0U; lose_verify_read = kind == 1U;
    bad_readback = kind == 2U; stuck_ack = kind == 3U;
    wrong_mode = kind == 4U; bad_width = kind == 5U;
    request(2U,300,4000);
    for (uint32_t t=1010U; t<1700U; t+=10U) tick(t);
    assert(RemoteService_State()->fault_latched && !RemoteService_State()->enable_request);
    assert(!enabled[0] && !enabled[1] && wheel[0] == 0 && wheel[1] == 0);
    assert(writes(1U,0x6040U,6) && writes(2U,0x6040U,6));
    assert(!triggers && !RemoteService_ApplyLocal("renew","verify-test",9U,1000U,600,8000,mock_now));
    printf("PASS verification failure %u: zero targets, both disabled, no automatic resume\n", kind);
}

// 核验途中出现 OTA、Bus-Off 或过期反馈时仍服从原安全门禁，不因恢复流程而继续运动。
static void test_safety_gate_during_verify(unsigned kind)
{
    fixture(); drop_node = 2U; drop_index = 0x60FFU;
    request(2U,600,0); uint8_t injected = 0U;
    for (uint32_t t=1010U; t<1800U; t+=10U) {
        tick(t);
        if (!injected && g_motion.drive.verify) {
            injected = 1U;
            if (kind == 0U) mock_ota = 1U;
            else if (kind == 1U) mock_bus_off = 1U;
            else g_motion.diagnostics.steering_position_ms = t-251U;
        }
        if (injected && t>1400U) mock_bus_off = 0U;
    }
    assert(injected && RemoteService_State()->fault_latched && !enabled[0] && !enabled[1]);
    assert(wheel[0] == 0 && wheel[1] == 0 && !RemoteService_State()->session_active);
    printf("PASS safety gate %u during verification still stops both axes\n", kind);
}

// 真实 Runtime 中单次诊断读取漏响应只计数并有限重读，不撤销仍安全的遥控会话或永久锁存。
static void test_single_diagnostic_loss(void)
{
    fixture(); drop_diagnostic_read = 1U;
    for (uint32_t t=1010U; t<1600U; t+=10U) tick(t);
    assert(dropped_read && g_motion.diagnostics.sdo_timeout_count == 1U);
    assert(!RemoteService_State()->fault_pending && !RemoteService_State()->fault_latched);
    assert(RemoteService_State()->session_active && RemoteService_State()->enable_request);
    assert(g_motion.drive.phase == BENCH_ACTIVE && g_motion.bench.phase == BENCH_ACTIVE);
    puts("PASS single diagnostic read loss: one retry recorded; no permanent latch or lost session");
}

// 活动轮廓速度写入丢 ACK 也要核对模式、目标和实际寄存器，不能把运动触发当作重试手段。
static void test_profile_lost_ack(void)
{
    fixture(); drop_node = 1U; drop_index = 0x6081U;
    for (uint32_t t=1010U; t<1600U; t+=10U) tick(t);
    assert(dropped && !RemoteService_State()->fault_latched &&
           profile == VEHICLE_STEERING_PROFILE_MAX_RPM && !triggers);
    assert(writes(1U,0x6081U,VEHICLE_STEERING_PROFILE_MAX_RPM) == 1U);
    puts("PASS active profile write ACK loss verified without motion replay");
}

// 已发出的触发结果未知时，新目标不能取消核验；必须先完成原触发证明并清触发，再执行最新目标。
static void test_latest_after_unknown_trigger(void)
{
    fixture(); drop_node = 1U; drop_index = 0x6040U;
    filter_value = 1U; drop_value = 0x3F;
    request(2U,300,4000); uint8_t changed = 0U;
    for (uint32_t t=1010U; t<1700U; t+=10U) {
        tick(t);
        if (!changed && dropped && g_motion.bench.verify) { request(3U,300,8000); changed = 1U; }
    }
    assert(changed && triggers == 2U && trigger_targets[0] != trigger_targets[1]);
    uint8_t proved = 0U;
    unsigned target_writes = 0U;
    for (unsigned i=0U; i<count; ++i) {
        const PatrolCanFrame* f=&frames[i].frame;
        if (f->id != 0x601U) continue;
        uint16_t index = f->data[1] | (uint16_t)f->data[2] << 8;
        if (f->data[0] == 0x40U && index == 0x6040U) proved = 1U;
        if (f->data[0] != 0x40U && index == 0x607AU && ++target_writes > 1U) assert(proved);
    }
    assert(proved && !RemoteService_State()->fault_latched);
    puts("PASS new target cannot cancel proof of an already-sent unknown trigger");
}

// 直接编码局部行走执行器的只读回复，用来验证严格期限而不依赖主机调度耗时。
static void drive_reply(BenchDrive* b, PatrolCanFrame f, int32_t value, uint32_t now)
{
    f.id = 0x582U; f.data[0] = b->width == 1U ? 0x4FU : b->width == 2U ? 0x4BU : 0x43U;
    f.dlc = 4U + b->width;
    for (unsigned i=0U; i<4U; ++i) f.data[4U+i]=(uint8_t)((uint32_t)value >> (8U*i));
    assert(BenchDrive_OnFrame(b,&f,now));
}

// 上一目标已经差速时，左写丢 ACK 必须核对旧右轮的独立值；不能根据旧基础转速推断右轮。
static void test_differential_half_pair_proof(uint8_t wrong_right)
{
    BenchDrive b; PatrolCanFrame f;
    BenchDrive_Init(&b); b.phase=BENCH_ACTIVE; b.step=12U;
    b.applied=2000; b.applied_left=2000; b.applied_right=1300; b.direction=1;
    BenchDrive_SetSteeringAngle(&b,-20000);
    BenchDrive_Tick(&b,1000U,1U,1U,2000,2000,-1300,1000U,1000U);
    assert(BenchDrive_Take(&b,1000U,&f)); /* Left=1300 executed, ACK deliberately omitted. */
    BenchDrive_Tick(&b,1060U,1U,1U,2000,1300,-1300,1060U,1060U);
    assert(b.verify && BenchDrive_Take(&b,1060U,&f)); drive_reply(&b,f,0x37,1061U);
    BenchDrive_SetSteeringAngle(&b,0); /* A later angle cannot change this proof's expected values. */
    assert(BenchDrive_Take(&b,1062U,&f)); drive_reply(&b,f,3,1063U);
    assert(BenchDrive_Take(&b,1064U,&f)); drive_reply(&b,f,1300,1065U);
    assert(BenchDrive_Take(&b,1066U,&f)); drive_reply(&b,f,wrong_right?-2000:-1300,1067U);
    if (wrong_right) {
        assert(b.phase==BENCH_FAULT && b.cut_power);
    } else {
        assert(!b.verify && b.step==14U && b.applied_left==1300 && b.applied_right==1300);
        assert(BenchDrive_Take(&b,1068U,&f));
        int32_t value=(int32_t)((uint32_t)f.data[4] | (uint32_t)f.data[5]<<8 |
            (uint32_t)f.data[6]<<16 | (uint32_t)f.data[7]<<24);
        assert(value==-2000);
        f.id=0x582U; f.data[0]=0x60U;
        assert(BenchDrive_OnFrame(&b,&f,1069U));
        assert(b.applied_left==1300 && b.applied_right==2000);
        BenchDrive_Tick(&b,1070U,1U,1U,2000,1300,-2000,1070U,1070U);
        assert(b.step==13U && b.writing_percent==0); /* Latest straight pair runs next. */
    }
    printf("PASS differential half-pair proof: independent previous right target, mismatch=%u\n",wrong_right);
}

// 59/60ms ACK 边界、79/80ms 单次读取、200ms 总期限、迟到应答排空和毫秒回绕
// 都不能被新响应续期或转成假成功。
static void test_verification_deadlines(void)
{
    for (unsigned wrap=0U; wrap<2U; ++wrap) {
        uint32_t base=wrap ? UINT32_MAX-50U : 1000U;
        BenchDrive b; PatrolCanFrame f;
        BenchDrive_Init(&b); b.phase=BENCH_ACTIVE; b.step=13U; b.writing=b.desired=600; b.applied=300;
        b.applied_left=b.applied_right=300;
        assert(BenchDrive_Take(&b,base,&f));
        BenchDrive_Tick(&b,base+59U,1U,1U,600,300,-300,base,base);
        assert(b.pending && !b.verify && b.phase==BENCH_ACTIVE);
        BenchDrive_Tick(&b,base+60U,1U,1U,600,300,-300,base,base);
        assert(b.verify && !b.pending);
        assert(BenchDrive_Take(&b,base+60U,&f));
        drive_reply(&b,f,0x37,base+139U); /* 79ms accepted */
        assert(b.verify && !b.pending && b.phase==BENCH_ACTIVE);
        assert(BenchDrive_Take(&b,base+140U,&f));
        drive_reply(&b,f,3,base+199U);
        assert(b.verify && !b.pending && b.phase==BENCH_ACTIVE);
        assert(BenchDrive_Take(&b,base+200U,&f));
        BenchDrive_Tick(&b,base+259U,1U,1U,600,300,-300,base,base);
        assert(b.verify && b.pending && b.phase==BENCH_ACTIVE);
        BenchDrive_Tick(&b,base+260U,1U,1U,600,300,-300,base,base);
        assert(b.phase==BENCH_FAULT && b.cut_power);

        /* A response after the 80ms read timeout is consumed only by the
           drain state and cannot complete a new transaction. */
        BenchDrive_Init(&b); b.phase=BENCH_ACTIVE; b.step=13U; b.writing=b.desired=600; b.applied=300;
        b.applied_left=b.applied_right=300;
        assert(BenchDrive_Take(&b,base,&f));
        BenchDrive_Tick(&b,base+60U,1U,1U,600,300,-300,base,base);
        assert(BenchDrive_Take(&b,base+60U,&f));
        BenchDrive_Tick(&b,base+139U,1U,1U,600,300,-300,base,base);
        assert(b.pending && b.verify && b.phase==BENCH_ACTIVE);
        BenchDrive_Tick(&b,base+140U,1U,1U,600,300,-300,base,base);
        assert(!b.pending && b.verify && b.phase==BENCH_ACTIVE);
        drive_reply(&b,(PatrolCanFrame){.id=0x582U,.dlc=6U,.data={0x4B,0x41,0x60,0,0x37,0}},0,base+150U);
        assert(b.verify && !b.pending && b.phase==BENCH_ACTIVE);
        assert(!BenchDrive_Take(&b,base+150U,&f));
        BenchDrive_Tick(&b,base+259U,1U,1U,600,300,-300,base,base);
        assert(b.phase==BENCH_ACTIVE);
        BenchDrive_Tick(&b,base+260U,1U,1U,600,300,-300,base,base);
        assert(b.phase==BENCH_FAULT && b.cut_power);
    }
    puts("PASS ACK 59/60ms, read 79/80ms, total 200ms and drain boundaries across wrap");
}

// 丢零速写 ACK 的换向流程仍须确认双零目标之后的三组新低速反馈，旧零速缓存不能跳过刹车。
static void test_reversal_after_verified_zero(void)
{
    BenchDrive b; PatrolCanFrame f;
    BenchDrive_Init(&b); b.phase=BENCH_ACTIVE; b.step=12U; b.applied=b.writing=300; b.direction=1;
    b.applied_left=b.applied_right=300;
    BenchDrive_Tick(&b,1000U,1U,1U,-300,300,-300,1000U,1000U);
    assert(b.reversing && !b.writing && BenchDrive_Take(&b,1000U,&f));
    BenchDrive_Tick(&b,1059U,1U,1U,-300,0,0,1000U,1000U);
    assert(b.pending && !b.verify);
    BenchDrive_Tick(&b,1060U,1U,1U,-300,0,0,1000U,1000U);
    assert(BenchDrive_Take(&b,1060U,&f)); drive_reply(&b,f,0x37,1061U);
    assert(BenchDrive_Take(&b,1062U,&f)); drive_reply(&b,f,3,1063U);
    assert(BenchDrive_Take(&b,1064U,&f)); drive_reply(&b,f,0,1065U);
    assert(BenchDrive_Take(&b,1066U,&f)); drive_reply(&b,f,-300,1067U);
    assert(BenchDrive_Take(&b,1068U,&f) && f.data[1]==0xFFU && f.data[2]==0x68U);
    f.id=0x582U; f.data[0]=0x60U;
    assert(BenchDrive_OnFrame(&b,&f,1069U));
    BenchDrive_Tick(&b,1070U,1U,1U,-300,0,0,1069U,1069U);
    assert(b.reversing && b.confirmations==0U);
    for (uint32_t sample=1071U; sample<=1073U; ++sample)
        BenchDrive_Tick(&b,sample,1U,1U,-300,0,0,sample,sample);
    assert(!b.reversing && b.writing==-300 && b.step==13U);
    puts("PASS verified zero does not bypass three fresh stopped feedback pairs");
}

// 操作者撤销使能时不能等待 200 ms 核验完成；旧的同对象 upload 也不能变成零速写 ACK。
static void test_disarm_abandons_verification(void)
{
    BenchDrive b; PatrolCanFrame f;
    BenchDrive_Init(&b); b.phase=BENCH_ACTIVE; b.step=13U; b.writing=b.desired=600; b.applied=300;
    b.applied_left=b.applied_right=300;
    assert(BenchDrive_Take(&b,1000U,&f));
    BenchDrive_Tick(&b,1060U,1U,1U,600,300,-300,1000U,1000U);
    assert(b.verify && !b.pending);
    assert(BenchDrive_Take(&b,1060U,&f)); drive_reply(&b,f,0x37,1061U);
    assert(BenchDrive_Take(&b,1062U,&f)); drive_reply(&b,f,3,1063U);
    assert(BenchDrive_Take(&b,1064U,&f) && f.data[1]==0xFFU && f.data[2]==0x60U);
    BenchDrive_Tick(&b,1065U,0U,1U,0,0,0,1000U,1000U);
    assert(b.phase==BENCH_STOPPING && !b.verify && !b.pending);
    assert(BenchDrive_Take(&b,1065U,&f) && f.data[1]==0xFFU && f.data[2]==0x60U);
    PatrolCanFrame late_upload = {
        .id = 0x582U, .dlc = 8U, .data = {0x43U,0xFFU,0x60U,0U,0x58U,0x02U,0U,0U}
    };
    assert(BenchDrive_OnFrame(&b,&late_upload,1066U));
    assert(b.pending && b.phase==BENCH_STOPPING);
    puts("PASS disarm abandons verification and a late upload cannot ACK zero speed");
}

// 执行生产路径的成功、未知执行结果、最新目标和安全退路场景。
int main(void)
{
    _Static_assert(sizeof(BenchSteering)==92U && sizeof(BenchDrive)==52U,
        "frozen drive pair must fit existing RAM and fault-mailbox boundary");
    test_normal_dual_stop(0U, 660U);
    test_normal_dual_stop(1U, 190U);
    test_handset_zero_ack_loss(0x60FFU);
    test_handset_zero_ack_loss(0x68FFU);
    test_handset_coasting_timeout();
    test_handset_disable_timeout();
    test_single_diagnostic_loss();
    test_steering_lost_ack(0x607AU,0);
    test_steering_lost_ack(0x6040U,0x3F);
    test_steering_lost_ack(0x6040U,0x2F);
    test_profile_lost_ack();
    test_latest_steering();
    test_latest_after_unknown_trigger();
    test_drive_lost_ack(0x60FFU);
    test_drive_lost_ack(0x68FFU);
    test_differential_half_pair_proof(0U);
    test_differential_half_pair_proof(1U);
#if PATROL_T12_FOLLOW_ENABLED
    test_follow_differential();
    test_follow_bearing_limit(1, 0U);
    test_follow_bearing_limit(-1, 0U);
    test_follow_bearing_limit(1, 1U);
    test_follow_bearing_interrupt(0U);
    test_follow_bearing_interrupt(1U);
    test_follow_bearing_resume(1U);
    test_follow_bearing_resume(0U);
    test_follow_speed_steps();
    test_follow_proximity_stop();
    test_follow_proximity_feedback(0U);
    test_follow_proximity_feedback(1U);
    test_follow_proximity_timeout();
    test_follow_combined_stops();
    test_follow_proximity_disarm();
    test_follow_proximity_during_prepare(0U);
    test_follow_proximity_during_prepare(1U);
    test_follow_reversal(1, 0U);
    test_follow_reversal(-1, 0U);
    test_follow_reversal(1, 1U);
    test_follow_cancel_reversal();
    test_follow_speed_updates();
    test_follow_handset_handover();
    test_follow_cancel_in_flight();
#endif
    for (int turn=-1;turn<=1;turn+=2) {
        test_differential_runtime(0U,turn);
        test_differential_runtime(0x60FFU,turn);
        test_differential_runtime(0x68FFU,turn);
    }
    for (unsigned kind=0U; kind<6U; ++kind) test_verification_failure(kind);
    for (unsigned kind=0U; kind<3U; ++kind) test_safety_gate_during_verify(kind);
    test_verification_deadlines();
    test_reversal_after_verified_zero();
    test_disarm_abandons_verification();
    return 0;
}
