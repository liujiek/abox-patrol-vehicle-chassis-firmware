#include <assert.h>
#include <string.h>
#include "bench_steering.h"
#include "bench_drive.h"
#include "patrol_diagnostics.h"
#define CENTER_HOST_REAL_DIAGNOSTICS
#include "center_runtime_stubs.h"

static uint8_t take(uint32_t now, PatrolCanFrame* out)
{
    uint8_t owner;
    return PatrolRuntime_Take(now, out, &owner);
}

static void reset_fixture(void)
{
    BenchSteering_Init(&g_motion.bench); BenchDrive_Init(&g_motion.drive);
    PatrolDiagnostics_Init(&g_motion.diagnostics);
    PatrolDiagnostics_OnEncoderConfig(&g_motion.diagnostics, (uint16_t[3]){5, 1, 1}, 990);
    PatrolDiagnostics_OnEncoderCount(&g_motion.diagnostics, 0, 990);
    g_motion.diagnostics.steering_heartbeat_seen = g_motion.diagnostics.drive_heartbeat_seen = 1;
    g_motion.diagnostics.steering_heartbeat_state = g_motion.diagnostics.drive_heartbeat_state = 5;
    g_motion.diagnostics.steering_heartbeat_ms = g_motion.diagnostics.drive_heartbeat_ms = 1000;
    g_motion.diagnostics.steering_position_seen = g_motion.diagnostics.left_rpm_seen = g_motion.diagnostics.right_rpm_seen = 1;
    g_motion.diagnostics.sdo_success_mask = 31;
    g_motion.diagnostics.steering_status_ms = 990;
    g_motion.diagnostics.drive_status_ms = 790; /* 210 ms old upon entering stop */
    g_motion.diagnostics.steering_position_ms = 900;
    g_motion.diagnostics.left_rpm_ms = 910; g_motion.diagnostics.right_rpm_ms = 920;
    g_motion.diagnostics.steering_status_word = 0x27; g_motion.diagnostics.drive_status_word = 0x21;
    g_motion.diagnostics.motion_priority = 1;
    g_motion.bench.phase = BENCH_ACTIVE;
    BenchSteering_Stop(&g_motion.bench, 1000, 0);
    g_motion.bench_turn = 1; g_motion.drive_turn = 0;
}

static void reply_status(PatrolCanFrame f, uint32_t now, uint16_t steering, uint16_t drive)
{
    uint16_t index = f.data[1] | (uint16_t)f.data[2] << 8;
    if (f.id == 0) return;
    uint8_t read = f.data[0] == 0x40;
    f.id -= 0x80;
    f.data[0] = read ? (index == 0x6041 ? 0x4B : 0x43) : 0x60;
    memset(f.data + 4, 0, 4);
    if (read && index == 0x6041) {
        uint16_t status = f.id == 0x581 ? steering : drive;
        f.data[4] = (uint8_t)status;
        f.data[5] = (uint8_t)(status >> 8);
    }
    PatrolRuntime_OnCanFrame(&f, now);
}

static void reply(PatrolCanFrame f, uint32_t now, uint8_t never_disable)
{
    reply_status(f, now, (never_disable || now < 1100) ? 0x27 : 0x21, 0x21);
}

/* Both axes enter STOPPING together. Node 1 acknowledges shutdown but
 * continues to report 0x2237. Node 2 must still receive both zero targets,
 * collect three independent speed pairs and disable before Node 1 times out. */
static void test_dual_stop(uint8_t diagnostics_due)
{
    PatrolCanFrame f, other;
    uint8_t owner, zero_writes = 0, drive_shutdown = 0;
    unsigned steering_reads = 0;
    PatrolDiagnostics* d = &g_motion.diagnostics;
    reset_fixture();
    g_motion.drive.phase = BENCH_ACTIVE;
    g_motion.drive.applied = g_motion.drive.applied_left = g_motion.drive.applied_right = 500;
    BenchDrive_Stop(&g_motion.drive, 1000, 0);
    g_motion.drive_turn = diagnostics_due; /* Either previous axis turn is possible. */
    g_motion.bench_turn = 0U;
    if (!diagnostics_due) {
        /* No feedback poll is due during the initial three writes. */
        d->drive_status_ms = 990;
        for (unsigned i = 0; i < PATROL_DIAG_SDO_ENTRY_COUNT; ++i) d->sdo_due_ms[i] = 1040U;
    }
    for (uint32_t now = 1000; now < 6000; now += 10) {
        if (now % 1000U == 0U) d->steering_heartbeat_ms = d->drive_heartbeat_ms = now;
        BenchSteering_Tick(&g_motion.bench, now, 0, 1, 0, 0);
        BenchDrive_Tick(&g_motion.drive, now, 0, 1, 0, d->left_actual_rpm,
                        d->right_actual_rpm, d->left_rpm_ms, d->right_rpm_ms);
        assert(g_motion.bench.phase == BENCH_STOPPING && !g_motion.drive.fault);
        PatrolDiagnosticsSnapshot s;
        PatrolDiagnostics_Snapshot(d, now, &s);
        assert(s.drive_status_fresh && s.steering_status_fresh &&
               s.drive_feedback_fresh && s.steering_feedback_fresh);
        assert(PatrolRuntime_Take(now, &f, &owner));
        if (now == 1000 || now == 1010) {
            assert(owner == 2 && f.id == 0x602 && f.data[1] == 0xFF &&
                   f.data[2] == (now == 1000 ? 0x60 : 0x68));
        } else if (now == 1020) {
            assert(zero_writes == 2 && !g_motion.drive.confirmations);
            assert(owner == 1 && f.id == 0x601 && f.data[0] == 0x2B &&
                   f.data[1] == 0x40 && f.data[2] == 0x60 && f.data[4] == 6);
        } else if (now == 1030 && diagnostics_due) {
            assert(owner == 0 && f.id == 0x602 && f.data[0] == 0x40 && f.data[1] == 0x41);
        }
        if (!f.id) {
            assert(owner == 2 && f.data[0] == 0x80 && f.data[1] == 2 && drive_shutdown);
            continue;
        }
        assert(!take(now + 1, &other)); /* Never open a second SDO transaction. */
        if (owner == 1 && f.data[0] == 0x40) ++steering_reads;
        if (owner == 2 && f.data[0] != 0x40) {
            assert(f.id == 0x602);
            if (f.data[1] == 0xFF) {
                assert(zero_writes < 2 && f.data[2] == (zero_writes ? 0x68 : 0x60));
                assert(f.data[0] == 0x23 && !memcmp(f.data + 4, (uint8_t[4]){0}, 4));
                ++zero_writes;
            } else {
                assert(zero_writes == 2 && !drive_shutdown && g_motion.drive.confirmations == 3);
                assert(f.data[1] == 0x40 && f.data[2] == 0x60 && f.data[4] == 6);
                drive_shutdown = 1;
            }
        }
        reply_status(f, now + 5, 0x2237, drive_shutdown ? 0x1011 : 0x1037);
    }
    assert(zero_writes == 2 && drive_shutdown && g_motion.drive.phase == BENCH_IDLE);
    assert(steering_reads && g_motion.bench.stop_ms == 1000);
    BenchSteering_Tick(&g_motion.bench, 6000, 0, 1, 0, 0);
    assert(g_motion.bench.phase == BENCH_FAULT && g_motion.bench.fault == 3);
}

/* The next write follows the matching ACK, even across multiple ticks. */
static void test_delayed_zero_acks(void)
{
    PatrolCanFrame left, right, next;
    uint8_t owner;
    reset_fixture();
    g_motion.drive.phase = BENCH_ACTIVE;
    BenchDrive_Stop(&g_motion.drive, 1000, 0);
    g_motion.diagnostics.drive_status_ms = 990;
    assert(PatrolRuntime_Take(1000, &left, &owner) && owner == 2);
    assert(left.data[1] == 0xFF && left.data[2] == 0x60);
    assert(!take(1080, &next));
    reply(left, 1089, 0);
    assert(PatrolRuntime_Take(1090, &right, &owner) && owner == 2);
    assert(right.data[1] == 0xFF && right.data[2] == 0x68);
    reply(left, 1095, 0); /* Duplicate left ACK cannot release the right write. */
    assert(!take(1170, &next));
    reply(right, 1179, 0);
    assert(PatrolRuntime_Take(1180, &next, &owner) && owner == 1);
    assert(next.id == 0x601 && next.data[0] == 0x2B && next.data[1] == 0x40 &&
           next.data[2] == 0x60 && next.data[4] == 6 && !g_motion.drive.confirmations);
    reply(next, 1185, 1);
    /* Slow ACKs consume the same 5000 ms budget. They never renew feedback. */
    assert(g_motion.bench.stop_ms == 1000U && g_motion.drive.started_ms == 1000U);
    PatrolDiagnosticsSnapshot s;
    PatrolDiagnostics_Snapshot(&g_motion.diagnostics, 1185, &s);
    assert(!s.steering_feedback_fresh && !s.drive_feedback_fresh);
    BenchSteering_Tick(&g_motion.bench, 5999, 0, 1, 0, 0);
    assert(g_motion.bench.phase == BENCH_STOPPING);
    BenchSteering_Tick(&g_motion.bench, 6000, 0, 1, 0, 0);
    assert(g_motion.bench.phase == BENCH_FAULT && g_motion.bench.fault == 3);
}

int main(void)
{
    PatrolCanFrame f;
    test_dual_stop(1);
    test_dual_stop(0);
    test_delayed_zero_acks();
    /* Near-expiry feedback wins the next CAN slot over queued motion writes. */
    reset_fixture();
    g_motion.bench.phase = BENCH_ACTIVE;
    g_motion.bench.step = 16U;
    g_motion.drive.phase = BENCH_ACTIVE;
    g_motion.drive.step = 12U;
    g_motion.bench_turn = g_motion.drive_turn = 1U;
    assert(take(1000, &f));
    assert(f.id == 0x602 && f.data[0] == 0x40 && f.data[1] == 0x41 && f.data[2] == 0x60);
    /*
     * A timed-out low-priority diagnostic transaction must release the next
     * bus slot to the urgent feedback read, not to a queued actuator write.
     */
    reset_fixture();
    g_motion.bench.phase = BENCH_ACTIVE;
    g_motion.bench.step = 16U;
    g_motion.drive.phase = BENCH_ACTIVE;
    g_motion.drive.step = 12U;
    g_motion.bench_turn = g_motion.drive_turn = 1U;
    g_motion.diagnostics.pending_valid = 1U;
    g_motion.diagnostics.pending_entry = 5U;
    g_motion.diagnostics.pending_sent_ms = 1000U;
    assert(!take(1059, &f));
    assert(take(1061, &f));
    assert(f.id == 0x602 && f.data[0] == 0x40 && f.data[1] == 0x41 && f.data[2] == 0x60);
    reset_fixture();
    assert(take(1000, &f));
    assert(f.id == 0x601 && f.data[1] == 0x40 && f.data[2] == 0x60 && f.data[4] == 6);
    assert(!take(1001, &f)); /* no second owner while shutdown waits */
    f = PatrolCanopen_SdoRead(1, 0x6040, 0); f.data[0] = 0x2B;
    reply(f, 1005, 0);
    assert(take(1010, &f));
    assert(f.id == 0x602 && f.data[1] == 0x41 && f.data[2] == 0x60);
    reply(f, 1015, 0);
    for (uint32_t now=1020; now<1200 && g_motion.bench.phase!=BENCH_IDLE; now+=10) {
        PatrolDiagnosticsSnapshot s;
        PatrolDiagnostics_Snapshot(&g_motion.diagnostics, now, &s);
        assert(s.drive_status_fresh && s.steering_status_fresh &&
               s.drive_feedback_fresh && s.steering_feedback_fresh);
        BenchSteering_Tick(&g_motion.bench, now, 0, 1, 0, 0);
        assert(g_motion.bench.phase != BENCH_FAULT);
        if (take(now, &f)) reply(f, now+5, 0);
    }
    assert(g_motion.bench.phase == BENCH_IDLE && !g_motion.bench.cut_power);
    /* Disable confirmation near the deadline must prioritize NMT over a due
       diagnostic read, including when the alternator points to diagnostics. */
    reset_fixture();
    assert(take(1000, &f)); reply(f, 1001, 0);
    assert(take(1010, &f)); reply(f, 1011, 0);
    assert(take(1180, &f)); reply(f, 1181, 0);
    assert(BenchSteering_StopFinishReady(&g_motion.bench));
    assert(!g_motion.bench_turn);
    g_motion.drive.phase = BENCH_ACTIVE;
    BenchDrive_Stop(&g_motion.drive, 1182, 0);
    assert(g_motion.drive_turn);
    BenchSteering_Tick(&g_motion.bench, 1200, 0, 1, 0, 0);
    assert(take(1200, &f));
    assert(f.id == 0 && f.data[0] == 0x80 && g_motion.bench.phase == BENCH_IDLE);
    /* A genuinely stuck shutdown still trips the bounded 5000 ms deadline. */
    reset_fixture();
    for (uint32_t now=1000; now<=6000; now+=10) {
        if (now % 1000U == 0U)
            g_motion.diagnostics.steering_heartbeat_ms = g_motion.diagnostics.drive_heartbeat_ms = now;
        BenchSteering_Tick(&g_motion.bench, now, 0, 1, 0, 0);
        if (g_motion.bench.phase == BENCH_FAULT) {
            assert(now == 6000U);
            break;
        }
        if (take(now, &f)) reply(f, now+5, 1);
    }
    assert(g_motion.bench.phase == BENCH_FAULT && g_motion.bench.fault == 3 && g_motion.bench.cut_power);
    /* Missing Node 2 responses still become stale, not artificially refreshed. */
    reset_fixture();
    assert(take(1000, &f)); reply(f, 1005, 0);
    assert(take(1010, &f));
    assert(!take(1011, &f));
    PatrolDiagnosticsSnapshot s;
    PatrolDiagnostics_Snapshot(&g_motion.diagnostics, 1051, &s);
    assert(!s.drive_status_fresh);
    BenchSteering_Tick(&g_motion.bench, 1051, 0, 0, 0, 0);
    assert(g_motion.bench.phase == BENCH_FAULT && g_motion.bench.cut_power);
    /*
     * A single temporarily stale feedback source must first request the
     * normal bounded stop sequence, not classify the drive actuator as failed.
     */
    reset_fixture();
    mock_power = 1U;
    mock_can_ready = 1U;
    mock_now = 1000U;
    g_motion.coordinate.valid = 1U;
    g_motion.bench.phase = BENCH_ACTIVE;
    g_motion.bench.step = 16U;
    g_motion.drive.phase = BENCH_ACTIVE;
    g_motion.drive.step = 12U;
    g_motion.feedback_gate_mask = 0U;
    mock_control.feedback.calibrated = 1U;
    mock_control.feedback.encoder_profile_ready = 1U;
    mock_control.feedback.encoder_range_valid = 1U;
    mock_control.feedback.steering_online = 1U;
    mock_control.feedback.drive_online = 1U;
    mock_control.feedback.power_ready = 0U;
    mock_control.feedback.feedback_ms = mock_now;
    /*
     * An explicit stop releases the session before the executor necessarily
     * enters STOPPING. A released session must not turn the ordered stop into
     * BenchDrive fault 3.
     */
    mock_control.session_active = mock_control.enable_request = 0U;
    mock_control.stop_reason = CHASSIS_STOP_EXPLICIT;
    mock_control.lease_deadline_ms = 0U;
    /* Stale selection from a prior stop must not move a new shutdown behind
       a diagnostic or the previous axis' next request. */
    g_motion.diagnostics.stop_priority = g_motion.drive_turn = 1U;
    g_motion.bench_turn = mock_sent = 0U;
    PatrolRuntime_Tick();
    assert(g_motion.drive.pending && g_motion.drive.index == 0x60FF && !g_motion.drive.read);
    assert(!g_motion.bench.pending && !g_motion.diagnostics.pending_valid);
    assert(mock_sent == 1 && mock_last_frame.id == 0x602 &&
           mock_last_frame.data[1] == 0xFF && mock_last_frame.data[2] == 0x60 &&
           !memcmp(mock_last_frame.data + 4, (uint8_t[4]){0}, 4));
    assert(g_motion.bench.phase == BENCH_STOPPING);
    assert(g_motion.drive.phase == BENCH_STOPPING);
    assert(!g_motion.bench.cut_power && !g_motion.drive.cut_power);
    assert(!mock_control.fault_latched && !mock_control.fault_pending);
    /* Subsequent ticks must keep the same stop classification. */
    assert(!mock_control.session_active);
    mock_now += 10U;
    PatrolRuntime_Tick();
    assert(g_motion.bench.phase == BENCH_STOPPING);
    assert(g_motion.drive.phase == BENCH_STOPPING);
    assert(!g_motion.bench.cut_power && !g_motion.drive.cut_power);
    assert(!mock_control.fault_latched && !mock_control.fault_pending);
    /* Once feedback is fresh, the same stop still completes without latching. */
    g_motion.feedback_gate_mask = 0U;
    mock_control.feedback.power_ready = 1U;
    mock_now += 10U;
    PatrolRuntime_Tick();
    assert(g_motion.bench.phase == BENCH_STOPPING);
    assert(g_motion.drive.phase == BENCH_STOPPING);
    assert(!g_motion.bench.cut_power && !g_motion.drive.cut_power);
    assert(!mock_control.fault_latched && !mock_control.fault_pending);
    /* A transient feedback gate also starts the same per-axis bounded stop. */
    reset_fixture();
    mock_power = 1U;
    mock_can_ready = 1U;
    mock_now = 1000U;
    g_motion.coordinate.valid = 1U;
    g_motion.bench.phase = BENCH_ACTIVE;
    g_motion.bench.step = 16U;
    g_motion.drive.phase = BENCH_ACTIVE;
    g_motion.drive.step = 12U;
    g_motion.feedback_gate_mask = 16U;
    mock_control.feedback.calibrated = 1U;
    mock_control.feedback.encoder_profile_ready = 1U;
    mock_control.feedback.encoder_range_valid = 1U;
    mock_control.feedback.steering_online = 1U;
    mock_control.feedback.drive_online = 1U;
    mock_control.feedback.power_ready = 0U;
    mock_control.feedback.feedback_ms = mock_now;
    mock_control.session_active = mock_control.enable_request = 1U;
    mock_control.stop_reason = CHASSIS_STOP_NONE;
    mock_control.lease_deadline_ms = mock_now + 1000U;
    PatrolRuntime_Tick();
    assert(g_motion.bench.phase == BENCH_STOPPING);
    assert(g_motion.drive.phase == BENCH_STOPPING);
    assert(!mock_control.fault_latched && !mock_control.fault_pending);
    g_motion.feedback_gate_mask = 0U;
    mock_now += 10U;
    PatrolRuntime_Tick();
    assert(g_motion.bench.phase == BENCH_STOPPING);
    assert(g_motion.drive.phase == BENCH_STOPPING);
    assert(!mock_control.fault_latched && !mock_control.fault_pending);
    /* Node loss remains a terminal fault and must bypass the ordered stop. */
    reset_fixture();
    mock_power = 1U;
    mock_now = 1000U;
    g_motion.bench.phase = BENCH_ACTIVE;
    g_motion.drive.phase = BENCH_ACTIVE;
    g_motion.feedback_gate_mask = 16U;
    mock_control.feedback.steering_online = 1U;
    mock_control.feedback.drive_online = 0U;
    mock_control.feedback.power_ready = 0U;
    mock_control.session_active = mock_control.enable_request = 0U;
    PatrolRuntime_Tick();
    assert(g_motion.bench.phase == BENCH_FAULT);
    assert(g_motion.drive.phase == BENCH_FAULT);
    assert(mock_control.fault_latched && !mock_power);
    /* Reset cannot energize outputs and must preserve the original evidence. */
    PatrolRuntime_Init(); mock_now=2000;
    g_motion.diagnostics.drive_status_word=0xBF;
    g_motion.diagnostics.drive_code_ms[0]=1950;
    g_motion.diagnostics.drive_code_ms[1]=0;
    PatrolRuntime_CaptureFault(1,13,4096);
    MotionFaultRecord before,after;
    assert(PatrolRuntime_GetFault(&before));
    assert(before.drive_sw==0xBF && before.left_code_age==50 && before.right_code_age==UINT32_MAX);
    mock_power=1; assert(!PatrolRuntime_ResetFault());
    mock_power=0; mock_ota=1; assert(!PatrolRuntime_ResetFault()); mock_ota=0;
    PatrolRuntime_Tick();
    assert(PatrolRuntime_FaultStorage()==1);
    assert(PatrolRuntime_ResetFault());
    assert(!mock_power && !mock_control.fault_latched && !mock_control.enable_request && !mock_permit);
    assert(PatrolRuntime_GetFault(&after) && memcmp(&before,&after,sizeof(before))==0);
    return 0;
}
