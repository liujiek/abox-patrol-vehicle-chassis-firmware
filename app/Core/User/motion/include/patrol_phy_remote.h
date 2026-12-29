#ifndef PATROL_CHASSIS_PHY_REMOTE_H
#define PATROL_CHASSIS_PHY_REMOTE_H

#include <stdint.h>

#include "patrol_canopen.h"

/* 仅 V3 产品构建启用。实测 B 为 0 关闭、2 开启。 */
#ifndef PATROL_T12_FOLLOW_ENABLED
#define PATROL_T12_FOLLOW_ENABLED 0
#endif
#if PATROL_T12_FOLLOW_ENABLED
#ifndef ABOX_BOARD_V3
#error "T12 following is only supported on the V3 board"
#endif
#include "patrol_a02.h"
#include "patrol_follow.h"
#define PATROL_T12_FOLLOW_FIX_TIMEOUT_MS PATROL_A02_FIX_TIMEOUT_MS
#define PATROL_T12_FOLLOW_MAX_RPM        2000
/* 调用方持有控制临界区，仅提交配对的定位结果。NULL 表示定位失效。
 * received_ms 是采集时间。定位不得自行开电、取得会话或延长 T12 租约。 */
void PatrolPhyRemote_OnFollowFix(const PatrolFollowFix* fix, uint32_t received_ms, uint32_t now_ms);
/* 运行层在控制锁内核对请求并通知到位。 */
uint8_t PatrolPhyRemote_FollowCenterRequested(uint32_t now_ms);
void PatrolPhyRemote_FollowCentered(uint32_t now_ms);
#endif

/* Physical T12 handset receiver on CAN2 (A8/A9). The steering/drive
 * controllers stay on CAN1 (A6/A7). The receiver publishes two standard
 * data frames:
 *   0x10A switch frame   : byte2 = A enable, byte3 = B (optional follow mode)
 *   0x10B joystick frame : byte0-1 = steering int16, byte4-5 = throttle int16
 * A rising edge may request power before acquiring a safe motion session.
 * A falling edge revokes control, stops both axes and inhibits auto-centering.
 * Only an explicit power-off or a protection/maintenance path cuts power.
 * ON during a stop or fault is discarded; release A before requesting again. */

#define PATROL_PHY_REMOTE_SWITCH_ID    0x10AU
#define PATROL_PHY_REMOTE_JOYSTICK_ID  0x10BU
#define PATROL_PHY_REMOTE_LEASE_MS     300U

// 清空 T12 接收和接管状态。首次有效 A 开启帧仍可请求上电。
void PatrolPhyRemote_Init(void);

/* Returns 1 when the frame is a physical-remote frame and was consumed by this
 * module. Called under the product control critical section on the CAN2 path. */
// A 关闭撤销运动并禁止回中，保留动力输出。启用跟随时 B 仅选择会话内的目标来源。
uint8_t PatrolPhyRemote_OnFrame(const PatrolCanFrame* frame, uint32_t received_ms, uint32_t now_ms);

/* Caller holds the product control critical section. transport_healthy is the
 * CAN2 (remote bus) non-Bus-Off state. */
// 周期检查 T12 租约、开关流和安全条件。正常停车不切断动力。
void PatrolPhyRemote_Tick(uint32_t now_ms, uint8_t transport_healthy);

#endif
