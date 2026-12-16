#ifndef PATROL_CHASSIS_PHY_REMOTE_H
#define PATROL_CHASSIS_PHY_REMOTE_H

#include <stdint.h>

#include "patrol_canopen.h"

/* Physical T12 handset receiver on CAN2 (A8/A9). The steering/drive
 * controllers stay on CAN1 (A6/A7). The receiver publishes two standard
 * data frames:
 *   0x10A switch frame   : byte2 = A enable, byte3 = B (reserved)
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
// A 关闭撤销运动并禁止回中，保留动力输出。B 字节不执行动作。
uint8_t PatrolPhyRemote_OnFrame(const PatrolCanFrame* frame, uint32_t received_ms, uint32_t now_ms);

/* Caller holds the product control critical section. transport_healthy is the
 * CAN2 (remote bus) non-Bus-Off state. */
// 周期检查 T12 租约、开关流和安全条件。正常停车不切断动力。
void PatrolPhyRemote_Tick(uint32_t now_ms, uint8_t transport_healthy);

#endif
