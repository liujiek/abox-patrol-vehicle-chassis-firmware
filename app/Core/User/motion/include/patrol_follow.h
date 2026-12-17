#ifndef PATROL_FOLLOW_H
#define PATROL_FOLLOW_H

#include <stdint.h>

/* 由接收端提供同一轮的新鲜坐标和方位角。单独测距、失配或超时必须传 NULL。 */
typedef struct {
    float x_m;
    float z_m;
    float azimuth_deg; /* A02 天线朝前、接线朝下，正值在车左。 */
} PatrolFollowFix;

/* 每次进入跟随从全零状态开始，两个滞回状态不跨会话保留。 */
typedef struct {
    int8_t level;     /* 车轮方向，左 -5..-1，直行 0，右 1..5 */
    uint8_t moving;
} PatrolFollowState;

typedef struct {
    int32_t steering_mdeg;
    int16_t drive_rpm; /* 外轮基准，左右差速由 BenchDrive 根据实测转角执行。 */
} PatrolFollowTarget;

/* 仅计算目标。失败时清空状态和目标，调用方须撤销跟随运动。定位数据不能延长遥控租约。 */
uint8_t PatrolFollow_Update(PatrolFollowState* state, const PatrolFollowFix* fix,
                            int32_t max_rpm, PatrolFollowTarget* target);

#endif
