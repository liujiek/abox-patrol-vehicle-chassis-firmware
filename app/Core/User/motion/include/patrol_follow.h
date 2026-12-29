#ifndef PATROL_FOLLOW_H
#define PATROL_FOLLOW_H

#include <stdint.h>

/* 由接收端提供同一轮的新鲜坐标和方位角。单独测距、失配或超时必须传 NULL。 */
typedef struct {
    float x_m;
    float z_m;
    float azimuth_deg; /* A02 天线朝前、接线朝下，正值在车左。 */
} PatrolFollowFix;

enum { PATROL_FOLLOW_CONFIRMATIONS = 3, PATROL_FOLLOW_LIMIT_DEG = 85 };
enum { PATROL_FOLLOW_TRACKING, PATROL_FOLLOW_CENTERING, PATROL_FOLLOW_CENTERED };

/* 每次进入跟随从全零状态开始。定位确认与执行器的换向停车确认相互独立。 */
typedef struct {
    /* 两个有符号档位和两个计数器共占两字节，保持 V3 遥控状态的 RAM 预算。 */
    int8_t level : 4;       /* 车轮方向，左 -5..-1，直行 0，右 1..5 */
    int8_t speed_stage : 4; /* 前进 1，停车 0，后退 -1..-3 */
    uint8_t reverse_samples : 2;
    uint8_t angle_stop : 2; /* 超角停车至回中确认期间，不缓存行走请求。 */
    uint8_t clearance_remaining : 4; /* 极近停车后还需连续确认的有效距离样本数 */
} PatrolFollowState;

typedef struct {
    int32_t steering_mdeg;
    int16_t drive_rpm; /* 外轮基准，左右差速由 BenchDrive 根据实测转角执行。 */
    uint8_t hold_angle; /* 撤销待发转角并保持实测位置。 */
    uint8_t request_stop; /* 首次进入极近或超角保护时请求一次双轮停稳确认。 */
} PatrolFollowTarget;

/* 每个新配对只调用一次。失败时仅保留极近保护，调用方须撤销运动。定位不能延长遥控租约。 */
uint8_t PatrolFollow_Update(PatrolFollowState* state, const PatrolFollowFix* fix,
                            int32_t max_rpm, PatrolFollowTarget* target);

#endif
