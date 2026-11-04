#include <stdint.h>
#include <stddef.h>
#include "motion_internal.h"
const uint32_t layout[] __attribute__((used,section(".layout")))={sizeof(ChassisFeedback),sizeof(ChassisControl),sizeof(SteeringCoordinate),sizeof(PatrolMotion),offsetof(ChassisFeedback,steering_angle_unavailable),offsetof(ChassisFeedback,motion_inhibited),offsetof(PatrolMotion,coordinate_preparing),offsetof(PatrolMotion,coordinate_calibration_center),offsetof(PatrolMotion,coordinate_prepare_ms)};
