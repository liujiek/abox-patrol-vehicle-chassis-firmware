#include "motion_internal.h"
#include <stddef.h>
__attribute__((section(".layout"))) const unsigned sizes[]={sizeof(ChassisFeedback),sizeof(ChassisControl),sizeof(SteeringCoordinate),sizeof(PatrolMotion),sizeof(BenchDrive),offsetof(ChassisControl,collision)};
