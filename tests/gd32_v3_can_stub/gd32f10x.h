#ifndef PATROL_GD32_V3_CAN_STUB_H
#define PATROL_GD32_V3_CAN_STUB_H

#include "gd32_can_stub/gd32f10x.h"

extern uint32_t test_afio_pcf0;
#define AFIO_PCF0 test_afio_pcf0
#define AFIO_PCF0_CAN0_REMAP (3U << 13)
#define AFIO_PCF0_CAN1_REMAP (1U << 22)
#define AFIO_PCF0_SWJ_CFG    (7U << 24)

#endif
