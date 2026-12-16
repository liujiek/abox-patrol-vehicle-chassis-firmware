/* Reuse the public platform's simulated GD CAN peripherals. */
#define main abox_upstream_can_test_main
#include "../platform/tests/gd32f105_can_test.c"
#undef main
#include "patrol_can_config.h"

#ifdef ABOX_BOARD_V3
/* Exercise both stale remaps and preserve an unrelated AFIO setting. */
uint32_t test_afio_pcf0 = AFIO_PCF0_SWJ_CFG | AFIO_PCF0_CAN0_REMAP | AFIO_PCF0_CAN1_REMAP | 2U;
#endif

int main(void)
{
    static const ABoxCanConfig config = PATROL_CAN_CONFIG;
    clock_hz = 54000000U;
    assert(ABoxGdV1Can_Bind());
    assert(ABoxCanPort_Init(0U, &config));
    assert(last_bus == CAN0 && last_config.prescaler == 6U);
    assert(last_config.time_segment_1 == 14U && last_config.time_segment_2 == 1U);
    assert(standby_low == (1U << 15));
#ifdef ABOX_BOARD_V3
    assert(AFIO_PCF0 == ((2U << 24) | AFIO_PCF0_CAN1_REMAP | 2U));
#endif
    assert(ABoxCanPort_Init(1U, &config));
    assert(last_bus == CAN1 && last_config.prescaler == 6U);
    assert(last_config.auto_retrans == ENABLE && last_config.auto_bus_off_recovery == ENABLE);
    assert(standby_low == ((1U << 15) | (1U << 14)));
#ifdef ABOX_BOARD_V3
    assert(AFIO_PCF0 == ((2U << 24) | 2U));
#endif
    assert(ABoxCanPort_Stop(1U) && ABoxCanPort_Stop(0U));
    assert(!standby_low);
    return 0;
}
