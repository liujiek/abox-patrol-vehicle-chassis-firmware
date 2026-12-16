#include <assert.h>
#include "patrol_ota_target.h"
int main(void)
{
    static const struct {
        const char *version;
        int v1, v2, v3;
    } cases[] = {
        {"patrol-chassis-0.2.112-gd", 1, 0, 0},
        {"patrol-chassis-0.2.112",    0, 1, 0},
        {"patrol-chassis-0.2.113-st", 0, 1, 0},
        {"patrol-chassis-0.2.114-v1", 1, 0, 0},
        {"patrol-chassis-0.2.114-v2", 0, 1, 0},
        {"patrol-chassis-0.2.114-v3", 0, 0, 1},
        {"patrol-chassis-0.2.114-v30", 0, 0, 0},
        {"", 0, 0, 0},
        {NULL, 0, 0, 0}
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        assert(PatrolOtaTarget_VersionMatches(cases[i].version, PATROL_OTA_GD32_V1) == cases[i].v1);
        assert(PatrolOtaTarget_VersionMatches(cases[i].version, PATROL_OTA_STM32_V2) == cases[i].v2);
        assert(PatrolOtaTarget_VersionMatches(cases[i].version, PATROL_OTA_GD32_V3) == cases[i].v3);
    }
    return 0;
}
