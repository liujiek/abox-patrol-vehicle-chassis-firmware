#ifndef PATROL_OTA_TARGET_H
#define PATROL_OTA_TARGET_H
#include <stddef.h>
#include <string.h>

typedef enum {
    PATROL_OTA_STM32_V2,
    PATROL_OTA_GD32_V1,
    PATROL_OTA_GD32_V3
} PatrolOtaTarget;

/* V1 and V3 share an MCU, but only V3 uses the NOR Boot. The protocol
 * parser checks the version syntax before the service selects a target. */
static inline int PatrolOtaTarget_VersionMatches(const char *version, PatrolOtaTarget target)
{
    const char *suffix;
    if (!version || !(suffix = strrchr(version, '-'))) return 0;
    switch (target) {
    case PATROL_OTA_GD32_V1:
        return strcmp(suffix, "-v1") == 0 || strcmp(suffix, "-gd") == 0;
    case PATROL_OTA_STM32_V2:
        /* Legacy STM32 revisions have no board suffix. */
        return (suffix[1] >= '0' && suffix[1] <= '9') ||
               strcmp(suffix, "-v2") == 0 || strcmp(suffix, "-st") == 0;
    case PATROL_OTA_GD32_V3:
        return strcmp(suffix, "-v3") == 0;
    default:
        return 0;
    }
}
#endif
