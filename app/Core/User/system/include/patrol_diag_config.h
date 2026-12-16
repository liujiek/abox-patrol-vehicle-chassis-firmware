#ifndef PATROL_CHASSIS_DIAG_CONFIG_H
#define PATROL_CHASSIS_DIAG_CONFIG_H

#ifndef PATROL_EC800_AT_DIAG_UART5
#define PATROL_EC800_AT_DIAG_UART5 0U
#endif
/* The V3 encoder owns UART5 and the half-duplex transceiver direction pin. */
#if defined(ABOX_BOARD_V3) && (PATROL_EC800_AT_DIAG_UART5 || defined(PATROL_OTA_FIELD_PROGRESS_UART5))
#error "V3 UART5 is reserved for the RS485 encoder"
#endif
#ifndef PATROL_EC800_AT_TRACE
#define PATROL_EC800_AT_TRACE 0U
#endif

#endif
