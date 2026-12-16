#ifndef PATROL_ENCODER_V3_H
#define PATROL_ENCODER_V3_H

#include "abox_board_v3.h"

/* Adapt the fixed V3 RS485 port to ABoxSerialTransactionSend. The platform
 * holds PC6 through the last UART5 stop bit and drops it even on timeout. */
static inline int encoder_rs485_send(ABoxUartId uart, const uint8_t *data,
                                     uint16_t size, uint32_t timeout_ms)
{
    return uart == ABOX_BOARD_UART_RS485 && ABoxBoardV3_Rs485Send(data, size, timeout_ms);
}

#endif
