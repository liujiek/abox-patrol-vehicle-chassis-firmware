/* Reuse the platform UART peripheral model with each product clock tree. */
#define ABoxF105Uart_ClockHz abox_upstream_test_clock
#define main abox_upstream_uart_test_main
#include "abox_f105_uart_test.c"
#undef main
#undef ABoxF105Uart_ClockHz
#include "abox_product_config.h"
#include "abox_serial_transaction.h"
#include "absolute_encoder.h"

uint32_t ABoxF105Uart_ClockHz(unsigned id)
{
#ifdef ABOX_MCU_GD32F105
    return id == 1U ? 108000000U : 54000000U;
#else
    return id == 1U ? 72000000U : 36000000U;
#endif
}

static void check_baud(unsigned id, uint32_t requested, uint32_t divisor)
{
    uint64_t actual_scaled = ABoxF105Uart_ClockHz(id);
    uint64_t target_scaled = (uint64_t)requested * divisor;
    uint64_t error = actual_scaled > target_scaled ? actual_scaled - target_scaled : target_scaled - actual_scaled;
    assert(uart[id].baud == divisor);
    assert(error * 1000U < target_scaled); /* less than 0.1 percent */
}

static unsigned tx_ticks;
static uint8_t last_byte;
static uint32_t encoder_tick(void *unused)
{
    (void)unused;
    /* The second tick is taken waiting for TC after writing the final byte. */
    assert(!(uart[5].control1 & ((1U << 4) | (1U << 5) | (1U << 8))));
    assert(!(uart[5].control3 & 1U));
    if (++tx_ticks == 2U) {
        assert(uart[5].data == last_byte);
        uart[5].status |= 0x7FU; /* TC, RXNE, IDLE and turnaround errors */
        ABoxUart_Irq(5U);
    }
    return tx_ticks;
}

static void encoder_exchange(ABoxSerialTransaction *serial, const uint8_t *request,
                             const uint8_t *reply, uint16_t size, uint8_t *out)
{
    uint16_t length;
    tx_ticks = 0U;
    last_byte = request[ABS_ENCODER_REQUEST_SIZE - 1U];
    uart[5].status = 1U << 7; /* TXE, no TC yet */
    assert(ABoxSerialTransaction_Begin(serial, request, ABS_ENCODER_REQUEST_SIZE, 30U));
    assert(tx_ticks == 2U && !(uart[5].status & 0x3FU));
    ABoxUart_Irq(5U);
    assert(ABoxSerialTransaction_Take(serial, out, ABS_ENCODER_RX_BUFFER_SIZE, &length) == 0);
    for (unsigned i = 0U; i < size; ++i) {
        uart[5].data = reply[i];
        uart[5].status = 1U << 5;
        ABoxUart_Irq(5U);
    }
    uart[5].status = 1U << 4;
    ABoxUart_Irq(5U);
    assert(ABoxSerialTransaction_Take(serial, out, ABS_ENCODER_RX_BUFFER_SIZE, &length) == 1);
    assert(length == size && !memcmp(out, reply, size));
    assert(ABoxSerialTransaction_End(serial));
}

static void check_encoder(void)
{
    ABoxSerialTransaction serial;
    uint8_t request[ABS_ENCODER_REQUEST_SIZE], out[ABS_ENCODER_RX_BUFFER_SIZE];
    uint8_t reply[ABS_ENCODER_RESPONSE_SIZE] = {1, 3, 4, 0x56, 0x78, 0x12, 0x34};
    uint16_t crc = AbsoluteEncoder_Crc16(reply, 7U);
    uint32_t count;
    reply[7] = (uint8_t)crc;
    reply[8] = (uint8_t)(crc >> 8);
    port.get_tick_ms = encoder_tick;
    assert(ABoxSerialTransaction_Init(&serial, 5U));
    AbsoluteEncoder_BuildReadRequest(request);
    encoder_exchange(&serial, request, reply, sizeof(reply), out);
    assert(AbsoluteEncoder_ParseResponse(out, sizeof(reply), &count) && count == 0x12345678U);
    AbsoluteEncoder_BuildWriteSingleRequest(3U, 42U, request);
    encoder_exchange(&serial, request, request, sizeof(request), out);
    assert(AbsoluteEncoder_ParseWriteSingleResponse(out, sizeof(request), 3U, 42U));
}

int main(void)
{
    const ABoxUartConfig modem = {ABOX_PRODUCT_MODEM_UART_BAUD, 8U, 1U,
                                  ABOX_UART_PARITY_NONE, ABOX_UART_FLOW_NONE, .mode = ABOX_UART_ASYNC};
    const ABoxUartConfig encoder = {ABOX_PRODUCT_BUS_UART_BAUD, 8U, 1U,
                                    ABOX_UART_PARITY_NONE, ABOX_UART_FLOW_NONE, .mode = ABOX_UART_ASYNC};
    assert(ABoxUart_Open(1U, &modem) && ABoxUart_IsConfig(1U, &modem));
    assert(ABoxUart_Open(5U, &encoder) && ABoxUart_IsConfig(5U, &encoder));
#ifdef ABOX_MCU_GD32F105
    check_baud(1U, modem.baud, 938U);
    check_baud(5U, encoder.baud, 2813U);
#else
    check_baud(1U, modem.baud, 625U);
    check_baud(5U, encoder.baud, 1875U);
#endif
    check_encoder();
    return 0;
}
