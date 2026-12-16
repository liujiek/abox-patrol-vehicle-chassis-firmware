#ifndef PATROL_GD32_UART_STUB_H
#define PATROL_GD32_UART_STUB_H

#include "gd32_board_stub/gd32f10x.h"

#define GPIOD 3U
#define RCU_GPIOD 4U
#define GPIO_PIN_9  (1U << 9)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_11 (1U << 11)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_MODE_AF_PP 0x18U
#define GPIO_OSPEED_50MHZ 0x03U

typedef enum {
    USART0_IRQn, USART2_IRQn, UART3_IRQn, UART4_IRQn,
    DMA0_Channel1_IRQn, DMA0_Channel2_IRQn, DMA0_Channel3_IRQn, DMA0_Channel4_IRQn,
    DMA1_Channel2_IRQn, DMA1_Channel4_IRQn
} IRQn_Type;

void NVIC_SetPriority(IRQn_Type irq, uint32_t priority);
void NVIC_EnableIRQ(IRQn_Type irq);

#endif
