#include "bsp_vision_uart.h"

#include <stdint.h>

#include "misc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

#define VISION_LINE_CAPACITY 160u

static char receive_buffer[VISION_LINE_CAPACITY];
static char ready_buffer[VISION_LINE_CAPACITY];
static volatile uint16_t receive_length;
static volatile bool line_ready;
static volatile bool overflow;

void bsp_vision_uart_init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef interrupt;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio);

    USART_StructInit(&usart);
    usart.USART_BaudRate = 115200u;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &usart);
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);

    interrupt.NVIC_IRQChannel = USART3_IRQn;
    interrupt.NVIC_IRQChannelPreemptionPriority = 1u;
    interrupt.NVIC_IRQChannelSubPriority = 0u;
    interrupt.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&interrupt);
}

bool bsp_vision_uart_take_line(char *line, size_t capacity)
{
    size_t index;

    if (line == NULL || capacity == 0u || !line_ready) {
        return false;
    }
    USART_ITConfig(USART3, USART_IT_RXNE, DISABLE);
    for (index = 0u; index + 1u < capacity && ready_buffer[index] != '\0'; ++index) {
        line[index] = ready_buffer[index];
    }
    line[index] = '\0';
    line_ready = false;
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    return true;
}

void bsp_vision_uart_write(const char *text)
{
    if (text == NULL) {
        return;
    }
    while (*text != '\0') {
        while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET) {
        }
        USART_SendData(USART3, (uint16_t)(uint8_t)*text++);
    }
    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET) {
    }
}

void bsp_vision_uart_irq(void)
{
    uint8_t value;
    uint16_t index;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) == RESET) {
        return;
    }
    value = (uint8_t)USART_ReceiveData(USART3);
    if (value == '\r' || value == '\n') {
        if (!overflow && receive_length > 0u && !line_ready) {
            for (index = 0u; index < receive_length; ++index) {
                ready_buffer[index] = receive_buffer[index];
            }
            ready_buffer[receive_length] = '\0';
            line_ready = true;
        }
        receive_length = 0u;
        overflow = false;
    }
    else if (!overflow && !line_ready) {
        if (receive_length + 1u < VISION_LINE_CAPACITY) {
            receive_buffer[receive_length++] = (char)value;
        }
        else {
            overflow = true;
            receive_length = 0u;
        }
    }
}
