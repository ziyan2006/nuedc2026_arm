#include "bsp_serial.h"

#include "misc.h"
#include "stm32f10x_dma.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"

#define PC_LINE_CAPACITY 96u
#define MOTOR_FRAME_CAPACITY 24u

typedef struct {
    USART_TypeDef *usart;
    DMA_Channel_TypeDef *dma_channel;
    uint32_t dma_flag;
    uint8_t dma_buffer[MOTOR_FRAME_CAPACITY];
    uint8_t ready_buffer[MOTOR_FRAME_CAPACITY];
    volatile uint16_t ready_length;
    volatile bool ready;
} motor_serial_state_t;

static char pc_receive_buffer[PC_LINE_CAPACITY];
static char pc_ready_buffer[PC_LINE_CAPACITY];
static volatile uint16_t pc_receive_length;
static volatile bool pc_line_ready;
static volatile bool pc_overflow;

static motor_serial_state_t motor_states[2] = {
    {USART2, DMA1_Channel6, DMA1_FLAG_GL6, {0}, {0}, 0u, false},
    {USART3, DMA1_Channel3, DMA1_FLAG_GL3, {0}, {0}, 0u, false}
};

static void configure_gpio(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);

    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_2;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_10;
    GPIO_Init(GPIOB, &gpio);

    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_3;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_11;
    GPIO_Init(GPIOB, &gpio);
}

static void configure_usart(USART_TypeDef *usart, uint32_t baudrate)
{
    USART_InitTypeDef configuration;

    USART_StructInit(&configuration);
    configuration.USART_BaudRate = baudrate;
    configuration.USART_WordLength = USART_WordLength_8b;
    configuration.USART_StopBits = USART_StopBits_1;
    configuration.USART_Parity = USART_Parity_No;
    configuration.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    configuration.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(usart, &configuration);
    USART_Cmd(usart, ENABLE);
}

static void configure_motor_dma(motor_serial_state_t *state)
{
    DMA_InitTypeDef dma;

    DMA_DeInit(state->dma_channel);
    DMA_StructInit(&dma);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&state->usart->DR;
    dma.DMA_MemoryBaseAddr = (uint32_t)state->dma_buffer;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize = MOTOR_FRAME_CAPACITY;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_Priority = DMA_Priority_High;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(state->dma_channel, &dma);
    DMA_ClearFlag(state->dma_flag);
    DMA_Cmd(state->dma_channel, ENABLE);
    USART_DMACmd(state->usart, USART_DMAReq_Rx, ENABLE);
    USART_ITConfig(state->usart, USART_IT_IDLE, ENABLE);
}

static void configure_interrupts(void)
{
    NVIC_InitTypeDef interrupt;

    interrupt.NVIC_IRQChannelPreemptionPriority = 1u;
    interrupt.NVIC_IRQChannelSubPriority = 0u;
    interrupt.NVIC_IRQChannelCmd = ENABLE;

    interrupt.NVIC_IRQChannel = USART1_IRQn;
    NVIC_Init(&interrupt);
    interrupt.NVIC_IRQChannel = USART2_IRQn;
    NVIC_Init(&interrupt);
    interrupt.NVIC_IRQChannel = USART3_IRQn;
    NVIC_Init(&interrupt);
}

void bsp_serial_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2 | RCC_APB1Periph_USART3, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    configure_gpio();
    configure_usart(USART1, 115200u);
    configure_usart(USART2, 115200u);
    configure_usart(USART3, 115200u);
    configure_motor_dma(&motor_states[BSP_MOTOR_SHOULDER]);
    configure_motor_dma(&motor_states[BSP_MOTOR_ELBOW]);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    configure_interrupts();
}

bool bsp_pc_take_line(char *line, size_t capacity)
{
    size_t index;

    if (line == NULL || capacity == 0u || !pc_line_ready) {
        return false;
    }
    USART_ITConfig(USART1, USART_IT_RXNE, DISABLE);
    for (index = 0u; index + 1u < capacity && pc_ready_buffer[index] != '\0'; ++index) {
        line[index] = pc_ready_buffer[index];
    }
    line[index] = '\0';
    pc_line_ready = false;
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    return true;
}

void bsp_pc_write(const char *text)
{
    if (text == NULL) {
        return;
    }
    while (*text != '\0') {
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
        }
        USART_SendData(USART1, (uint16_t)(uint8_t)*text++);
    }
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {
    }
}

bool bsp_motor_send(bsp_motor_t motor, const uint8_t *data, size_t length)
{
    USART_TypeDef *usart;
    size_t index;

    if (motor > BSP_MOTOR_ELBOW || data == NULL || length == 0u) {
        return false;
    }
    usart = motor_states[(unsigned int)motor].usart;
    for (index = 0u; index < length; ++index) {
        while (USART_GetFlagStatus(usart, USART_FLAG_TXE) == RESET) {
        }
        USART_SendData(usart, data[index]);
    }
    while (USART_GetFlagStatus(usart, USART_FLAG_TC) == RESET) {
    }
    return true;
}

bool bsp_motor_set_baudrate(bsp_motor_t motor, uint32_t baudrate)
{
    motor_serial_state_t *state;
    volatile uint32_t status;

    if (motor > BSP_MOTOR_ELBOW || baudrate == 0u) {
        return false;
    }

    state = &motor_states[(unsigned int)motor];
    USART_ITConfig(state->usart, USART_IT_IDLE, DISABLE);
    USART_DMACmd(state->usart, USART_DMAReq_Rx, DISABLE);
    DMA_Cmd(state->dma_channel, DISABLE);
    state->ready = false;
    state->ready_length = 0u;
    status = state->usart->SR;
    status = state->usart->DR;
    (void)status;

    USART_Cmd(state->usart, DISABLE);
    configure_usart(state->usart, baudrate);
    configure_motor_dma(state);
    return true;
}

bool bsp_motor_take_frame(bsp_motor_t motor, uint8_t *frame,
                          size_t capacity, size_t *length)
{
    motor_serial_state_t *state;
    size_t index;

    if (motor > BSP_MOTOR_ELBOW || frame == NULL || length == NULL) {
        return false;
    }
    state = &motor_states[(unsigned int)motor];
    if (!state->ready || capacity < state->ready_length) {
        return false;
    }
    USART_ITConfig(state->usart, USART_IT_IDLE, DISABLE);
    for (index = 0u; index < state->ready_length; ++index) {
        frame[index] = state->ready_buffer[index];
    }
    *length = state->ready_length;
    state->ready = false;
    state->ready_length = 0u;
    USART_ITConfig(state->usart, USART_IT_IDLE, ENABLE);
    return true;
}

void bsp_serial_usart1_irq(void)
{
    uint8_t value;
    uint16_t index;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) == RESET) {
        return;
    }
    value = (uint8_t)USART_ReceiveData(USART1);
    if (value == '\r' || value == '\n') {
        if (!pc_overflow && pc_receive_length > 0u && !pc_line_ready) {
            for (index = 0u; index < pc_receive_length; ++index) {
                pc_ready_buffer[index] = pc_receive_buffer[index];
            }
            pc_ready_buffer[pc_receive_length] = '\0';
            pc_line_ready = true;
        }
        pc_receive_length = 0u;
        pc_overflow = false;
    }
    else if (!pc_overflow && !pc_line_ready) {
        if (pc_receive_length + 1u < PC_LINE_CAPACITY) {
            pc_receive_buffer[pc_receive_length++] = (char)value;
        }
        else {
            pc_overflow = true;
            pc_receive_length = 0u;
        }
    }
}

static void handle_motor_idle(motor_serial_state_t *state)
{
    uint16_t received;
    uint16_t index;
    volatile uint32_t status;

    if (USART_GetITStatus(state->usart, USART_IT_IDLE) == RESET) {
        return;
    }
    status = state->usart->SR;
    status = state->usart->DR;
    (void)status;
    DMA_Cmd(state->dma_channel, DISABLE);
    received = (uint16_t)(MOTOR_FRAME_CAPACITY -
                          DMA_GetCurrDataCounter(state->dma_channel));
    if (!state->ready && received > 0u) {
        for (index = 0u; index < received; ++index) {
            state->ready_buffer[index] = state->dma_buffer[index];
        }
        state->ready_length = received;
        state->ready = true;
    }
    DMA_ClearFlag(state->dma_flag);
    DMA_SetCurrDataCounter(state->dma_channel, MOTOR_FRAME_CAPACITY);
    DMA_Cmd(state->dma_channel, ENABLE);
}

void bsp_serial_usart2_irq(void)
{
    handle_motor_idle(&motor_states[BSP_MOTOR_SHOULDER]);
}

void bsp_serial_usart3_irq(void)
{
    handle_motor_idle(&motor_states[BSP_MOTOR_ELBOW]);
}
