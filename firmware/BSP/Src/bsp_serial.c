#include "bsp_serial.h"

#include "misc.h"
#include "stm32f10x.h"

#define MOTOR_FRAME_CAPACITY 32u
#define PC_LINE_CAPACITY 96u
#define PC_TX_CAPACITY 512u
#define PC_SOFT_UART_BIT_TICKS 104u
#define PC_SOFT_UART_START_SAMPLE_TICKS 156u

typedef struct {
    USART_TypeDef *usart;
    DMA_Channel_TypeDef *dma_channel;
    uint32_t dma_flag;
    uint8_t dma_buffer[MOTOR_FRAME_CAPACITY];
    uint8_t ready_buffer[MOTOR_FRAME_CAPACITY];
    size_t ready_length;
    bool ready;
} serial_rx_state_t;

static serial_rx_state_t motor_states[2] = {
    {USART2, DMA1_Channel6, DMA1_FLAG_GL6, {0}, {0}, 0u, false},
    {USART3, DMA1_Channel3, DMA1_FLAG_GL3, {0}, {0}, 0u, false}
};
static serial_rx_state_t wrist_state = {
    USART1, DMA1_Channel5, DMA1_FLAG_GL5, {0}, {0}, 0u, false
};

static volatile char pc_build_buffer[PC_LINE_CAPACITY];
static volatile char pc_ready_buffer[PC_LINE_CAPACITY];
static volatile size_t pc_build_length;
static volatile bool pc_line_ready;
static volatile uint8_t pc_tx_buffer[PC_TX_CAPACITY];
static volatile size_t pc_tx_head;
static volatile size_t pc_tx_tail;
static volatile size_t pc_tx_count;
static volatile uint8_t pc_tx_byte;
static volatile uint8_t pc_tx_bit_index;
static volatile bool pc_tx_active;
static volatile uint8_t pc_rx_byte;
static volatile uint8_t pc_rx_bit_index;
static volatile bool pc_rx_active;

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

    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Pin = GPIO_Pin_1;
    GPIO_Init(GPIOA, &gpio);
    GPIO_ResetBits(GPIOA, GPIO_Pin_1);

    gpio.GPIO_Pin = GPIO_Pin_8;
    GPIO_Init(GPIOB, &gpio);
    GPIO_SetBits(GPIOB, GPIO_Pin_8);

    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Pin = GPIO_Pin_9;
    GPIO_Init(GPIOB, &gpio);
}

static void configure_usart(USART_TypeDef *usart)
{
    USART_InitTypeDef configuration;

    USART_StructInit(&configuration);
    configuration.USART_BaudRate = 115200u;
    configuration.USART_WordLength = USART_WordLength_8b;
    configuration.USART_StopBits = USART_StopBits_1;
    configuration.USART_Parity = USART_Parity_No;
    configuration.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    configuration.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(usart, &configuration);
    USART_Cmd(usart, ENABLE);
}

static void configure_rx_dma(serial_rx_state_t *state)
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

static void set_pc_rx_interrupt(bool enabled)
{
    if (enabled) {
        EXTI->IMR |= EXTI_Line9;
    }
    else {
        EXTI->IMR &= ~EXTI_Line9;
    }
}

static bool pc_tx_pop(uint8_t *byte)
{
    if (byte == NULL || pc_tx_count == 0u) {
        return false;
    }
    *byte = pc_tx_buffer[pc_tx_head];
    pc_tx_head = (pc_tx_head + 1u) % PC_TX_CAPACITY;
    --pc_tx_count;
    return true;
}

static void pc_tx_start(void)
{
    uint8_t byte;

    if (!pc_tx_pop(&byte)) {
        pc_tx_active = false;
        GPIO_SetBits(GPIOB, GPIO_Pin_8);
        TIM_Cmd(TIM3, DISABLE);
        return;
    }
    pc_tx_byte = byte;
    pc_tx_bit_index = 0u;
    pc_tx_active = true;
    GPIO_ResetBits(GPIOB, GPIO_Pin_8);
    TIM_SetCounter(TIM3, 0u);
    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    TIM_Cmd(TIM3, ENABLE);
}

static void pc_rx_accept_byte(uint8_t byte)
{
    size_t index;

    if (pc_line_ready) {
        return;
    }
    if (byte == '\r' || byte == '\n') {
        if (pc_build_length == 0u) {
            return;
        }
        for (index = 0u; index < pc_build_length; ++index) {
            pc_ready_buffer[index] = pc_build_buffer[index];
        }
        pc_ready_buffer[pc_build_length] = '\0';
        pc_build_length = 0u;
        pc_line_ready = true;
        return;
    }
    if (pc_build_length + 1u >= PC_LINE_CAPACITY) {
        pc_build_length = 0u;
        return;
    }
    pc_build_buffer[pc_build_length++] = (char)byte;
}

static void configure_soft_uart(void)
{
    EXTI_InitTypeDef exti;
    TIM_TimeBaseInitTypeDef timer;

    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = 71u;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_Period = PC_SOFT_UART_BIT_TICKS - 1u;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &timer);
    TIM_TimeBaseInit(TIM4, &timer);
    TIM_ARRPreloadConfig(TIM3, DISABLE);
    TIM_ARRPreloadConfig(TIM4, DISABLE);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource9);
    EXTI_StructInit(&exti);
    exti.EXTI_Line = EXTI_Line9;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);
    EXTI_ClearITPendingBit(EXTI_Line9);
}

static void configure_interrupts(void)
{
    NVIC_InitTypeDef interrupt;

    interrupt.NVIC_IRQChannelSubPriority = 0u;
    interrupt.NVIC_IRQChannelCmd = ENABLE;
    interrupt.NVIC_IRQChannelPreemptionPriority = 0u;
    interrupt.NVIC_IRQChannel = EXTI9_5_IRQn;
    NVIC_Init(&interrupt);
    interrupt.NVIC_IRQChannel = TIM3_IRQn;
    NVIC_Init(&interrupt);
    interrupt.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_Init(&interrupt);

    interrupt.NVIC_IRQChannelPreemptionPriority = 1u;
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
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2 |
                           RCC_APB1Periph_USART3 |
                           RCC_APB1Periph_TIM3 |
                           RCC_APB1Periph_TIM4, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    configure_gpio();
    configure_usart(USART1);
    configure_usart(USART2);
    configure_usart(USART3);
    configure_rx_dma(&motor_states[BSP_MOTOR_SHOULDER]);
    configure_rx_dma(&motor_states[BSP_MOTOR_ELBOW]);
    configure_rx_dma(&wrist_state);
    configure_soft_uart();
    configure_interrupts();
}

bool bsp_pc_take_line(char *line, size_t capacity)
{
    size_t index;

    if (line == NULL || capacity == 0u || !pc_line_ready) {
        return false;
    }
    set_pc_rx_interrupt(false);
    for (index = 0u; index + 1u < capacity && pc_ready_buffer[index] != '\0'; ++index) {
        line[index] = pc_ready_buffer[index];
    }
    line[index] = '\0';
    pc_line_ready = false;
    set_pc_rx_interrupt(true);
    return true;
}

void bsp_pc_write(const char *text)
{
    if (text == NULL) {
        return;
    }
    TIM_ITConfig(TIM3, TIM_IT_Update, DISABLE);
    while (*text != '\0' && pc_tx_count < PC_TX_CAPACITY) {
        pc_tx_buffer[pc_tx_tail] = (uint8_t)*text++;
        pc_tx_tail = (pc_tx_tail + 1u) % PC_TX_CAPACITY;
        ++pc_tx_count;
    }
    if (!pc_tx_active) {
        pc_tx_start();
    }
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);
}

bool bsp_motor_send(bsp_motor_t motor, const uint8_t *data, size_t length)
{
    serial_rx_state_t *state;
    size_t index;

    if (motor > BSP_MOTOR_ELBOW || data == NULL || length == 0u) {
        return false;
    }
    state = &motor_states[(unsigned int)motor];
    for (index = 0u; index < length; ++index) {
        while (USART_GetFlagStatus(state->usart, USART_FLAG_TXE) == RESET) {
        }
        USART_SendData(state->usart, data[index]);
    }
    while (USART_GetFlagStatus(state->usart, USART_FLAG_TC) == RESET) {
    }
    return true;
}

bool bsp_motor_take_frame(bsp_motor_t motor, uint8_t *frame,
                          size_t capacity, size_t *length)
{
    serial_rx_state_t *state;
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

bool bsp_wrist_send(const uint8_t *data, size_t length)
{
    size_t index;

    if (data == NULL || length == 0u) {
        return false;
    }
    GPIO_SetBits(GPIOA, GPIO_Pin_1);
    for (index = 0u; index < length; ++index) {
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
        }
        USART_SendData(USART1, data[index]);
    }
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {
    }
    GPIO_ResetBits(GPIOA, GPIO_Pin_1);
    return true;
}

bool bsp_wrist_take_frame(uint8_t *frame, size_t capacity, size_t *length)
{
    size_t index;

    if (frame == NULL || length == NULL || !wrist_state.ready ||
        capacity < wrist_state.ready_length) {
        return false;
    }
    USART_ITConfig(USART1, USART_IT_IDLE, DISABLE);
    for (index = 0u; index < wrist_state.ready_length; ++index) {
        frame[index] = wrist_state.ready_buffer[index];
    }
    *length = wrist_state.ready_length;
    wrist_state.ready = false;
    wrist_state.ready_length = 0u;
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
    return true;
}

static void handle_rx_idle(serial_rx_state_t *state)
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

void bsp_serial_usart1_irq(void)
{
    handle_rx_idle(&wrist_state);
}

void bsp_serial_usart2_irq(void)
{
    handle_rx_idle(&motor_states[BSP_MOTOR_SHOULDER]);
}

void bsp_serial_usart3_irq(void)
{
    handle_rx_idle(&motor_states[BSP_MOTOR_ELBOW]);
}

void bsp_serial_exti9_5_irq(void)
{
    if (EXTI_GetITStatus(EXTI_Line9) == RESET) {
        return;
    }
    EXTI_ClearITPendingBit(EXTI_Line9);
    if (pc_rx_active || GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) != Bit_RESET) {
        return;
    }
    pc_rx_active = true;
    pc_rx_byte = 0u;
    pc_rx_bit_index = 0u;
    set_pc_rx_interrupt(false);
    TIM_SetAutoreload(TIM4, PC_SOFT_UART_START_SAMPLE_TICKS - 1u);
    TIM_SetCounter(TIM4, 0u);
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    TIM_Cmd(TIM4, ENABLE);
}

void bsp_serial_tim3_irq(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) == RESET) {
        return;
    }
    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    if (pc_tx_bit_index < 8u) {
        if ((pc_tx_byte & (uint8_t)(1u << pc_tx_bit_index)) != 0u) {
            GPIO_SetBits(GPIOB, GPIO_Pin_8);
        }
        else {
            GPIO_ResetBits(GPIOB, GPIO_Pin_8);
        }
        ++pc_tx_bit_index;
    }
    else if (pc_tx_bit_index == 8u) {
        GPIO_SetBits(GPIOB, GPIO_Pin_8);
        ++pc_tx_bit_index;
    }
    else {
        pc_tx_start();
    }
}

void bsp_serial_tim4_irq(void)
{
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) == RESET) {
        return;
    }
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    if (pc_rx_bit_index < 8u) {
        if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) == Bit_SET) {
            pc_rx_byte |= (uint8_t)(1u << pc_rx_bit_index);
        }
        ++pc_rx_bit_index;
        TIM_SetAutoreload(TIM4, PC_SOFT_UART_BIT_TICKS - 1u);
        return;
    }
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) == Bit_SET) {
        pc_rx_accept_byte(pc_rx_byte);
    }
    pc_rx_active = false;
    TIM_Cmd(TIM4, DISABLE);
    TIM_SetAutoreload(TIM4, PC_SOFT_UART_BIT_TICKS - 1u);
    EXTI_ClearITPendingBit(EXTI_Line9);
    set_pc_rx_interrupt(true);
}
