#include "bsp_can.h"

#include <string.h>

#include "stm32f10x_can.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

static void configure_gpio(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_AFIO, ENABLE);

    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Pin = GPIO_Pin_12;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Pin = GPIO_Pin_11;
    GPIO_Init(GPIOA, &gpio);
}

static void configure_filter(void)
{
    CAN_FilterInitTypeDef filter;

    filter.CAN_FilterNumber = 0u;
    filter.CAN_FilterMode = CAN_FilterMode_IdMask;
    filter.CAN_FilterScale = CAN_FilterScale_32bit;
    filter.CAN_FilterIdHigh = 0u;
    filter.CAN_FilterIdLow = 0u;
    filter.CAN_FilterMaskIdHigh = 0u;
    filter.CAN_FilterMaskIdLow = 0u;
    filter.CAN_FilterFIFOAssignment = CAN_FIFO0;
    filter.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&filter);
}

void bsp_can_init(void)
{
    CAN_InitTypeDef configuration;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
    configure_gpio();
    CAN_DeInit(CAN1);
    CAN_StructInit(&configuration);
    configuration.CAN_TTCM = DISABLE;
    configuration.CAN_ABOM = ENABLE;
    configuration.CAN_AWUM = DISABLE;
    configuration.CAN_NART = DISABLE;
    configuration.CAN_RFLM = DISABLE;
    configuration.CAN_TXFP = DISABLE;
    configuration.CAN_Mode = CAN_Mode_Normal;
    configuration.CAN_SJW = CAN_SJW_1tq;
    configuration.CAN_BS1 = CAN_BS1_13tq;
    configuration.CAN_BS2 = CAN_BS2_4tq;
    configuration.CAN_Prescaler = 2u;
    CAN_Init(CAN1, &configuration);
    configure_filter();
}

bool bsp_can_send(uint16_t standard_id, const uint8_t *data)
{
    CanTxMsg message;
    uint8_t mailbox;

    if (data == NULL || standard_id > 0x7FFu) {
        return false;
    }

    memset(&message, 0, sizeof(message));
    message.StdId = standard_id;
    message.IDE = CAN_Id_Standard;
    message.RTR = CAN_RTR_Data;
    message.DLC = BSP_CAN_FRAME_LENGTH;
    memcpy(message.Data, data, BSP_CAN_FRAME_LENGTH);
    mailbox = CAN_Transmit(CAN1, &message);
    return mailbox != CAN_TxStatus_NoMailBox;
}

bool bsp_can_take_frame(bsp_can_frame_t *frame)
{
    CanRxMsg message;

    if (frame == NULL || CAN_MessagePending(CAN1, CAN_FIFO0) == 0u) {
        return false;
    }

    memset(&message, 0, sizeof(message));
    CAN_Receive(CAN1, CAN_FIFO0, &message);
    if (message.IDE != CAN_Id_Standard || message.RTR != CAN_RTR_Data ||
        message.DLC != BSP_CAN_FRAME_LENGTH) {
        return false;
    }

    frame->standard_id = (uint16_t)message.StdId;
    memcpy(frame->data, message.Data, BSP_CAN_FRAME_LENGTH);
    return true;
}

uint8_t bsp_can_last_error_code(void)
{
    return CAN_GetLastErrorCode(CAN1);
}

uint8_t bsp_can_transmit_error_count(void)
{
    return CAN_GetLSBTransmitErrorCounter(CAN1);
}

uint8_t bsp_can_receive_error_count(void)
{
    return CAN_GetReceiveErrorCounter(CAN1);
}
