/*
 * HC-06 Bluetooth Classic SPP serial-interface driver.
 * STM32F407 UART4: PC10 TX, PC11 RX, AF8.
 * This module only receives bytes; command interpretation is in main.c.
 */
#include "bluetooth.h"
#include "stm32f4xx.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_usart.h"

#define BT_BAUD_RATE 9600U

void Bluetooth_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &gpio);

    USART_StructInit(&uart);
    uart.USART_BaudRate = BT_BAUD_RATE;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(UART4, &uart);
    USART_Cmd(UART4, ENABLE);
}

BluetoothRxStatus Bluetooth_Read(uint8_t *byte)
{
    uint32_t sr = UART4->SR;

    /* Reading SR then DR clears receive error flags. */
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
    {
        (void)UART4->DR;
        return BT_RX_ERROR;
    }

    if (!(sr & USART_SR_RXNE))
        return BT_RX_NONE;

    *byte = (uint8_t)(UART4->DR & 0xFFU);
    return BT_RX_BYTE;
}
