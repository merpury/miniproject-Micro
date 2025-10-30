//โค้ดการทำงาน buzzer TMB12A05 ที่ขา PB8
#include <stdint.h>
#include <stdio.h>
#define STM32F411xE
#include "stm32f4xx.h"

char stringBuffer[100];

// UART function
void vdg_UART_TxString(char strOut[]) {
    for (uint8_t idx = 0; strOut[idx] != '\0'; idx++) {
        while ((USART2->SR & USART_SR_TXE) == 0);
        USART2->DR = strOut[idx];
    }
}

// TMB12A05 Buzzer Warning Function
// Blinks PB8 15 times with countdown via UART
void tmb12a05_warning(void) {
    sprintf(stringBuffer, "WARNING MODE ACTIVATED!\r\n");
    vdg_UART_TxString(stringBuffer);

    for (int8_t count = 15; count > 0; count--) {
        // Send countdown to UART
        sprintf(stringBuffer, "Warning: %d\r\n", count);
        vdg_UART_TxString(stringBuffer);

        // Turn ON PB8 (Buzzer ON)
        GPIOB->ODR |= GPIO_ODR_OD8;

        // Delay (ON time)
        for(volatile uint32_t i = 0; i < 300000; i++);

        // Turn OFF PB8 (Buzzer OFF)
        GPIOB->ODR &= ~GPIO_ODR_OD8;

        // Delay (OFF time)
        for(volatile uint32_t i = 0; i < 300000; i++);
    }

    // Ensure buzzer is OFF at the end
    GPIOB->ODR &= ~GPIO_ODR_OD8;

    sprintf(stringBuffer, "WARNING MODE COMPLETED!\r\n");
    vdg_UART_TxString(stringBuffer);
}

// Initialize GPIO for PB8
void init_pb8_buzzer(void) {
    // Enable GPIOB clock
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

    // Setup PB8 as Output
    GPIOB->MODER &= ~(GPIO_MODER_MODER8);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER8_Pos); // Output mode
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT8; // Push-pull
    GPIOB->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED8_Pos); // High speed

    // Turn OFF PB8 initially
    GPIOB->ODR &= ~GPIO_ODR_OD8;
}

// Initialize UART2 (PA2 TX, PA3 RX)
void init_uart2(void) {
    // Enable clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    // Setup GPIO PA2, PA3 as UART
    GPIOA->MODER &= ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3);
    GPIOA->MODER |= (0b10 << GPIO_MODER_MODER2_Pos) | (0b10 << GPIO_MODER_MODER3_Pos);
    GPIOA->AFR[0] &= ~(GPIO_AFRL_AFRL2 | GPIO_AFRL_AFRL3);
    GPIOA->AFR[0] |= (0b0111 << GPIO_AFRL_AFSEL2_Pos) | (0b0111 << GPIO_AFRL_AFSEL3_Pos);

    // Setup USART2
    USART2->CR1 &= ~USART_CR1_UE;
    USART2->CR1 &= ~USART_CR1_M;
    USART2->CR2 &= ~USART_CR2_STOP;
    USART2->BRR = 139; // 115200 baud rate @16MHz APB1 clock
    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE; // Enable TX, RX
    USART2->CR1 |= USART_CR1_UE;
}

int main(void) {
    // Initialize peripherals
    init_uart2();
    init_pb8_buzzer();

    sprintf(stringBuffer, "TMB12A05 Buzzer Test on PB8\r\n");
    vdg_UART_TxString(stringBuffer);

    // Simulate warning mode
    uint8_t warning_mode = 1; // 1 = ON, 0 = OFF

    if (warning_mode == 1) {
        tmb12a05_warning();
    }

    sprintf(stringBuffer, "System Ready\r\n");
    vdg_UART_TxString(stringBuffer);

    while(1) {
        // Main loop
    }
}