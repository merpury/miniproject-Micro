#include <stdint.h>
#include <stdio.h>
#define STM32F411xE
#include "stm32f4xx.h"

char stringBuffer[64];

/* UART function */
void vdg_UART_TxString(char strOut[]) {
    for (uint8_t idx = 0; strOut[idx] != '\0'; idx++) {
        while ((USART2->SR & USART_SR_TXE) == 0);
        USART2->DR = strOut[idx];
    }
}

/* EXTI4 IRQ Handler for PB4 */
void EXTI4_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR4) {
        if ((GPIOB->IDR & GPIO_IDR_ID4) == 0) {
            GPIOA->ODR |= GPIO_ODR_OD5;   // LED ON
            sprintf(stringBuffer, "PB4 Start\r\n");
        } else {
            GPIOA->ODR &= ~GPIO_ODR_OD5;  // LED OFF
            sprintf(stringBuffer, "PB4 Start Released\r\n");
        }
        vdg_UART_TxString(stringBuffer);
        EXTI->PR = EXTI_PR_PR4; // clear pending
    }
}

/* EXTI3 IRQ Handler for PB3 */
void EXTI3_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR3) {
        if ((GPIOB->IDR & GPIO_IDR_ID3) == 0) {
            sprintf(stringBuffer, "PB3 Stop\r\n");
        } else {
            sprintf(stringBuffer, "PB3 Stop Released\r\n");
        }
        vdg_UART_TxString(stringBuffer);
        EXTI->PR = EXTI_PR_PR3; // clear pending
    }
}

/* EXTI5 IRQ Handler for PB5 */
void EXTI9_5_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR5) {
        if ((GPIOB->IDR & GPIO_IDR_ID5) == 0) {
            sprintf(stringBuffer, "PB5 Reset\r\n");
        } else {
            sprintf(stringBuffer, "PB5 Reset Released\r\n");
        }
        vdg_UART_TxString(stringBuffer);
        EXTI->PR = EXTI_PR_PR5; // clear pending
    }
}

int main(void) {
    /* --- Enable Clocks --- */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

    /* --- Setup GPIO --- */
    GPIOA->MODER &= ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3 | GPIO_MODER_MODER5);
    GPIOA->MODER |= (0b10 << GPIO_MODER_MODER2_Pos) | (0b10 << GPIO_MODER_MODER3_Pos) | (1 << GPIO_MODER_MODER5_Pos); // PA2,PA3 UART, PA5 LED output
    GPIOA->AFR[0] &= ~(GPIO_AFRL_AFRL2 | GPIO_AFRL_AFRL3);
    GPIOA->AFR[0] |= (0b0111 << GPIO_AFRL_AFSEL2_Pos) | (0b0111 << GPIO_AFRL_AFSEL3_Pos);

    GPIOB->MODER &= ~(GPIO_MODER_MODER3 | GPIO_MODER_MODER4 | GPIO_MODER_MODER5);
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPDR3 | GPIO_PUPDR_PUPDR4 | GPIO_PUPDR_PUPDR5);
    GPIOB->PUPDR |= (0b01 << GPIO_PUPDR_PUPD3_Pos) | (0b01 << GPIO_PUPDR_PUPD4_Pos) | (0b01 << GPIO_PUPDR_PUPD5_Pos); // pull-up

    /* --- USART2 Setup --- */
    USART2->CR1 &= ~USART_CR1_UE;
    USART2->CR1 &= ~USART_CR1_M;
    USART2->CR2 &= ~USART_CR2_STOP;
    USART2->BRR = 139;  // 115200 @ 16MHz
    USART2->CR1 |= USART_CR1_TE;
    USART2->CR1 |= USART_CR1_UE;

    /* --- Configure EXTI --- */
    SYSCFG->EXTICR[0] &= ~(SYSCFG_EXTICR1_EXTI3);
    SYSCFG->EXTICR[0] |= SYSCFG_EXTICR1_EXTI3_PB;  // กำหนดให้ EXTI3 ใช้พอร์ต PB
    
    SYSCFG->EXTICR[1] &= ~(SYSCFG_EXTICR2_EXTI4);
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI4_PB;
    
    SYSCFG->EXTICR[1] &= ~(SYSCFG_EXTICR2_EXTI5);
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI5_PB;

    EXTI->IMR |= EXTI_IMR_MR3 | EXTI_IMR_MR4 | EXTI_IMR_MR5;
    EXTI->FTSR |= EXTI_FTSR_TR3 | EXTI_FTSR_TR4 | EXTI_FTSR_TR5; // falling edge
    EXTI->RTSR |= EXTI_RTSR_TR3 | EXTI_RTSR_TR4 | EXTI_RTSR_TR5; // rising edge

    NVIC_EnableIRQ(EXTI3_IRQn);
    NVIC_EnableIRQ(EXTI4_IRQn);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
    NVIC_SetPriority(EXTI3_IRQn, 0);
    NVIC_SetPriority(EXTI4_IRQn, 0);
    NVIC_SetPriority(EXTI9_5_IRQn, 0);

    while(1){
        // idle, everything handled by interrupts
    }
}