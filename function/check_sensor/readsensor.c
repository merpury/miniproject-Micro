#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#define STM32F411xE
#include "stm32f4xx.h"

char stringBuffer[100];

// NTC parameters
#define VREF 3.3f
#define VCC 3.3f
#define ADC_MAXRES 4095.0f
#define RX 10000.0f
#define R0 10000.0f
#define T0 298.15f
#define BETA 3950.0f

// LDR parameters
#define SLOPE -0.6875f
#define OFFSET 5.1276f

#define THRESHOLD  13333333

// Global variables for sensor readings
float temperature = 0.0f;
float lightintensity = 0.0f;

/* UART function */
void vdg_UART_TxString(char strOut[]) {
    for (uint8_t idx = 0; strOut[idx] != '\0'; idx++) {
        while ((USART2->SR & USART_SR_TXE) == 0);
        USART2->DR = strOut[idx];
    }
}

// Function to read sensors
void readSensors() {
    // -------- Read NTC --------
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (0 << ADC_SQR3_SQ1_Pos); // channel 0
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ntc = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ntc = (RX * adc_voltage_ntc) / (VCC - adc_voltage_ntc);
    temperature = ((BETA * T0) / (T0 * log(r_ntc / R0) + BETA)) - 273.15f;

    sprintf(stringBuffer, "Temperature = %ld millidegree Celcius\r\n", (int32_t)(temperature * 1000.0f));
    vdg_UART_TxString(stringBuffer);

    // -------- Read LDR --------
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (1 << ADC_SQR3_SQ1_Pos); // channel 1
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ldr = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ldr = RX * (adc_voltage_ldr / (VREF - adc_voltage_ldr));
    float log_resistance = log10(r_ldr);
    float x = (log_resistance - OFFSET) / SLOPE;
    lightintensity = powf(10.0f, x);

    sprintf(stringBuffer, "Light intensity = %d Lux\r\n", (uint16_t)lightintensity);
    vdg_UART_TxString(stringBuffer);
}

/* EXTI4 IRQ Handler for PB4 */
void EXTI4_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR4) {
        if ((GPIOB->IDR & GPIO_IDR_ID4) == 0) {
            sprintf(stringBuffer, "PB4 Start\r\n");
            vdg_UART_TxString(stringBuffer);

            // Read sensors
            readSensors();

            // Check conditions: light > 0 AND temp > 0
            if (lightintensity > 0.0f && temperature > 0.0f) {
                sprintf(stringBuffer, "Conditions met: Light > 0 AND Temp > 0\r\n");
                vdg_UART_TxString(stringBuffer);

                // Turn ON PB6 LED
                GPIOB->ODR |= GPIO_ODR_OD6;
            } else {
                sprintf(stringBuffer, "Conditions NOT met!\r\n");
                vdg_UART_TxString(stringBuffer);

                // Keep PB6 LED OFF
                GPIOB->ODR &= ~GPIO_ODR_OD6;
            }
        } else {
            sprintf(stringBuffer, "PB4 Start Released\r\n");
            vdg_UART_TxString(stringBuffer);
        }
        EXTI->PR = EXTI_PR_PR4; // clear pending
    }
}

/* EXTI3 IRQ Handler for PB3 */
void EXTI3_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR3) {
        if ((GPIOB->IDR & GPIO_IDR_ID3) == 0) {
            sprintf(stringBuffer, "PB3 Stop\r\n");
            vdg_UART_TxString(stringBuffer);

            // Turn OFF PB6 LED
            GPIOB->ODR &= ~GPIO_ODR_OD6;
        } else {
            sprintf(stringBuffer, "PB3 Stop Released\r\n");
            vdg_UART_TxString(stringBuffer);
        }
        EXTI->PR = EXTI_PR_PR3; // clear pending
    }
}

/* EXTI5 IRQ Handler for PB5 */
void EXTI9_5_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR5) {
        if ((GPIOB->IDR & GPIO_IDR_ID5) == 0) {
            sprintf(stringBuffer, "PB5 Reset\r\n");
            vdg_UART_TxString(stringBuffer);

            // Turn OFF PB6 LED
            GPIOB->ODR &= ~GPIO_ODR_OD6;
        } else {
            sprintf(stringBuffer, "PB5 Reset Released\r\n");
            vdg_UART_TxString(stringBuffer);
        }
        EXTI->PR = EXTI_PR_PR5; // clear pending
    }
}

int main(void) {
    // Enable clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;

    // Setup GPIO PA5 as Output LED
    GPIOA->MODER &= ~(GPIO_MODER_MODER5);
    GPIOA->MODER |= (0b01 << GPIO_MODER_MODER5_Pos); // Output

    // Setup PB6 as Output LED
    GPIOB->MODER &= ~(GPIO_MODER_MODER6);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER6_Pos); // Output

    // Setup GPIO PA2, PA3 as UART
    GPIOA->MODER &= ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3);
    GPIOA->MODER |= (0b10 << GPIO_MODER_MODER2_Pos) | (0b10 << GPIO_MODER_MODER3_Pos);
    GPIOA->AFR[0] &= ~(GPIO_AFRL_AFRL2 | GPIO_AFRL_AFRL3);
    GPIOA->AFR[0] |= (0b0111 << GPIO_AFRL_AFSEL2_Pos) | (0b0111 << GPIO_AFRL_AFSEL3_Pos);

    // Setup GPIO PB3, PB4, PB5 as input buttons with pull-up
    GPIOB->MODER &= ~(GPIO_MODER_MODER3 | GPIO_MODER_MODER4 | GPIO_MODER_MODER5);
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPDR3 | GPIO_PUPDR_PUPDR4 | GPIO_PUPDR_PUPDR5);
    GPIOB->PUPDR |= (0b01 << GPIO_PUPDR_PUPD3_Pos) | (0b01 << GPIO_PUPDR_PUPD4_Pos) | (0b01 << GPIO_PUPDR_PUPD5_Pos); // pull-up

    // Setup USART2
    USART2->CR1 &= ~USART_CR1_UE;
    USART2->CR1 &= ~USART_CR1_M;
    USART2->CR2 &= ~USART_CR2_STOP;
    USART2->BRR = 139;
    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE; // Enable TX, RX
    USART2->CR1 |= USART_CR1_UE;

    // Setup GPIO PA0 and PA1 as analog for ADC
    GPIOA->MODER &= ~(GPIO_MODER_MODER0 | GPIO_MODER_MODER1);
    GPIOA->MODER |= (0b11 << GPIO_MODER_MODER0_Pos) | (0b11 << GPIO_MODER_MODER1_Pos);
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPDR0 | GPIO_PUPDR_PUPDR1);

    // Enable ADC1
    ADC1->CR2 |= ADC_CR2_ADON;

    // Setup ADC channel 0 (NTC) and 1 (LDR)
    ADC1->SMPR2 |= ADC_SMPR2_SMP0 | ADC_SMPR2_SMP1;
    ADC1->SQR1 &= ~(ADC_SQR1_L);
    ADC1->SQR1 |= (0 << ADC_SQR1_L_Pos); // 1 conversion

    // Configure EXTI for buttons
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

    // Enable FPU
    SCB->CPACR |= (0b1111 << 20);
    __asm volatile ("dsb");
    __asm volatile ("isb");

    // Initial sensor read
    readSensors();

    sprintf(stringBuffer, "System ready. Press PB4 to start.\r\n");
    vdg_UART_TxString(stringBuffer);

    while(1) {
        // Everything handled by interrupts
        // Optionally read sensors periodically if needed
        for(volatile uint32_t i = 0; i < THRESHOLD; ++i);
        readSensors();
    }
}