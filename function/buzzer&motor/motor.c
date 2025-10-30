// ควบคุมมอเตอร์
#include <stdint.h>
#define STM32F411xE
#include "stm32f4xx.h"

#define PWM_PERIOD 50 // PWM period for speed control

volatile uint16_t adc_pa4 = 0;
volatile uint8_t current_state = 0; // 0, 1, 2, 3
volatile uint8_t pwm_counter = 0;

// ADC interrupt handler
void ADC_IRQHandler(void) {
    if (ADC1->SR & ADC_SR_EOC) {
        uint16_t raw_adc = ADC1->DR; // Read raw ADC value
        adc_pa4 = 4095 - raw_adc; // Reverse direction

        // Determine state based on ADC value (0-4095)
        if (adc_pa4 <= 50) {
            current_state = 0; // STOP - no movement
        } else if (adc_pa4 <= 2047) {
            current_state = 1; // Slow speed
        } else if (adc_pa4 <= 3071) {
            current_state = 2; // Medium speed
        } else {
            current_state = 3; // Fast speed
        }
    }
}

// Update PC5 with PWM based on speed state
void update_pc5_pwm(void) {
    uint8_t duty_cycle = 0;

    switch(current_state) {
        case 0:
            // State 0: OFF - no PWM
            GPIOC->ODR &= ~GPIO_ODR_OD5;
            return;

        case 1:
            // State 1: Slow speed - 33% duty cycle
            duty_cycle = PWM_PERIOD / 3;
            break;

        case 2:
            // State 2: Medium speed - 66% duty cycle
            duty_cycle = (PWM_PERIOD * 2) / 3;
            break;

        case 3:
            // State 3: Fast speed - 100% duty cycle (always ON)
            GPIOC->ODR |= GPIO_ODR_OD5;
            return;
    }

    // Generate PWM for states 1 and 2
    if (pwm_counter < duty_cycle) {
        GPIOC->ODR |= GPIO_ODR_OD5;
    } else {
        GPIOC->ODR &= ~GPIO_ODR_OD5;
    }

    pwm_counter++;
    if (pwm_counter >= PWM_PERIOD) {
        pwm_counter = 0;
    }
}

int main(void) {
    /* --- Setup peripheral clocks --- */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;

    /* --- Setup GPIO PC5 as Output --- */
    GPIOC->MODER &= ~(GPIO_MODER_MODER5);
    GPIOC->MODER |= (0b01 << GPIO_MODER_MODER5_Pos); // Output mode
    GPIOC->OTYPER &= ~GPIO_OTYPER_OT5; // Push-pull
    GPIOC->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED5_Pos); // High speed

    /* --- Setup GPIO PA4 as analog input (Potentiometer) --- */
    GPIOA->MODER &= ~GPIO_MODER_MODER4;
    GPIOA->MODER |= (0b11 << GPIO_MODER_MODER4_Pos);

    /* --- Setup ADC1 --- */
    ADC1->CR2 |= ADC_CR2_ADON; // Enable ADC
    ADC1->SMPR2 |= ADC_SMPR2_SMP4; // Sample time for channel 4
    ADC1->SQR1 &= ~(ADC_SQR1_L); // 1 conversion
    ADC1->SQR1 |= (0 << ADC_SQR1_L_Pos); // Length = 1
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1); // Clear SQ1
    ADC1->SQR3 |= (4 << ADC_SQR3_SQ1_Pos); // Channel 4 (PA4)
    ADC1->CR1 |= ADC_CR1_EOCIE; // Enable EOC interrupt

    /* --- Setup NVIC for ADC --- */
    NVIC_EnableIRQ(18); // ADC IRQ number
    NVIC_SetPriority(18, 0);

    // Turn off PC5 initially
    GPIOC->ODR &= ~GPIO_ODR_OD5;

    uint16_t adc_delay_counter = 0;

    while(1) {
        // Update PC5 with PWM (called frequently for smooth PWM)
        update_pc5_pwm();

        // Start ADC conversion periodically (every 1000 PWM cycles)
        adc_delay_counter++;
        if (adc_delay_counter >= 1000) {
            ADC1->CR2 |= ADC_CR2_SWSTART;
            adc_delay_counter = 0;
        }

        // Very small delay for PWM timing
        for(volatile uint32_t iter = 0; iter < 50; iter++);
    }
}