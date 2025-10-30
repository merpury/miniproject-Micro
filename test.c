// Integrated System: Sensor Monitoring + Motor Control + Warning Mode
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

#define THRESHOLD 1333333

// Motor PWM parameters
#define PWM_PERIOD 50

// Warning parameters
#define TEMP_WARNING_THRESHOLD 31.0f
#define WARNING_COUNTDOWN 15

// Global variables for sensor readings
float temperature = 0.0f;
float lightintensity = 0.0f;
uint16_t resistor_value = 0;
bool system_ready = false;
uint8_t last_display_state = 0xFF;

// Motor control variables
volatile uint8_t motor_state = 0; // 0=STOP, 1=Slow, 2=Medium, 3=Fast
volatile uint8_t pwm_counter = 0;
bool motor_enabled = false;

// Warning mode variables
bool warning_mode_active = false;
bool warning_completed = false;
uint8_t stored_motor_state = 0;

/* UART function */
void vdg_UART_TxString(char strOut[]) {
    for (uint8_t idx = 0; strOut[idx] != '\0'; idx++) {
        while ((USART2->SR & USART_SR_TXE) == 0);
        USART2->DR = strOut[idx];
    }
}

// Function to blink PB6 LED continuously
void toggle_green_led(void) {
    GPIOB->ODR ^= GPIO_ODR_OD6;
}

// Function to display a digit on 7-segment display
void display_digit(char digit) {
    switch (digit) {
        case '0':
            GPIOC->ODR &= ~GPIO_ODR_OD7;
            GPIOA->ODR &= ~GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD10;
            GPIOA->ODR &= ~GPIO_ODR_OD9;
            break;
        case '1':
            GPIOC->ODR |= GPIO_ODR_OD7;
            GPIOA->ODR &= ~GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD10;
            GPIOA->ODR &= ~GPIO_ODR_OD9;
            break;
        case '2':
            GPIOC->ODR &= ~GPIO_ODR_OD7;
            GPIOA->ODR |= GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD10;
            GPIOA->ODR &= ~GPIO_ODR_OD9;
            break;
        case '3':
            GPIOC->ODR |= GPIO_ODR_OD7;
            GPIOA->ODR |= GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD10;
            GPIOA->ODR &= ~GPIO_ODR_OD9;
            break;
        default:
            GPIOC->ODR &= ~GPIO_ODR_OD7;
            GPIOA->ODR &= ~GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD10;
            GPIOA->ODR &= ~GPIO_ODR_OD9;
            break;
    }
}

// Motor control: Update PC5 with PWM based on motor_state
void update_motor_pwm(void) {
    if (!motor_enabled || !system_ready || warning_completed) {
        // Motor disabled or system not ready or warning completed
        GPIOC->ODR &= ~GPIO_ODR_OD5;
        return;
    }

    uint8_t duty_cycle = 0;
    uint8_t effective_motor_state = motor_state;

    // If in warning mode, adjust motor state according to conditions
    if (warning_mode_active) {
        if (stored_motor_state == 1) {
            effective_motor_state = 0; // Use Case 0 speed
        } else if (stored_motor_state == 2) {
            effective_motor_state = 1; // Use Case 1 speed
        } else if (stored_motor_state == 3) {
            effective_motor_state = 2; // Use Case 2 speed
        }
        // stored_motor_state == 0 remains as Case 0
    }

    switch(effective_motor_state) {
        case 0:
            // State 0: STOP - motor OFF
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

// Update motor state based on resistor value
void update_motor_state(void) {
    if (resistor_value <= 50) {
        motor_state = 0; // STOP
    } else if (resistor_value <= 2047) {
        motor_state = 1; // Slow
    } else if (resistor_value <= 3071) {
        motor_state = 2; // Medium
    } else {
        motor_state = 3; // Fast
    }
}

// Warning Mode Function with countdown
void execute_warning_mode(void) {
    warning_mode_active = true;
    warning_completed = false;

    sprintf(stringBuffer, "!!! WARNING MODE ACTIVATED - Temperature >= 31C !!!\r\n");
    vdg_UART_TxString(stringBuffer);

    // Turn ON PB9 (Cooling Fan) when entering warning mode
    GPIOB->ODR |= GPIO_ODR_OD9;
    sprintf(stringBuffer, "PB9 Cooling Fan ACTIVATED\r\n");
    vdg_UART_TxString(stringBuffer);

    // Countdown from 15 to 0
    for (int8_t count = WARNING_COUNTDOWN; count >= 0; count--) {
        sprintf(stringBuffer, "Warning Countdown: %d\r\n", count);
        vdg_UART_TxString(stringBuffer);

        // Turn ON PB8 (Buzzer ON)
        GPIOB->ODR |= GPIO_ODR_OD8;

        // Delay with motor PWM updates
        for(volatile uint32_t i = 0; i < 300000; i++) {
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        // Turn OFF PB8 (Buzzer OFF)
        GPIOB->ODR &= ~GPIO_ODR_OD8;

        // Delay with motor PWM updates
        for(volatile uint32_t i = 0; i < 300000; i++) {
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        // Read resistor value during countdown
        ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
        ADC1->SQR3 |= (4 << ADC_SQR3_SQ1_Pos);
        ADC1->CR2 |= ADC_CR2_SWSTART;
        while((ADC1->SR & ADC_SR_EOC) == 0);
        resistor_value = 4095 - ADC1->DR;

        // Store the current motor state for warning mode logic
        update_motor_state();
        stored_motor_state = motor_state;

        sprintf(stringBuffer, "Warning Mode - Current State: %d\r\n", stored_motor_state);
        vdg_UART_TxString(stringBuffer);
    }

    // Ensure buzzer is OFF at the end
    GPIOB->ODR &= ~GPIO_ODR_OD8;

    // Read temperature again after countdown
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (0 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ntc = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ntc = (RX * adc_voltage_ntc) / (VCC - adc_voltage_ntc);
    temperature = ((BETA * T0) / (T0 * log(r_ntc / R0) + BETA)) - 273.15f;

    sprintf(stringBuffer, "Final Temperature Check = %ld millidegree Celcius\r\n", (int32_t)(temperature * 1000.0f));
    vdg_UART_TxString(stringBuffer);

    // Check temperature after countdown
    if (temperature >= TEMP_WARNING_THRESHOLD) {
        // Temperature still >= 31C - STOP system
        sprintf(stringBuffer, "Temperature STILL >= 31C - System STOPPED!\r\n");
        vdg_UART_TxString(stringBuffer);

        warning_mode_active = false;
        warning_completed = true;
        system_ready = false;
        motor_enabled = false;
        last_display_state = 0xFF;

        GPIOB->ODR &= ~GPIO_ODR_OD6;
        GPIOA->ODR |= GPIO_ODR_OD6; // Red LED ON
        GPIOC->ODR &= ~GPIO_ODR_OD5; // Motor OFF
        GPIOB->ODR &= ~GPIO_ODR_OD9; // Cooling Fan OFF

        display_digit('X');
    } else {
        // Temperature < 31C - Continue normal operation
        sprintf(stringBuffer, "Temperature OK - Continue operation at current state\r\n");
        vdg_UART_TxString(stringBuffer);

        warning_mode_active = false;
        warning_completed = false;
        system_ready = true;
        motor_enabled = true;

        // Turn OFF cooling fan PB9
        GPIOB->ODR &= ~GPIO_ODR_OD9;
        sprintf(stringBuffer, "PB9 Cooling Fan DEACTIVATED\r\n");
        vdg_UART_TxString(stringBuffer);

        // Continue with current state
        sprintf(stringBuffer, "Continuing at State: %d\r\n", motor_state);
        vdg_UART_TxString(stringBuffer);
    }

    sprintf(stringBuffer, "WARNING MODE COMPLETED!\r\n");
    vdg_UART_TxString(stringBuffer);
}

// Function to read sensors
void readSensors() {
    // -------- Read NTC --------
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (0 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ntc = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ntc = (RX * adc_voltage_ntc) / (VCC - adc_voltage_ntc);
    temperature = ((BETA * T0) / (T0 * log(r_ntc / R0) + BETA)) - 273.15f;

    sprintf(stringBuffer, "Temperature = %ld millidegree Celcius\r\n", (int32_t)(temperature * 1000.0f));
    vdg_UART_TxString(stringBuffer);

    // -------- Read LDR --------
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (1 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ldr = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ldr = RX * (adc_voltage_ldr / (VREF - adc_voltage_ldr));
    float log_resistance = log10(r_ldr);
    float x = (log_resistance - OFFSET) / SLOPE;
    lightintensity = powf(10.0f, x);

    sprintf(stringBuffer, "Light intensity = %d Lux\r\n", (uint16_t)lightintensity);
    vdg_UART_TxString(stringBuffer);

    // Read resistor value from ADC channel 4 (PA4)
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (4 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    resistor_value = 4095 - ADC1->DR;

    sprintf(stringBuffer, "Resistor value = %d\r\n", resistor_value);
    vdg_UART_TxString(stringBuffer);

    // Update motor state based on resistor value
    update_motor_state();
    sprintf(stringBuffer, "Motor state = %d\r\n", motor_state);
    vdg_UART_TxString(stringBuffer);

    // Check if light intensity is too low and system is ready
    if (system_ready && lightintensity > 300.0f) {
        sprintf(stringBuffer, "Light intensity < 130 - Entering DRAWBACK MODE!\r\n");
        vdg_UART_TxString(stringBuffer);

        // Turn on buzzer
        GPIOB->ODR |= GPIO_ODR_OD8;

        // Delay for buzzer sound
        for(volatile uint32_t i = 0; i < 300000; i++) {
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        // Turn off buzzer
        GPIOB->ODR &= ~GPIO_ODR_OD8;

        // Enter STOP mode
        motor_state = 0; // Set to STOP
        system_ready = false;
        motor_enabled = false;

        // Turn off green LED
        GPIOB->ODR &= ~GPIO_ODR_OD6;

        // Turn on red LED
        GPIOA->ODR |= GPIO_ODR_OD6;

        // Stop motor
        GPIOC->ODR &= ~GPIO_ODR_OD5;

        display_digit('0');

        sprintf(stringBuffer, "DRAWBACK MODE - System STOPPED\r\n");
        vdg_UART_TxString(stringBuffer);

        return; // Exit after entering drawback mode
    }

    // Check for warning condition (only if not in drawback mode)
    if (system_ready && temperature >= TEMP_WARNING_THRESHOLD && !warning_mode_active && !warning_completed) {
        execute_warning_mode();
        return; // Exit after warning mode
    }

    // Update 7-segment display if system is ready
    if (system_ready && !warning_completed) {
        uint8_t current_state;
        if (resistor_value <= 1023) {
            current_state = 0;
            display_digit('0');
            sprintf(stringBuffer, "Displaying: 0\r\n");
        } else if (resistor_value <= 2047) {
            current_state = 1;
            display_digit('1');
            sprintf(stringBuffer, "Displaying: 1\r\n");
        } else if (resistor_value <= 3071) {
            current_state = 2;
            display_digit('2');
            sprintf(stringBuffer, "Displaying: 2\r\n");
        } else {
            current_state = 3;
            display_digit('3');
            sprintf(stringBuffer, "Displaying: 3\r\n");
        }
        vdg_UART_TxString(stringBuffer);

        // Check if state changed from 0
        if (last_display_state == 0 && current_state != 0) {
            GPIOB->ODR |= GPIO_ODR_OD6;
            sprintf(stringBuffer, "State changed from 0, LED steady ON\r\n");
            vdg_UART_TxString(stringBuffer);
        }
        last_display_state = current_state;
    } else if (warning_completed) {
        display_digit('X');
    }
}

/* EXTI4 IRQ Handler for PB4 - Start Button */
void EXTI4_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR4) {
        if ((GPIOB->IDR & GPIO_IDR_ID4) == 0) {
            sprintf(stringBuffer, "PB4 Start\r\n");
            vdg_UART_TxString(stringBuffer);

            // Reset warning flags
            warning_completed = false;
            warning_mode_active = false;

            GPIOA->ODR &= ~GPIO_ODR_OD6;

            readSensors();

            if (lightintensity > 0.0f && temperature > 0.0f) {
                sprintf(stringBuffer, "Conditions met: Light > 0 AND Temp > 0\r\n");
                vdg_UART_TxString(stringBuffer);

                system_ready = true;
                motor_enabled = true;
                sprintf(stringBuffer, "System READY - Motor ENABLED\r\n");
                vdg_UART_TxString(stringBuffer);

                GPIOB->ODR |= GPIO_ODR_OD6;
                last_display_state = 0;

                if (resistor_value <= 1023) {
                    display_digit('0');
                    sprintf(stringBuffer, "Displaying: 0\r\n");
                } else if (resistor_value <= 2047) {
                    display_digit('1');
                    sprintf(stringBuffer, "Displaying: 1\r\n");
                    last_display_state = 1;
                } else if (resistor_value <= 3071) {
                    display_digit('2');
                    sprintf(stringBuffer, "Displaying: 2\r\n");
                    last_display_state = 2;
                } else {
                    display_digit('3');
                    sprintf(stringBuffer, "Displaying: 3\r\n");
                    last_display_state = 3;
                }
                vdg_UART_TxString(stringBuffer);
            } else {
                sprintf(stringBuffer, "Conditions NOT met!\r\n");
                vdg_UART_TxString(stringBuffer);

                system_ready = false;
                motor_enabled = false;
                last_display_state = 0xFF;

                GPIOB->ODR &= ~GPIO_ODR_OD6;
                GPIOC->ODR &= ~GPIO_ODR_OD5;

                display_digit('X');
            }
        } else {
            sprintf(stringBuffer, "PB4 Start Released\r\n");
            vdg_UART_TxString(stringBuffer);
        }
        EXTI->PR = EXTI_PR_PR4;
    }
}

/* EXTI3 IRQ Handler for PB3 - Stop Button */
void EXTI3_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR3) {
        if ((GPIOB->IDR & GPIO_IDR_ID3) == 0) {
            sprintf(stringBuffer, "PB3 Stop\r\n");
            vdg_UART_TxString(stringBuffer);

            system_ready = false;
            motor_enabled = false;
            warning_mode_active = false;
            last_display_state = 0xFF;

            GPIOB->ODR &= ~GPIO_ODR_OD6;
            GPIOB->ODR &= ~GPIO_ODR_OD8; // Turn off buzzer
            GPIOA->ODR |= GPIO_ODR_OD6;
            GPIOC->ODR &= ~GPIO_ODR_OD5;

            display_digit('X');

            sprintf(stringBuffer, "Motor STOPPED\r\n");
            vdg_UART_TxString(stringBuffer);
        } else {
            sprintf(stringBuffer, "PB3 Stop Released\r\n");
            vdg_UART_TxString(stringBuffer);
        }
        EXTI->PR = EXTI_PR_PR3;
    }
}

/* EXTI5 IRQ Handler for PB5 - Reset Button */
void EXTI9_5_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR5) {
        if ((GPIOB->IDR & GPIO_IDR_ID5) == 0) {
            sprintf(stringBuffer, "PB5 Reset\r\n");
            vdg_UART_TxString(stringBuffer);

            system_ready = false;
            motor_enabled = false;
            warning_mode_active = false;
            warning_completed = false;
            last_display_state = 0xFF;

            GPIOB->ODR &= ~GPIO_ODR_OD6;
            GPIOB->ODR &= ~GPIO_ODR_OD8; // Turn off buzzer
            GPIOA->ODR &= ~GPIO_ODR_OD6;
            GPIOC->ODR &= ~GPIO_ODR_OD5;

            display_digit('X');

            sprintf(stringBuffer, "System RESET - Motor STOPPED\r\n");
            vdg_UART_TxString(stringBuffer);
        } else {
            sprintf(stringBuffer, "PB5 Reset Released\r\n");
            vdg_UART_TxString(stringBuffer);
        }
        EXTI->PR = EXTI_PR_PR5;
    }
}

int main(void) {
    // Enable clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;

    // Setup GPIO PA5 as Output LED
    GPIOA->MODER &= ~(GPIO_MODER_MODER5);
    GPIOA->MODER |= (0b01 << GPIO_MODER_MODER5_Pos);

    // Setup PA6 as Output LED (RED)
    GPIOA->MODER &= ~(GPIO_MODER_MODER6);
    GPIOA->MODER |= (0b01 << GPIO_MODER_MODER6_Pos);

    // Setup PB6 as Output LED (GREEN)
    GPIOB->MODER &= ~(GPIO_MODER_MODER6);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER6_Pos);

    // Setup PB8 as Output for Buzzer
    GPIOB->MODER &= ~(GPIO_MODER_MODER8);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER8_Pos);
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT8;
    GPIOB->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED8_Pos);

    // Setup PB9 as Output (for case 2,3 in warning mode)
    GPIOB->MODER &= ~(GPIO_MODER_MODER9);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER9_Pos);
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT9;
    GPIOB->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED9_Pos);

    // Setup PC5 as Output for Motor Control
    GPIOC->MODER &= ~(GPIO_MODER_MODER5);
    GPIOC->MODER |= (0b01 << GPIO_MODER_MODER5_Pos);
    GPIOC->OTYPER &= ~GPIO_OTYPER_OT5;
    GPIOC->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED5_Pos);

    // Setup GPIO PA2, PA3 as UART
    GPIOA->MODER &= ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3);
    GPIOA->MODER |= (0b10 << GPIO_MODER_MODER2_Pos) | (0b10 << GPIO_MODER_MODER3_Pos);
    GPIOA->AFR[0] &= ~(GPIO_AFRL_AFRL2 | GPIO_AFRL_AFRL3);
    GPIOA->AFR[0] |= (0b0111 << GPIO_AFRL_AFSEL2_Pos) | (0b0111 << GPIO_AFRL_AFSEL3_Pos);

    // Setup GPIO PB3, PB4, PB5 as input buttons with pull-up
    GPIOB->MODER &= ~(GPIO_MODER_MODER3 | GPIO_MODER_MODER4 | GPIO_MODER_MODER5);
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPDR3 | GPIO_PUPDR_PUPDR4 | GPIO_PUPDR_PUPDR5);
    GPIOB->PUPDR |= (0b01 << GPIO_PUPDR_PUPD3_Pos) | (0b01 << GPIO_PUPDR_PUPD4_Pos) | (0b01 << GPIO_PUPDR_PUPD5_Pos);

    // Setup 7-segment display pins
    GPIOA->MODER &= ~(GPIO_MODER_MODER8 | GPIO_MODER_MODER9);
    GPIOA->MODER |= (0b01 << GPIO_MODER_MODER8_Pos) | (0b01 << GPIO_MODER_MODER9_Pos);
    GPIOA->OTYPER &= ~(GPIO_OTYPER_OT8 | GPIO_OTYPER_OT9);
    GPIOA->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED8 | GPIO_OSPEEDR_OSPEED9);

    GPIOB->MODER &= ~(GPIO_MODER_MODER10);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER10_Pos);
    GPIOB->OTYPER &= ~(GPIO_OTYPER_OT10);
    GPIOB->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED10);

    GPIOC->MODER &= ~(GPIO_MODER_MODER7);
    GPIOC->MODER |= (0b01 << GPIO_MODER_MODER7_Pos);
    GPIOC->OTYPER &= ~(GPIO_OTYPER_OT7);
    GPIOC->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED7);

    // Setup USART2
    USART2->CR1 &= ~USART_CR1_UE;
    USART2->CR1 &= ~USART_CR1_M;
    USART2->CR2 &= ~USART_CR2_STOP;
    USART2->BRR = 139;
    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE;
    USART2->CR1 |= USART_CR1_UE;

    // Setup GPIO PA0, PA1, PA4 as analog for ADC
    GPIOA->MODER &= ~(GPIO_MODER_MODER0 | GPIO_MODER_MODER1 | GPIO_MODER_MODER4);
    GPIOA->MODER |= (0b11 << GPIO_MODER_MODER0_Pos) | (0b11 << GPIO_MODER_MODER1_Pos) | (0b11 << GPIO_MODER_MODER4_Pos);
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPDR0 | GPIO_PUPDR_PUPDR1 | GPIO_PUPDR_PUPDR4);

    // Enable ADC1
    ADC1->CR2 |= ADC_CR2_ADON;

    // Setup ADC channels
    ADC1->SMPR2 |= ADC_SMPR2_SMP0 | ADC_SMPR2_SMP1 | ADC_SMPR2_SMP4;
    ADC1->SQR1 &= ~(ADC_SQR1_L);
    ADC1->SQR1 |= (0 << ADC_SQR1_L_Pos);

    // Configure EXTI for buttons
    SYSCFG->EXTICR[0] &= ~(SYSCFG_EXTICR1_EXTI3);
    SYSCFG->EXTICR[0] |= SYSCFG_EXTICR1_EXTI3_PB;

    SYSCFG->EXTICR[1] &= ~(SYSCFG_EXTICR2_EXTI4);
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI4_PB;

    SYSCFG->EXTICR[1] &= ~(SYSCFG_EXTICR2_EXTI5);
    SYSCFG->EXTICR[1] |= SYSCFG_EXTICR2_EXTI5_PB;

    EXTI->IMR |= EXTI_IMR_MR3 | EXTI_IMR_MR4 | EXTI_IMR_MR5;
    EXTI->FTSR |= EXTI_FTSR_TR3 | EXTI_FTSR_TR4 | EXTI_FTSR_TR5;
    EXTI->RTSR |= EXTI_RTSR_TR3 | EXTI_RTSR_TR4 | EXTI_RTSR_TR5;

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

    // Initialize outputs
    display_digit('X');
    GPIOC->ODR &= ~GPIO_ODR_OD5; // Motor OFF initially
    GPIOB->ODR &= ~GPIO_ODR_OD8; // Buzzer OFF initially
    GPIOB->ODR &= ~GPIO_ODR_OD9; // PB9 OFF initially

    readSensors();

    sprintf(stringBuffer, "System initialized. Press PB4 to start.\r\n");
    vdg_UART_TxString(stringBuffer);

    while(1) {
        // Update motor PWM (called frequently for smooth PWM)
        update_motor_pwm();

        // Periodic sensor reading
        for(volatile uint32_t i = 0; i < THRESHOLD; ++i) {
            // Continue updating motor PWM during delay
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        readSensors();

        // If system is ready and display is at state 0, blink LED
        if (system_ready && last_display_state == 0 && !warning_mode_active) {
            toggle_green_led();
        }
    }
}