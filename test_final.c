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
#define LIGHT_DRAWBACK_THRESHOLD 300.0f
#define WARNING_COUNTDOWN 15

// Stop event counters
typedef struct {
    uint16_t user_stop_count;
    uint16_t warning_stop_count;
    uint16_t drawback_stop_count;
} StopEventLog;

StopEventLog stop_log = {0, 0, 0};

// Global variables for sensor readings
float temperature = 0.0f;
float lightintensity = 0.0f;
uint16_t resistor_value = 0;
bool system_ready = false;
uint8_t last_display_state = 0xFF;

// Motor control variables
volatile uint8_t motor_state = 0;
volatile uint8_t pwm_counter = 0;
bool motor_enabled = false;

// Warning mode variables
volatile bool warning_mode_active = false;
volatile bool warning_interrupted = false;
bool warning_completed = false;
uint8_t stored_motor_state = 0;

// Button debounce
volatile bool button_processing = false;

/* UART function */
void vdg_UART_TxString(char strOut[]) {
    for (uint8_t idx = 0; strOut[idx] != '\0'; idx++) {
        while ((USART2->SR & USART_SR_TXE) == 0);
        USART2->DR = strOut[idx];
    }
}

void print_stop_log(void) {
    sprintf(stringBuffer, "\r\n=== STOP EVENT LOG ===\r\n");
    vdg_UART_TxString(stringBuffer);
    sprintf(stringBuffer, "[STATE] User Stop (count: %d)\r\n", stop_log.user_stop_count);
    vdg_UART_TxString(stringBuffer);
    sprintf(stringBuffer, "[STATE] Warning (count: %d)\r\n", stop_log.warning_stop_count);
    vdg_UART_TxString(stringBuffer);
    sprintf(stringBuffer, "[STATE] Drawback (count: %d)\r\n", stop_log.drawback_stop_count);
    vdg_UART_TxString(stringBuffer);
    sprintf(stringBuffer, "======================\r\n\r\n");
    vdg_UART_TxString(stringBuffer);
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
        GPIOC->ODR &= ~GPIO_ODR_OD5;
        return;
    }

    uint8_t duty_cycle = 0;
    uint8_t effective_motor_state = motor_state;

    if (warning_mode_active) {
        if (stored_motor_state == 1) {
            effective_motor_state = 0;
        } else if (stored_motor_state == 2) {
            effective_motor_state = 1;
        } else if (stored_motor_state == 3) {
            effective_motor_state = 2;
        }
    }

    switch(effective_motor_state) {
        case 0:
            GPIOC->ODR &= ~GPIO_ODR_OD5;
            return;

        case 1:
            duty_cycle = PWM_PERIOD / 3;
            break;

        case 2:
            duty_cycle = (PWM_PERIOD * 2) / 3;
            break;

        case 3:
            GPIOC->ODR |= GPIO_ODR_OD5;
            return;
    }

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
        motor_state = 0;
    } else if (resistor_value <= 2047) {
        motor_state = 1;
    } else if (resistor_value <= 3071) {
        motor_state = 2;
    } else {
        motor_state = 3;
    }
}

// Warning Mode Function with countdown
void execute_warning_mode(void) {
    warning_mode_active = true;
    warning_interrupted = false;
    warning_completed = false;

    sprintf(stringBuffer, "[MODE] WARNING - Temperature >= 31C\r\n");
    vdg_UART_TxString(stringBuffer);

    GPIOB->ODR |= GPIO_ODR_OD9;

    for (int8_t count = WARNING_COUNTDOWN; count >= 0; count--) {
        if (warning_interrupted) {
            sprintf(stringBuffer, "[EVENT] Warning Interrupted\r\n");
            vdg_UART_TxString(stringBuffer);
            GPIOB->ODR &= ~GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD9;
            warning_mode_active = false;
            return;
        }

        GPIOB->ODR |= GPIO_ODR_OD8;

        for(volatile uint32_t i = 0; i < 300000; i++) {
            if (warning_interrupted) {
                GPIOB->ODR &= ~GPIO_ODR_OD8;
                GPIOB->ODR &= ~GPIO_ODR_OD9;
                warning_mode_active = false;
                return;
            }
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        GPIOB->ODR &= ~GPIO_ODR_OD8;

        for(volatile uint32_t i = 0; i < 300000; i++) {
            if (warning_interrupted) {
                GPIOB->ODR &= ~GPIO_ODR_OD8;
                GPIOB->ODR &= ~GPIO_ODR_OD9;
                warning_mode_active = false;
                return;
            }
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
        ADC1->SQR3 |= (4 << ADC_SQR3_SQ1_Pos);
        ADC1->CR2 |= ADC_CR2_SWSTART;
        while((ADC1->SR & ADC_SR_EOC) == 0);
        resistor_value = 4095 - ADC1->DR;

        update_motor_state();
        stored_motor_state = motor_state;
    }

    GPIOB->ODR &= ~GPIO_ODR_OD8;

    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (0 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ntc = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ntc = (RX * adc_voltage_ntc) / (VCC - adc_voltage_ntc);
    temperature = ((BETA * T0) / (T0 * log(r_ntc / R0) + BETA)) - 273.15f;

    if (temperature >= TEMP_WARNING_THRESHOLD) {
        sprintf(stringBuffer, "[CONDITION] Temperature STILL >= 31C\r\n");
        vdg_UART_TxString(stringBuffer);
        sprintf(stringBuffer, "[STATE] System STOPPED - Warning\r\n");
        vdg_UART_TxString(stringBuffer);

        stop_log.warning_stop_count++;
        print_stop_log();

        warning_mode_active = false;
        warning_completed = true;
        system_ready = false;
        motor_enabled = false;
        last_display_state = 0xFF;

        GPIOB->ODR &= ~GPIO_ODR_OD6;
        GPIOA->ODR |= GPIO_ODR_OD6;
        GPIOC->ODR &= ~GPIO_ODR_OD5;
        GPIOB->ODR &= ~GPIO_ODR_OD9;

        display_digit('X');
    } else {
        sprintf(stringBuffer, "[CONDITION] Temperature OK\r\n");
        vdg_UART_TxString(stringBuffer);
        sprintf(stringBuffer, "[MODE] Continue Operation - State %d\r\n", motor_state);
        vdg_UART_TxString(stringBuffer);

        warning_mode_active = false;
        warning_completed = false;
        system_ready = true;
        motor_enabled = true;

        GPIOB->ODR &= ~GPIO_ODR_OD9;
    }
}

// Function to read sensors
void readSensors() {
    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (0 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ntc = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ntc = (RX * adc_voltage_ntc) / (VCC - adc_voltage_ntc);
    temperature = ((BETA * T0) / (T0 * log(r_ntc / R0) + BETA)) - 273.15f;

    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (1 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    float adc_voltage_ldr = (ADC1->DR * VREF) / ADC_MAXRES;
    float r_ldr = RX * (adc_voltage_ldr / (VREF - adc_voltage_ldr));
    float log_resistance = log10(r_ldr);
    float x = (log_resistance - OFFSET) / SLOPE;
    lightintensity = powf(10.0f, x);

    ADC1->SQR3 &= ~(ADC_SQR3_SQ1);
    ADC1->SQR3 |= (4 << ADC_SQR3_SQ1_Pos);
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while((ADC1->SR & ADC_SR_EOC) == 0);

    resistor_value = 4095 - ADC1->DR;

    update_motor_state();

    if (system_ready && lightintensity > LIGHT_DRAWBACK_THRESHOLD) {
        sprintf(stringBuffer, "[CONDITION] Light > 300 Lux\r\n");
        vdg_UART_TxString(stringBuffer);
        sprintf(stringBuffer, "[MODE] DRAWBACK\r\n");
        vdg_UART_TxString(stringBuffer);

        if (warning_mode_active) {
            warning_interrupted = true;
        }

        GPIOB->ODR |= GPIO_ODR_OD8;

        for(volatile uint32_t i = 0; i < 300000; i++) {
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        GPIOB->ODR &= ~GPIO_ODR_OD8;

        sprintf(stringBuffer, "[STATE] System STOPPED - Drawback\r\n");
        vdg_UART_TxString(stringBuffer);

        stop_log.drawback_stop_count++;
        print_stop_log();

        motor_state = 0;
        system_ready = false;
        motor_enabled = false;
        warning_mode_active = false;
        warning_completed = false;

        GPIOB->ODR &= ~GPIO_ODR_OD6;
        GPIOA->ODR |= GPIO_ODR_OD6;
        GPIOC->ODR &= ~GPIO_ODR_OD5;
        GPIOB->ODR &= ~GPIO_ODR_OD9;

        display_digit('0');

        return;
    }

    if (system_ready && temperature >= TEMP_WARNING_THRESHOLD && !warning_mode_active && !warning_completed) {
        execute_warning_mode();
        return;
    }

    if (system_ready && !warning_completed) {
        uint8_t current_state;
        if (resistor_value <= 1023) {
            current_state = 0;
            display_digit('0');
        } else if (resistor_value <= 2047) {
            current_state = 1;
            display_digit('1');
        } else if (resistor_value <= 3071) {
            current_state = 2;
            display_digit('2');
        } else {
            current_state = 3;
            display_digit('3');
        }

        if (last_display_state == 0 && current_state != 0) {
            GPIOB->ODR |= GPIO_ODR_OD6;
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
            if (button_processing) {
                EXTI->PR = EXTI_PR_PR4;
                return;
            }
            button_processing = true;

            sprintf(stringBuffer, "[BUTTON] Start Pressed\r\n");
            vdg_UART_TxString(stringBuffer);

            warning_completed = false;
            warning_mode_active = false;
            warning_interrupted = false;

            GPIOA->ODR &= ~GPIO_ODR_OD6;

            readSensors();

            if (lightintensity > 0.0f && temperature > 0.0f) {
                sprintf(stringBuffer, "[CONDITION] Light > 0 AND Temp > 0\r\n");
                vdg_UART_TxString(stringBuffer);
                sprintf(stringBuffer, "[MODE] System READY\r\n");
                vdg_UART_TxString(stringBuffer);

                system_ready = true;
                motor_enabled = true;

                GPIOB->ODR |= GPIO_ODR_OD6;
                last_display_state = 0;

                if (resistor_value <= 1023) {
                    display_digit('0');
                } else if (resistor_value <= 2047) {
                    display_digit('1');
                    last_display_state = 1;
                } else if (resistor_value <= 3071) {
                    display_digit('2');
                    last_display_state = 2;
                } else {
                    display_digit('3');
                    last_display_state = 3;
                }
            } else {
                sprintf(stringBuffer, "[CONDITION] Start Conditions NOT Met\r\n");
                vdg_UART_TxString(stringBuffer);

                system_ready = false;
                motor_enabled = false;
                last_display_state = 0xFF;

                GPIOB->ODR &= ~GPIO_ODR_OD6;
                GPIOC->ODR &= ~GPIO_ODR_OD5;

                display_digit('X');
            }

            button_processing = false;
        }
        EXTI->PR = EXTI_PR_PR4;
    }
}

/* EXTI3 IRQ Handler for PB3 - Stop Button */
void EXTI3_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR3) {
        if ((GPIOB->IDR & GPIO_IDR_ID3) == 0) {
            if (button_processing) {
                EXTI->PR = EXTI_PR_PR3;
                return;
            }
            button_processing = true;

            sprintf(stringBuffer, "[BUTTON] Stop Pressed\r\n");
            vdg_UART_TxString(stringBuffer);

            if (warning_mode_active) {
                warning_interrupted = true;
            }

            sprintf(stringBuffer, "[STATE] System STOPPED - User Stop\r\n");
            vdg_UART_TxString(stringBuffer);

            stop_log.user_stop_count++;
            print_stop_log();

            system_ready = false;
            motor_enabled = false;
            warning_mode_active = false;
            last_display_state = 0xFF;

            GPIOB->ODR &= ~GPIO_ODR_OD6;
            GPIOB->ODR &= ~GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD9;
            GPIOA->ODR |= GPIO_ODR_OD6;
            GPIOC->ODR &= ~GPIO_ODR_OD5;

            display_digit('X');

            button_processing = false;
        }
        EXTI->PR = EXTI_PR_PR3;
    }
}

/* EXTI5 IRQ Handler for PB5 - Reset Button */
void EXTI9_5_IRQHandler(void){
    if (EXTI->PR & EXTI_PR_PR5) {
        if ((GPIOB->IDR & GPIO_IDR_ID5) == 0) {
            if (button_processing) {
                EXTI->PR = EXTI_PR_PR5;
                return;
            }
            button_processing = true;

            sprintf(stringBuffer, "[BUTTON] Reset Pressed\r\n");
            vdg_UART_TxString(stringBuffer);

            if (warning_mode_active) {
                warning_interrupted = true;
            }

            sprintf(stringBuffer, "[STATE] System RESET\r\n");
            vdg_UART_TxString(stringBuffer);

            stop_log.user_stop_count = 0;
            stop_log.warning_stop_count = 0;
            stop_log.drawback_stop_count = 0;

            sprintf(stringBuffer, "[LOG] Stop Event Counters RESET\r\n");
            vdg_UART_TxString(stringBuffer);
            print_stop_log();

            system_ready = false;
            motor_enabled = false;
            warning_mode_active = false;
            warning_completed = false;
            last_display_state = 0xFF;

            GPIOB->ODR &= ~GPIO_ODR_OD6;
            GPIOB->ODR &= ~GPIO_ODR_OD8;
            GPIOB->ODR &= ~GPIO_ODR_OD9;
            GPIOA->ODR &= ~GPIO_ODR_OD6;
            GPIOC->ODR &= ~GPIO_ODR_OD5;

            display_digit('X');

            button_processing = false;
        }
        EXTI->PR = EXTI_PR_PR5;
    }
}

int main(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;

    GPIOA->MODER &= ~(GPIO_MODER_MODER5);
    GPIOA->MODER |= (0b01 << GPIO_MODER_MODER5_Pos);

    GPIOA->MODER &= ~(GPIO_MODER_MODER6);
    GPIOA->MODER |= (0b01 << GPIO_MODER_MODER6_Pos);

    GPIOB->MODER &= ~(GPIO_MODER_MODER6);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER6_Pos);

    GPIOB->MODER &= ~(GPIO_MODER_MODER8);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER8_Pos);
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT8;
    GPIOB->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED8_Pos);

    GPIOB->MODER &= ~(GPIO_MODER_MODER9);
    GPIOB->MODER |= (0b01 << GPIO_MODER_MODER9_Pos);
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT9;
    GPIOB->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED9_Pos);

    GPIOC->MODER &= ~(GPIO_MODER_MODER5);
    GPIOC->MODER |= (0b01 << GPIO_MODER_MODER5_Pos);
    GPIOC->OTYPER &= ~GPIO_OTYPER_OT5;
    GPIOC->OSPEEDR |= (0b11 << GPIO_OSPEEDR_OSPEED5_Pos);

    GPIOA->MODER &= ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3);
    GPIOA->MODER |= (0b10 << GPIO_MODER_MODER2_Pos) | (0b10 << GPIO_MODER_MODER3_Pos);
    GPIOA->AFR[0] &= ~(GPIO_AFRL_AFRL2 | GPIO_AFRL_AFRL3);
    GPIOA->AFR[0] |= (0b0111 << GPIO_AFRL_AFSEL2_Pos) | (0b0111 << GPIO_AFRL_AFSEL3_Pos);

    GPIOB->MODER &= ~(GPIO_MODER_MODER3 | GPIO_MODER_MODER4 | GPIO_MODER_MODER5);
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPDR3 | GPIO_PUPDR_PUPDR4 | GPIO_PUPDR_PUPDR5);
    GPIOB->PUPDR |= (0b01 << GPIO_PUPDR_PUPD3_Pos) | (0b01 << GPIO_PUPDR_PUPD4_Pos) | (0b01 << GPIO_PUPDR_PUPD5_Pos);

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

    USART2->CR1 &= ~USART_CR1_UE;
    USART2->CR1 &= ~USART_CR1_M;
    USART2->CR2 &= ~USART_CR2_STOP;
    USART2->BRR = 139;
    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE;
    USART2->CR1 |= USART_CR1_UE;

    GPIOA->MODER &= ~(GPIO_MODER_MODER0 | GPIO_MODER_MODER1 | GPIO_MODER_MODER4);
    GPIOA->MODER |= (0b11 << GPIO_MODER_MODER0_Pos) | (0b11 << GPIO_MODER_MODER1_Pos) | (0b11 << GPIO_MODER_MODER4_Pos);
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPDR0 | GPIO_PUPDR_PUPDR1 | GPIO_PUPDR_PUPDR4);

    ADC1->CR2 |= ADC_CR2_ADON;

    ADC1->SMPR2 |= ADC_SMPR2_SMP0 | ADC_SMPR2_SMP1 | ADC_SMPR2_SMP4;
    ADC1->SQR1 &= ~(ADC_SQR1_L);
    ADC1->SQR1 |= (0 << ADC_SQR1_L_Pos);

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
    NVIC_EnableIRQ(EXTI4_IRQ
    NVIC_EnableIRQ(EXTI3_IRQn);
    NVIC_EnableIRQ(EXTI4_IRQn);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
    NVIC_SetPriority(EXTI3_IRQn, 0);
    NVIC_SetPriority(EXTI4_IRQn, 0);
    NVIC_SetPriority(EXTI9_5_IRQn, 0);

    SCB->CPACR |= (0b1111 << 20);
    __asm volatile ("dsb");
    __asm volatile ("isb");

    display_digit('X');
    GPIOC->ODR &= ~GPIO_ODR_OD5;
    GPIOB->ODR &= ~GPIO_ODR_OD8;
    GPIOB->ODR &= ~GPIO_ODR_OD9;

    sprintf(stringBuffer, "[SYSTEM] Initialized\r\n");
    vdg_UART_TxString(stringBuffer);
    print_stop_log();

    while(1) {
        update_motor_pwm();

        for(volatile uint32_t i = 0; i < THRESHOLD; ++i) {
            if (i % 1000 == 0) {
                update_motor_pwm();
            }
        }

        readSensors();

        if (system_ready && last_display_state == 0 && !warning_mode_active) {
            toggle_green_led();
        }
    }
}