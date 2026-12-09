/*
    Board: STM32L476RGT
    Interface: HiLetgo HC-05 Wireless Bluetooth RF Transciever
    Clock: HSI16
    Pins: PA9 (TX) PA10 (RX)
*/

#define STM32L476xx
#include "stm32l476xx.h"
#include <string.h>

volatile uint8_t bt_rx_byte;
volatile uint8_t data_flag;

// Drive pins on PB0-PB3 and 2 stepper motors on PC0-PC7
#define DRIVE_MASK   ((1U << 0) | (1U << 1) | (1U << 2) | (1U << 3))
#define STEP1_MASK   ((1U << 0) | (1U << 1) | (1U << 2) | (1U << 3)) 
#define STEP2_MASK   ((1U << 4) | (1U << 5) | (1U << 6) | (1U << 7))

const uint8_t FULL_STEP_SEQ[4] = {
    0x01U, // 0001
    0x02U, // 0010
    0x04U, // 0100
    0x08U  // 1000
};

uint8_t step1_idx = 0U;
uint8_t step2_idx = 0U;

void Motors_GPIO_Init(void){
    RCC->AHB2ENR |= (RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN);

    // PB0-PB3 as outputs
    GPIOB->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1 | GPIO_MODER_MODE2 | GPIO_MODER_MODE3);
    GPIOB->MODER |=  (GPIO_MODER_MODE0_0 | GPIO_MODER_MODE1_0 | GPIO_MODER_MODE2_0 | GPIO_MODER_MODE3_0);
    GPIOB->ODR &= ~DRIVE_MASK;

    // PC0-PC7 as outputs
    GPIOC->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1 | GPIO_MODER_MODE2 | GPIO_MODER_MODE3 |
                       GPIO_MODER_MODE4 | GPIO_MODER_MODE5 | GPIO_MODER_MODE6 | GPIO_MODER_MODE7);
    GPIOC->MODER |=  (GPIO_MODER_MODE0_0 | GPIO_MODER_MODE1_0 | GPIO_MODER_MODE2_0 | GPIO_MODER_MODE3_0 |
                       GPIO_MODER_MODE4_0 | GPIO_MODER_MODE5_0 | GPIO_MODER_MODE6_0 | GPIO_MODER_MODE7_0);
    GPIOC->ODR &= ~(STEP1_MASK | STEP2_MASK);
}


void USART1_Init(void){
    //enable gpio
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->AHB2ENR |= 0x4000;
    
    RCC->CCIPR &= ~RCC_CCIPR_USART1SEL;
    RCC->CCIPR |= RCC_CCIPR_USART1SEL_1;
    
    //configure pa9 and pa10 to alternate function mode
    GPIOA->MODER &= ~(GPIO_MODER_MODE9 | GPIO_MODER_MODE10);
    GPIOA->MODER |= (GPIO_MODER_MODE9_1 | GPIO_MODER_MODE10_1);
    
    //set high speed to pins
    //i don't think these values are defined so look in userref
    GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED9 | GPIO_OSPEEDR_OSPEED10);
    
    //set suart1
    GPIOA->AFR[1] &= ~0x00000FF0;
    GPIOA->AFR[1] |= 0x00000770;
    
    //BRR = f_CLK / Baud
    USART1->BRR = 16000000U / 9600U;

    //enable transmit, recieve, and not ready interrupts
    USART1->CR1 |= (USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE);

    //en usart1
    USART1->CR1 |= USART_CR1_UE;

    //enable usart1 interrupt in nvic
    NVIC_SetPriority(USART1_IRQn, 1);
    NVIC_EnableIRQ(USART1_IRQn);
    
}

void USART1_WriteChar(char c){
    while(!(USART1->ISR & USART_ISR_TXE)); //wait until transmit is empty
    USART1->TDR = c;
}

void USART1_WriteString(const char *str){
    while(*str) USART1_WriteChar(*str++);
}

void USART1_IRQHandler(void){
    if(USART1->ISR & USART_ISR_RXNE){ //is data recieved?
        bt_rx_byte = (uint8_t)(USART1->RDR); //flag should be cleared reading
        data_flag = 1;
    }
}

void SystemClock_HSI16(void){
    RCC->CR |= RCC_CR_HSION;
    while(!(RCC->CR & RCC_CR_HSIRDY));
}

// dir > 0: CW / right, dir < 0: CCW / left
void Step_Arm(int8_t dir){
    if(dir > 0){
        step1_idx = (step1_idx + 1U) & 0x03U;
    } else if(dir < 0){
        step1_idx = (step1_idx + 3U) & 0x03U;
    }
    GPIOC->ODR = (GPIOC->ODR & ~STEP1_MASK) | (FULL_STEP_SEQ[step1_idx] & STEP1_MASK);
}

void Step_Claw(int8_t dir){
    if(dir > 0){
        step2_idx = (step2_idx + 1U) & 0x03U;
    } else if(dir < 0){
        step2_idx = (step2_idx + 3U) & 0x03U;
    }
    GPIOC->ODR = (GPIOC->ODR & ~STEP2_MASK) | ((FULL_STEP_SEQ[step2_idx] << 4) & STEP2_MASK);
}

void Release_Arm(void){
    GPIOC->ODR &= ~STEP1_MASK;
}

void Release_Claw(void){
    GPIOC->ODR &= ~STEP2_MASK;
}


void Execute_Command(uint8_t cmd){
    uint8_t drive_bits = cmd & 0x07U;          // bits 2:0
    uint8_t arm_bits   = (cmd >> 3) & 0x03U;   // bits 4:3
    uint8_t claw_bits  = (cmd >> 5) & 0x03U;   // bits 6:5

    //Drive motors on PB0..PB3
    GPIOB->ODR &= ~DRIVE_MASK;
    switch(drive_bits){
        case 0x01U: // 001:forward
            GPIOB->ODR |= ((1U << 0) | (1U << 3));
            break;
        case 0x02U: // 010:backward
            GPIOB->ODR |= ((1U << 1) | (1U << 2));
            break;
        case 0x03U: // 011:rotate right
            GPIOB->ODR |= ((1U << 1) | (1U << 3));
            break;
        case 0x04U: // 100:rotate left
            GPIOB->ODR |= ((1U << 0) | (1U << 2));
            break;
        case 0x00U: // 000:do nothing
        default:
            break;
    }

    //Arm stepper motor on PC0-PC3
    switch(arm_bits){
        case 0x01U: // 01: raise arm
            Step_Arm(-1);
            break;
        case 0x02U: // 10: lower arm
            Step_Arm(+1);
            break;
        case 0x00U: // 00: do nothing
        default:
            Release_Arm();
            break;
    }

    //Claw stepper motor on PC4-PC7
    switch(claw_bits){
        case 0x01U: // 01: open claw
            Step_Claw(+1);
            break;
        case 0x02U: // 10: close claw
            Step_Claw(-1);
            break;
        case 0x00U: // 00: do nothing
        default:
            Release_Claw();
            break;
    }
}

int main(void){
    SystemClock_HSI16();

    USART1_Init();

    USART1_WriteString("Hello from other STM32L476G!");
        
    while(1){
        if(data_flag){
            data_flag = 0;

            USART1_WriteString("Recieved: ");
            USART1_WriteChar(bt_rx_byte);
            USART1_WriteString("\r\n");
        }
    }
}
