/*
    Board: STM32L476RG (Slave / Car)
    Interface: HC-05 Bluetooth (Slave mode) on USART1 (PA9 TX, PA10 RX, 9600 baud)
    Clock: HSI16 (16 MHz)
    Outputs:
      - L298N driver:      				PB0-PB3 
      - Stepper 1 (arm-base):  			PC0-PC3 
      - Stepper 2 (arm-elbow): 			PC4-PC7 
			- Stepper 3 (arm-swivel):	PC8-PC11
			- Bluetooth Transciever:	PA9-PA10
			- Servo:					PA8
*/

//#define STM32L476xx
#include "stm32l476xx.h"
#include <stdint.h>

#define DRIVE_MASK ((1U << 0) | (1U << 1) | (1U << 2) | (1U << 3))
#define STEP1_MASK ((1U << 0) | (1U << 1) | (1U << 2) | (1U << 3))
#define STEP2_MASK ((1U << 4) | (1U << 5) | (1U << 6) | (1U << 7))
#define STEP3_MASK ((1U << 8) | (1U << 9) | (1U << 10) | (1U << 11)) //TODO

#define SWIVEL_MAX 2000
#define EXTEND_MAX_POS 2500
#define EXTEND_MAX_NEG -2500

#define MOTOR_DIV 450;


const uint8_t FULL_STEP_SEQ[8] = {
    0x08,
    0x04,
	  0x02,
		0x01
};

const uint8_t REV_STEP_SEQ[4] = {
    0x01,
    0x02,
    0x04,
    0x08
};

uint8_t step1_idx = 0U; //arm-base
uint8_t step2_idx = 0U; //arm-stepper
uint8_t step3_idx = 0U; //arm-swivel

int extend_bounds = 0; //arm-base,elbow - all the way back
int swivel_bounds = 0; //arm-swivel - centered

int motor_divider = 0;

volatile uint8_t bt_rx_byte = 0U;
volatile uint8_t data_flag = 0U;

void SystemClock_HSI16(void){
    RCC->CR |= RCC_CR_HSION;
    while(!(RCC->CR & RCC_CR_HSIRDY)){}
}

void Motors_GPIO_Init(void){
    RCC->AHB2ENR |= (RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN);

    /* PB0-PB3 outputs for wheel motors */
    GPIOB->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1 | GPIO_MODER_MODE2 | GPIO_MODER_MODE3);
    GPIOB->MODER |=  (GPIO_MODER_MODE0_0 | GPIO_MODER_MODE1_0 | GPIO_MODER_MODE2_0 | GPIO_MODER_MODE3_0);
    GPIOB->ODR &= ~DRIVE_MASK;

    /* PC0-PC11 outputs for Stepper 1 (arm-base), Stepper 2 (arm-elbow), and Stepper 3 (arm-swivel) */
    GPIOC->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1 | GPIO_MODER_MODE2 | GPIO_MODER_MODE3 |
                       GPIO_MODER_MODE4 | GPIO_MODER_MODE5 | GPIO_MODER_MODE6 | GPIO_MODER_MODE7
											 | GPIO_MODER_MODE8 | GPIO_MODER_MODE9 | GPIO_MODER_MODE10 | GPIO_MODER_MODE11);
    GPIOC->MODER |=  (GPIO_MODER_MODE0_0 | GPIO_MODER_MODE1_0 | GPIO_MODER_MODE2_0 | GPIO_MODER_MODE3_0 |
                       GPIO_MODER_MODE4_0 | GPIO_MODER_MODE5_0 | GPIO_MODER_MODE6_0 | GPIO_MODER_MODE7_0
											| GPIO_MODER_MODE8_0 | GPIO_MODER_MODE9_0 | GPIO_MODER_MODE10_0 | GPIO_MODER_MODE11_0);
    GPIOC->ODR &= ~(STEP1_MASK | STEP2_MASK);
}

void USART1_Init(void){
    //enable gpio
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN; //find value
    
    RCC->CCIPR &= ~RCC_CCIPR_USART1SEL;
    RCC->CCIPR |= RCC_CCIPR_USART1SEL_1;
    
    //configure pa9 and pa10 to alternate function mode
    GPIOA->MODER &= ~(GPIO_MODER_MODE9 | GPIO_MODER_MODE10 | GPIO_MODER_MODE11);
    GPIOA->MODER |= (GPIO_MODER_MODE9_1 | GPIO_MODER_MODE10_1);
    
    //set high speed to pins
    //i don't think these values are defined so look in userref
    GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED9 | GPIO_OSPEEDR_OSPEED10);
    
    //set suart1
    GPIOA->AFR[1] &= ~0x00000FF0;
    GPIOA->AFR[1] |= 0x00000770;
	
    USART1->CR1 &= ~USART_CR1_UE;
    USART1->CR1 &= ~USART_CR1_M;
    USART1->CR2 &= ~USART_CR2_STOP;
    USART1->CR1 &= ~USART_CR1_PCE;
    USART1->CR1 &= ~USART_CR1_OVER8;
    
    //BRR = f_CLK / Baud
    //USART1->BRR = 16000000U / 38400U; // This enables 38400 baud rate for AT commands
    USART1->BRR = 1667; // 9600 baud rate
		

    //enable transmit, recieve, and not ready interrupts
    USART1->CR1 |= (USART_CR1_TE | USART_CR1_RE);
    USART1->CR1 |= USART_CR1_RXNEIE;
    //USART1->CR1 &= ~USART_CR1_TXEIE;
    

    //enable usart1 interrupt in nvic
    NVIC_SetPriority(USART1_IRQn, 1);
    NVIC_EnableIRQ(USART1_IRQn);
		
    //en usart1
    USART1->CR1 |= USART_CR1_UE;
    while((USART1->ISR & USART_ISR_TEACK) == 0);
    while((USART1->ISR & USART_ISR_REACK) == 0);
    
}

void USART1_WriteChar(char c){
    while(!(USART1->ISR & USART_ISR_TXE)){}
    USART1->TDR = (uint8_t)c;
}

void Step_Arm_Base(int8_t dir){
    if(dir > 0 && extend_bounds < EXTEND_MAX_POS){ //forwards
      step1_idx = (step1_idx + 1U) & 0x03U;
			extend_bounds++;
    } else if(dir < 0){ //backwards
      step1_idx = (step1_idx + 3U) & 0x03U;
			extend_bounds--;
    }
    GPIOC->ODR = (GPIOC->ODR & ~STEP1_MASK) | (FULL_STEP_SEQ[step1_idx] & STEP1_MASK);
}

void Step_Arm_Elbow(int8_t dir){
		if(dir > 0){ //forwards
			step2_idx = (step2_idx + 3U) & 0x03U;
			extend_bounds++;
		} else if(dir < 0 && extend_bounds > EXTEND_MAX_NEG){ //backwards
			step2_idx = (step2_idx + 1U) & 0x03U;
			extend_bounds--;
		}
		GPIOC->ODR = (GPIOC->ODR & ~STEP2_MASK) | (FULL_STEP_SEQ[step2_idx]<<4 & STEP2_MASK);
}

void Step_Arm(int8_t dir){
	if(extend_bounds > 0) Step_Arm_Base(dir);
	else Step_Arm_Elbow(dir);
}

void Step_Arm_Swivel(int8_t dir){
	uint32_t move = 0;
		if(dir > 0 && swivel_bounds > -SWIVEL_MAX){ //left
			step3_idx = (step3_idx + 1U) & 0x03;
			move = (REV_STEP_SEQ[step3_idx]<<8 & STEP3_MASK);
			swivel_bounds--;
		} else if(dir < 0 && swivel_bounds < SWIVEL_MAX){ //right
			step3_idx = (step3_idx + 1U) & 0x03;
			swivel_bounds++;
			move = (FULL_STEP_SEQ[step3_idx]<<8 & STEP3_MASK);
		}
		GPIOC->ODR = (GPIOC->ODR & ~STEP3_MASK) | move;
		
}

void Release_Arm_Base(void){
    GPIOC->ODR &= ~STEP1_MASK;
}

void Release_Arm_Elbow(void){
    GPIOC->ODR &= ~STEP2_MASK;
}

void Release_Arm_Swivel(void){
		GPIOC->ODR &= ~STEP3_MASK;
}

void Execute_Command(uint8_t cmd){
    uint8_t drive_bits = cmd & 0x07;         // bits [2:0]
    uint8_t arm_bits   = (cmd >> 3) & 0x07;  // bits [4:3]
    uint8_t claw_bits  = (cmd >> 6) & 0x03;  // bits [6:5]

    /*Drive wheels (PB0..PB3) */
    GPIOB->ODR &= ~DRIVE_MASK;
    switch(drive_bits){
        case 0x01U: // backward: right CCW, left CW
            GPIOB->ODR |= ((1U << 1) | (1U << 3));
            break;
				case 0x02U: // forward: right CW, left CCW
            GPIOB->ODR |= ((1U << 0) | (1U << 2));
            break;
        case 0x03U: // rotate left: right CW, left CW
            GPIOB->ODR |= ((1U << 0) | (1U << 3));
            break;
				case 0x04U: // rotate right: right CCW, left CCW
            GPIOB->ODR |= ((1U << 1) | (1U << 2));
            break;
        case 0x00U:
        default:
            break;
    }

    /*Arm-Base stepper (PC0..PC3) */
		/*Arm_Swivel stepper (PC8..PC11) */
    switch(arm_bits){
        case 0x01U: // raise arm (CCW) TODO FIX
            Step_Arm(-1);
            break;
        case 0x02U: // lower arm (CW) TODO FIX
            Step_Arm(1);
            break;
				case 0x03U: // left rotate arm-swivel
						Step_Arm_Swivel(1);
						break;
				case 0x04U: // right rotate arm-swivel
						Step_Arm_Swivel(-1);
						break;
        case 0x00U:
        default:
            Release_Arm_Base();
						Release_Arm_Elbow();
						Release_Arm_Swivel();
            break;
    }
		
		switch(claw_bits){
			case 0x1: //open
				TIM1->CCR1 = 54;
				break;
			case 0x2: //close
				TIM1->CCR1 = 38;
				break;
			default:
				break;
		}
		
}

void USART1_IRQHandler(void){
    if(USART1->ISR & USART_ISR_ORE){
        USART1->ICR |= USART_ICR_ORECF;
    }
    if(USART1->ISR & USART_ISR_RXNE){
        bt_rx_byte = (uint8_t)(USART1->RDR);
        data_flag = 1U;
    }
}


void SysTickInit(){
	SysTick->CTRL = 0;
	SysTick->LOAD = 39999U;
	NVIC_SetPriority(SysTick_IRQn, (1<<__NVIC_PRIO_BITS) - 1);
	SysTick->VAL = 0;
	SysTick->CTRL |= SysTick_CTRL_CLKSOURCE_Msk;
	SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
	SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
}

void TIM1_Init(){
	RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
	
	//configure pa9 and pa10 to alternate function mode
  GPIOA->MODER &= ~(GPIO_MODER_MODE8);
  GPIOA->MODER |= (GPIO_MODER_MODE8_1);
    
  //set high speed to pins
  GPIOA->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED8);
	
	GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD8);
  
  //set TIM1_CH1
  GPIOA->AFR[1] &= ~0x0000000F;
  GPIOA->AFR[1] |= 0x00000001;
	
	TIM1->CR1 &= ~TIM_CR1_DIR;
	
	TIM1->PSC = 159;
	
	TIM1->ARR = 499;
	
	TIM1->CCMR1 &= ~TIM_CCMR1_OC1M;
	
	TIM1->CCMR1 |= TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2;
	
	TIM1->CCMR1 |= TIM_CCMR1_OC1PE;
	
	TIM1->CCER &= ~TIM_CCER_CC1NP;
	
	TIM1->CCER |= TIM_CCER_CC1NE | TIM_CCER_CC1E;
	
	TIM1->BDTR |= TIM_BDTR_MOE;
	
	TIM1->CCR1 = 38;

	
	TIM1->CR1 |= TIM_CR1_CEN;
	
	
}

int main(void){
    SystemClock_HSI16();
    Motors_GPIO_Init();
    USART1_Init();
		SysTickInit();
		TIM1_Init();

    while(1);
}


void SysTick_Handler(void) {
	if (!(GPIOA->IDR & GPIO_IDR_ID11)){
		Execute_Command(0);
	} else {
		Execute_Command(bt_rx_byte);
	}
}
