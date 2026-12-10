#include "stm32l476xx.h"
#include "math.h"
#include <string.h>
/*
    Board: STM32L476RGT
    Interface: HiLetgo HC-05 Wireless Bluetooth RF Transciever
    Clock: HSI16
    Pins: PA9 (TX) PA10 (RX)
*/


volatile uint8_t bt_rx_byte;
volatile uint8_t data_flag;

void USART1_Init(void){
    //enable gpio
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN; //find value
    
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
    while(!(USART1->ISR & USART_ISR_TXE)); //wait until transmit is empty
    USART1->TDR = c;
}

void USART1_WriteString(const char *str){
	while(*str) USART1_WriteChar(*str++);
	while(!(USART1->ISR & USART_ISR_TC));
	//USART1->ISR &= ~USART_ISR_TC;
	USART1->ICR |= USART_ICR_TCCF;
}

void USART1_IRQHandler(void){
    if(USART1->ISR & USART_ISR_RXNE){ //is data recieved?
        uint8_t temp = (uint8_t)(USART1->RDR); //flag should be cleared reading
				bt_rx_byte = temp;
        data_flag = 1;
    } else if(USART1->ISR & USART_ISR_ORE) {
			uint8_t temp = (uint8_t)(USART1->RDR); //flag should be cleared reading
			bt_rx_byte = temp;
		}
}

void USART_Init(USART_TypeDef * USARTx){
	RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
	RCC->CCIPR &= ~(RCC_CCIPR_USART2SEL);
	RCC->CCIPR |= (RCC_CCIPR_USART2SEL_0);
	USARTx->CR1 &= ~USART_CR1_UE;
	USARTx->CR1 &= ~USART_CR1_M;
	USARTx->CR2 &= ~USART_CR2_STOP;
	USARTx->CR1 &= ~USART_CR1_PCE;
	USARTx->CR1 &= ~USART_CR1_OVER8;
	USARTx->BRR = 1667;
	USARTx->CR1 |= (USART_CR1_TE | USART_CR1_RE);
	
	USART2->CR1 |= USART_CR1_RXNEIE;
	USART2->CR1 &= ~USART_CR1_TXEIE;
	NVIC_SetPriority(USART2_IRQn,0);
	NVIC_EnableIRQ(USART2_IRQn);
	
	USARTx->CR1 |= USART_CR1_UE;
	while((USARTx->ISR & USART_ISR_TEACK) == 0);
	while((USARTx->ISR & USART_ISR_REACK) == 0);

}


void I2C_Init(void) {
	uint32_t OwnAddr = 0x32;
	// Enable I2C 1 clock
	RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
	RCC->CCIPR &= ~RCC_CCIPR_I2C1SEL;
	RCC->CCIPR |= RCC_CCIPR_I2C1SEL_1; // HSI16
	// Reset the I2C
	RCC->APB1RSTR1 |= RCC_APB1RSTR1_I2C1RST;
	RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_I2C1RST;
	
	
	I2C1->CR1 &= ~I2C_CR1_PE;
	I2C1->CR1 &= ~I2C_CR1_ANFOFF;
	I2C1->CR1 &= ~I2C_CR1_DNF;
	I2C1->CR1 |= I2C_CR1_TCIE;
	I2C1->CR1 &= ~I2C_CR1_SMBDEN;
	I2C1->CR1 &= ~I2C_CR1_SMBHEN;
	I2C1->CR1 &= ~I2C_CR1_NOSTRETCH;
	
	// Timing calcs
	/*
		SDADEl > min data hold
		tLow = min 4.7 us
		tHigh = min 4.0 us : use 4.26 us
		tFilters = 260 ns (0.26 us)
		tI2CCLK < (tLow - tFilters)/4 && tI2CCLK < tHigh
		(tLow - tFilters)/4 = 1 us
		tI2CCLK < 1 us
		
		Set the following:
		PRESC = 3
		SCLL = 0x13 => (tSCLL = 5.0us)
		SCLH = 0xF  => (tSCLH = 4.0us)
		tSCL = ~10us
		SDADEL = 0x2 => (tSDADEL = 500ns)
		SCLDEL = 0x4 => (tSCLDEL = 1250ns)
		
	*/
	
	I2C1->TIMINGR = 0;
	I2C1->TIMINGR &= ~I2C_TIMINGR_PRESC; // Clear PRESC
	// Standard mode:
	/*
	I2C1->TIMINGR |= 3U << 28;	// PRESC	= 3
	I2C1->TIMINGR |= 0x13;			// SCLL		= 0x13
	I2C1->TIMINGR |= 0xF << 8;	// SCLH		= 0xF
	I2C1->TIMINGR |= 0x2 << 20;	// SCLDEL	= 0x2
	I2C1->TIMINGR |= 0x4 << 16;	// SDADEL = 0x4
	*/
	// Fast mode:
	I2C1->TIMINGR |= 1U << 28;	// PRESC	= 1
	I2C1->TIMINGR |= 0x9;			// SCLL		= 0x9
	I2C1->TIMINGR |= 0x3 << 8;	// SCLH		= 0x3
	I2C1->TIMINGR |= 0x2 << 20;	// SCLDEL	= 0x2
	I2C1->TIMINGR |= 0x3 << 16;	// SDADEL = 0x3
	
	I2C1->OAR1 &= ~I2C_CR2_ADD10;
	I2C1->OAR1 = I2C_OAR1_OA1EN | OwnAddr;
	I2C1->OAR1 &= ~I2C_OAR2_OA2EN;
	
	I2C1->CR2 &= ~I2C_CR2_ADD10;
	I2C1->CR2 |= I2C_CR2_AUTOEND;
	I2C1->CR2 |= I2C_CR2_NACK;
	I2C1->CR1 |= I2C_CR1_PE;
	
	
	//I2C2->TIMINGR &= ~I2C_TIMINGR_PRESC;
	//I2C2->TIMINGR |= 0x9 << 28;
}

void I2C_Start(I2C_TypeDef * I2Cx, uint32_t DevAddress, uint8_t Size, uint8_t Direction) {
	uint32_t tmpreg = I2Cx->CR2;
	tmpreg &= (uint32_t)~((uint32_t)(I2C_CR2_SADD   | I2C_CR2_NBYTES  |
																	 I2C_CR2_RELOAD | I2C_CR2_AUTOEND |
																	 I2C_CR2_RD_WRN | I2C_CR2_START   |
																	 I2C_CR2_STOP));
	
	if(Direction == 1) { //READ
		tmpreg |= I2C_CR2_RD_WRN;
	} else {
		tmpreg &= ~I2C_CR2_RD_WRN;
	}
	
	tmpreg |= (uint32_t)(((uint32_t) DevAddress  & I2C_CR2_SADD) |
											(((uint32_t) Size << 16) & I2C_CR2_NBYTES));
	tmpreg |= I2C_CR2_START;
	I2Cx->CR2 = tmpreg;
}

void I2C_Stop(I2C_TypeDef * I2Cx) {
	I2Cx->CR2 |= I2C_CR2_STOP;
	
	while((I2Cx->ISR & I2C_ISR_STOPF) == 0);
	
	I2Cx->ICR |= I2C_ICR_STOPCF;
}

void I2C_WaitLineIdle(I2C_TypeDef * I2Cx) {
	while((I2Cx->ISR & I2C_ISR_BUSY) == I2C_ISR_BUSY);
}

int8_t I2C_SendData(I2C_TypeDef *I2Cx, uint8_t SlaveAddress, uint8_t *pData, uint8_t Size) {
	int i;
	if(Size <= 0 || pData == 0) {
		return -1;
	}
	
	I2C_WaitLineIdle(I2Cx);
	
	I2C_Start(I2Cx, SlaveAddress, Size, 0);
	
	for (i=0;i<Size;i++){
		//Cleared when next data to be sent is written to TXDR register
		while((I2Cx->ISR & I2C_ISR_TXIS) == 0);
		
		I2Cx->TXDR = pData[i] & I2C_TXDR_TXDATA;
	}
	
	while((I2Cx->ISR & I2C_ISR_TC) == 0 && (I2Cx->ISR & I2C_ISR_NACKF) == 0);
	
	if((I2Cx->ISR & I2C_ISR_NACKF) != 0){
		return -1;
	}
	
	I2C_Stop(I2Cx);
	
	return 0;
}

int8_t I2C_ReceiveData(I2C_TypeDef *I2Cx, uint8_t SlaveAddress, uint8_t *pData, uint8_t Size) {
	int i;
	if(Size<=0 || pData == 0) {
		return -1;
	}
	
	I2C_WaitLineIdle(I2Cx);
	
	I2C_Start(I2Cx, SlaveAddress, Size, 1);
	
	for(i=0;i<Size;i++){
		while((I2Cx->ISR & I2C_ISR_RXNE) == 0);
		pData[i] = I2Cx->RXDR & I2C_RXDR_RXDATA;
	}
	
	while((I2Cx->ISR & I2C_ISR_TC) == 0);
	
	I2C_Stop(I2Cx);
	return 0;
}

void InitNunchuck(I2C_TypeDef *I2Cx){
	uint8_t dataSend[] = {0x40, 0x00};
	//I2C_SendData(I2Cx,0xA4,DataSend,2);
	//DataSend[0] = 0x00;
	//I2C_SendData(I2Cx,0xA4,DataSend,1);
	//uint8_t dataSend[] = {0xF0, 0x55};
	I2C_SendData(I2Cx,0xA4,dataSend,2);
	for(int i=0;i<16000;i++);
	dataSend[0] = 0x00;
	dataSend[1] = 0x00;
	//I2C_SendData(I2Cx,0xA4,dataSend,1);
}

void ReadNunchuck(I2C_TypeDef *I2Cx, uint16_t *Data){
	uint8_t sendData[2] = {0x00};
	I2C_SendData(I2Cx,0xA4,sendData,2);
	for(int i=0;i<8000;i++);
	uint8_t rawData[6];
	I2C_ReceiveData(I2Cx,0xA5,rawData,6);
	
//	for(int i=0;i<6;i++){
//		rawData[i] = (rawData[i] ^ 0x17) + 0x17;
//	}
	
	Data[0] = rawData[0]; // Joystick X axis
	Data[1] = rawData[1]; // Joystick Y axis
	Data[2] = (rawData[2] << 2) + ((rawData[5] >> 2) & 0x3); // Accel X axis
	Data[3] = (rawData[3] << 2) + ((rawData[5] >> 4) & 0x3); // Accel Y axis
	Data[4] = (rawData[4] << 2) + ((rawData[5] >> 6) & 0x3); // Accel Z axis
	Data[5] = rawData[5] & 0x3; // Buttons
}

void InitHSI16(){
	RCC->CR |= RCC_CR_HSION;
	while((RCC->CR & RCC_CR_HSIRDY) == 0);
	RCC->CFGR &= RCC_CFGR_SW;
	RCC->CFGR |= RCC_CFGR_SW_HSI;
}

int main(void){
	
	InitHSI16();
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
	GPIOB->MODER &= 0xFFFF0FFF;
	GPIOB->MODER |= 0xA000;
	GPIOB->PUPDR &= 0xFFFF0FFF;
	//GPIOB->PUPDR |= 0x5000;
	GPIOB->OTYPER |= 0xC0;
	GPIOB->AFR[0] &= 0x00FFFFFF;
	GPIOB->AFR[0] |= 0x44000000;
	
	GPIOA->MODER &= 0xFFFFFF0F;
	GPIOA->MODER |= 0x000000A0;
	GPIOA->AFR[0] |= 0x7700;
	GPIOA->OSPEEDR |= 0xF0;
	GPIOA->PUPDR &= 0xFFFFFF0F;
	GPIOA->PUPDR |= 0x50;
	GPIOA->OTYPER &= 0xFFFFFFF3;

	

	
	//USART_Init(USART2);
	USART1_Init();
	I2C_Init();
	
	InitNunchuck(I2C1);
	uint16_t chuckData[6] = {0,0,0,0,0,3};
	uint8_t convertedData[7] = {0,0,0,0,0,0,0};
	uint8_t sendByte = 0;
	
	/* These are for writing the AT commands for the master board
	USART1_WriteString("AT+RESET\r\n");
	USART1_WriteString("AT\r\n");
	USART1_WriteString("AT+ROLE=1\r\n");
	USART1_WriteString("AT+PSWD=1234\r\n");
	USART1_WriteString("AT+PAIR=98D3,51,FF4AE0\r\n");
	USART1_WriteString("AT+BIND=98D3,51,FF4AE0\r\n");
	USART1_WriteString("AT+NAME=HC-05-X\r\n");
	USART1_WriteString("AT+CMODE=0\r\n");
	*/
	

	
	while(1){
		ReadNunchuck(I2C1,chuckData);
		//for(int i=0;i<320000;i++);
		if(chuckData[0]<90 && chuckData[0] > 0){
			convertedData[0] = 1;
		} else if(chuckData[0]>140) {
			convertedData[0] = 2;
		} else {
			convertedData[0] = 0;
		}
		
		if(chuckData[1]<90 && chuckData[1] > 0){
			convertedData[1] = 1;
		} else if(chuckData[1]>140) {
			convertedData[1] = 2;
		} else {
			convertedData[1] = 0;
		}
		
		if(chuckData[2]<482 && chuckData[2] > 0){
			convertedData[2] = 1;
		} else if(chuckData[2]>542) {
			convertedData[2] = 2;
		} else {
			convertedData[2] = 0;
		}
		
		if(chuckData[3]<250 && chuckData[3] > 0){
			convertedData[3] = 1;
		} else if(chuckData[3]>520) {
			convertedData[3] = 2;
		} else {
			convertedData[3] = 0;
		}
		//convertedData[3] = (double)((180/3.1415)*atan((chuckData[2]-512)/sqrt(pow(chuckData[3]-512,2)+pow(chuckData[4]-512,2))));
		
		if(chuckData[4]<482 && chuckData[4] > 0){
			convertedData[4] = 1;
		} else if(chuckData[4]>542) {
			convertedData[4] = 2;
		} else {
			convertedData[4] = 0;
		}
		
		if(chuckData[5] == 1){
			convertedData[5] = 1;
			convertedData[6] = 0;
		}else if(chuckData[5]==2){
			convertedData[5] = 1;
			convertedData[6] = 1;
		}else if(chuckData[5]==0){
			convertedData[5] = 0;
			convertedData[6] = 1;
		}else{
			convertedData[5] = 0;
			convertedData[6] = 0;
		}
		
		if(convertedData[1]){
			sendByte = convertedData[1];
		} else if(convertedData[0]){
			sendByte = convertedData[0]+2;
		} else {
			sendByte = 0;
		}
		
		sendByte += (convertedData[3] & 0b11) << 3;
		sendByte += (convertedData[5] & 0b1) << 4;
		sendByte += (convertedData[6] & 0b1) << 5;
		
		while(!(USART1->ISR & USART_ISR_TXE)); //wait until transmit is empty
    USART1->TDR = sendByte;
		
	};
}

/*
void USART2_IRQHandler(void){
	if(USART2->ISR & USART_ISR_RXNE) {
		uint8_t buffer = USART2->RDR;
		if(buffer == 't' || buffer == 'T'){
			
			
			// Extract and send units digit
			while(!(USART2->ISR & USART_ISR_TXE));
			USART2->TDR = (chuckData[5] & 0x1) + '0';
			
			// Send carriage return and newline for proper PuTTY formatting
			while(!(USART2->ISR & USART_ISR_TXE));
			USART2->TDR = '\r';
			while(!(USART2->ISR & USART_ISR_TXE));
			USART2->TDR = '\n';
			
			while(!(USART2->ISR & USART_ISR_TC));
			USART2->ICR = USART_ICR_TCCF; // Clear transmission complete flag
		}
	}
}
*/




