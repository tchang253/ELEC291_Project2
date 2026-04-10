// motor.c - PWM motor control for both drive motors
//
// Left motor:  TIM2   PA15=FWD(CH1,AF5)  PB3=REV(CH2,AF2)
// Right motor: TIM22  PA6=FWD(CH1,AF5)   PA7=REV(CH2,AF5)
//
// PB0/PB1 have no timer on STM32L051, cant use for PWM
// PA2/PA3 taken by bluetooth USART2
//
// LQFP32 Pinout (for reference when wiring):
//             ----------
//       VDD -|1       32|- VSS
//      PC14 -|2       31|- BOOT0
//      PC15 -|3       30|- PB7  (I2C1_SDA, lidar)
//      NRST -|4       29|- PB6  (I2C1_SCL, lidar)
//      VDDA -|5       28|- PB5  (red LED)
//  (L) PA0  -|6       27|- PB4  (buzzer)
//  (R) PA1  -|7       26|- PB3  < Left REV  (TIM2_CH2)
//  (BT)PA2  -|8       25|- PA15 < Left FWD  (TIM2_CH1)
//  (BT)PA3  -|9       24|- PA14
//  (M) PA4  -|10      23|- PA13
//      PA5  -|11      22|- PA12
//      PA6  -|12 R_FWD21|- PA11 (IR receiver)
//      PA7  -|13 R_REV20|- PA10 (USART1 RX)
//      PB0  -|14 STEP 19|- PA9  (USART1 TX)
//      PB1  -|15 DIR  18|- PA8  (green LED)
//      VSS  -|16      17|- VDD
//             ----------
//
// Motor_Stop sets both channels to 0 which brakes
// (both low-side MOSFETs turn on, shorts motor terminals to GND)
// dont set both FWD and REV high at the same time or the H-bridge blows up

#include "motor.h"
#include "Common/Include/stm32l051xx.h"

#define SYSCLK 32000000L

void Motor_Init(void) {
  RCC->IOPENR  |= BIT0 | BIT1; // port A + B clocks
  RCC->APB1ENR |= BIT0;        // TIM2  clock
  RCC->APB2ENR |= BIT5;        // TIM22 clock

  // left motor PWM pins

  // PA15 = TIM2_CH1 AF5
  GPIOA->OSPEEDR |= BIT30 | BIT31;
  GPIOA->OTYPER  &= ~BIT15;                     // push-pull
  GPIOA->MODER    = (GPIOA->MODER & ~BIT30) | BIT31;
  GPIOA->AFR[1]  |= BIT30 | BIT28; // AF5

  // PB3 = TIM2_CH2 AF2
  GPIOB->OSPEEDR |= BIT6 | BIT7;
  GPIOB->OTYPER  &= ~BIT3;
  GPIOB->MODER    = (GPIOB->MODER & ~BIT6) | BIT7;
  GPIOB->AFR[0]  |= BIT13; // AF2

  // TIM2: 1 kHz PWM
  TIM2->PSC    = 319;
  TIM2->ARR    = 100;
  TIM2->CR1   |= BIT7;          // ARPE
  TIM2->CCMR1 |= BIT6  | BIT5;  // CH1 PWM mode 1
  TIM2->CCMR1 |= BIT3;          // OC1PE
  TIM2->CCMR1 |= BIT14 | BIT13; // CH2 PWM mode 1
  TIM2->CCMR1 |= BIT11;         // OC2PE
  TIM2->CCER  |= BIT0 | BIT4;   // CC1E + CC2E
  TIM2->CCR1   = 0;
  TIM2->CCR2   = 0;
  TIM2->EGR   |= BIT0;          // UG
  TIM2->CR1   |= BIT0;          // CEN

  // right motor PWM pins

  // PA6 = TIM22_CH1 AF5
  GPIOA->OSPEEDR |= BIT12 | BIT13;
  GPIOA->OTYPER  &= ~BIT6;
  GPIOA->MODER    = (GPIOA->MODER & ~(BIT12 | BIT13)) | BIT13;
  GPIOA->AFR[0]  |= BIT26 | BIT24; // AF5

  // PA7 = TIM22_CH2 AF5
  GPIOA->OSPEEDR |= BIT14 | BIT15;
  GPIOA->OTYPER  &= ~BIT7;
  GPIOA->MODER    = (GPIOA->MODER & ~(BIT14 | BIT15)) | BIT15;
  GPIOA->AFR[0]  |= BIT30 | BIT28; // AF5

  // TIM22: 1 kHz PWM
  TIM22->PSC    = 319;
  TIM22->ARR    = 100;
  TIM22->CR1   |= BIT7;          // ARPE
  TIM22->CCMR1 |= BIT6  | BIT5;  // CH1 PWM mode 1
  TIM22->CCMR1 |= BIT3;          // OC1PE
  TIM22->CCMR1 |= BIT14 | BIT13; // CH2 PWM mode 1
  TIM22->CCMR1 |= BIT11;         // OC2PE
  TIM22->CCER  |= BIT0 | BIT4;   // CC1E + CC2E
  TIM22->CCR1   = 0;
  TIM22->CCR2   = 0;
  TIM22->EGR   |= BIT0;          // UG
  TIM22->CR1   |= BIT0;          // CEN
}

// speed: -100 to +100
void Motor_Left(int speed) {
  if (speed > 100)
    speed = 100;
  if (speed < -100)
    speed = -100;

  if (speed >= 0) {
    TIM2->CCR1 = speed;
    TIM2->CCR2 = 0;
  } else {
    TIM2->CCR1 = 0;
    TIM2->CCR2 = -speed;
  }
}

void Motor_Right(int speed) {
  if (speed > 100)  speed = 100;
  if (speed < -100) speed = -100;

  if (speed >= 0) {
    TIM22->CCR1 = speed; 
    TIM22->CCR2 = 0;
  } else {
    TIM22->CCR1 = 0;
    TIM22->CCR2 = -speed;
  }
}

int Motor_GetLeftPWM(void) {
  if (TIM2->CCR2 > 0) return -(int)TIM2->CCR2;
  return (int)TIM2->CCR1;
}

int Motor_GetRightPWM(void) {
  if (TIM22->CCR2 > 0) return -(int)TIM22->CCR2;
  return (int)TIM22->CCR1;
}

void Motor_Stop(void) {
  Motor_Left(0);
  Motor_Right(0);
}

