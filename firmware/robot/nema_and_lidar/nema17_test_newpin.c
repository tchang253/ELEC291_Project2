// nema17 stepper driver for sweeping the lidar
// PB0 = step, PB1 = direction
// gets ticked from the TIM6 ISR in the lidar code

#include "nema17_test_newpin.h"
#include "../Common/Include/stm32l051xx.h"

#define STEP_PIN BIT0   // PB0
#define DIR_PIN  BIT1   // PB1

// 1/4 microstepping, 200 base steps/rev = 800 microsteps/rev
// so each step is 360/800 = 0.45 degrees
#define MAX_POS_STEPS 433 // about 195 degrees each way

// we get ticked at 4kHz from TIM6, but divide by 4 internally
// so thats 1ms per state change, 2ms per full step
// 866 steps corner to corner * 2ms = ~1.73 sec per sweep
// plus 175ms pause at each end = ~1.9 sec total cycle
#define REVERSAL_DELAY_TICKS 175U

volatile int step_pos = 0;
static volatile int step_dir = 1; // +1 or -1
volatile unsigned int sweep_count = 0;
static volatile unsigned char step_state = 0;
static volatile unsigned int reversal_delay_ticks = 0;

void nema17_init(void) {
  RCC->IOPENR |= BIT1;

  // PB0 = STEP (Output), PB1 = DIR (Output)
  GPIOB->MODER &= ~((3U << (0*2)) | (3U << (1*2)));
  GPIOB->MODER |=  ((1U << (0*2)) | (1U << (1*2)));

  GPIOB->OTYPER &= ~(STEP_PIN | DIR_PIN);
  GPIOB->OSPEEDR |= ((3U << (0*2)) | (3U << (1*2))); // High speed

  GPIOB->BSRR = (STEP_PIN << 16) | (DIR_PIN << 16);

  step_pos = 0;
  step_dir = 1;
  step_state = 0;
  reversal_delay_ticks = 0;

  // Start toward +195°
  GPIOB->BSRR = DIR_PIN;

  // timer stuff removed, TIM6 drives us now
}

static unsigned char tick_div = 0;

void nema17_tick(void)
{
	if(++tick_div < 4) return;
	tick_div = 0;

  // wait out the pause at sweep endpoints
  if (reversal_delay_ticks > 0) {
    reversal_delay_ticks--;
    GPIOB->BSRR = (STEP_PIN << 16);
    step_state = 0;
    return;
  }

  if (step_state == 0) {
    // pulse high
    GPIOB->BSRR = STEP_PIN;
    step_state = 1;

    step_pos += step_dir;

    if (step_pos >= MAX_POS_STEPS) {
      step_pos = MAX_POS_STEPS;
      step_dir = -1;
      sweep_count++;
      GPIOB->BSRR = (DIR_PIN << 16);
      reversal_delay_ticks = REVERSAL_DELAY_TICKS;
    } else if (step_pos <= -MAX_POS_STEPS) {
      step_pos = -MAX_POS_STEPS;
      step_dir = 1;
      sweep_count++;
      GPIOB->BSRR = DIR_PIN;
      reversal_delay_ticks = REVERSAL_DELAY_TICKS;
    }
  } else {
    // pulse low
    GPIOB->BSRR = (STEP_PIN << 16);
    step_state = 0;
  }
}

int nema17_get_angle_tenths(void) { return (step_pos * 45) / 10; }

unsigned int nema17_get_sweep_count(void) { return sweep_count; }