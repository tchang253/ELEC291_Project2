// main_unified.c
// main file for the robot, handles IR commands + auto wire following + lidar
// uses TIM21 for microsecond timestamps so nothing blocks

#include "Common/Include/serial.h"
#include "Common/Include/stm32l051xx.h"
#include "PIDCALC.h"
#include "error.h"
#include "motor.h"
#include "nema_and_lidar/lidar_test_hc05_newpin.h"
#include "nema_and_lidar/nema17_test_newpin.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

volatile uint32_t global_time_us = 0;

#define F_CPU 32000000UL
#define IR_PIN 11U
#define SYNC_BYTE 0xAAU
#define SPEED 60

// ADC channels for the inductors
#define CH_LEFT 0   // PA0
#define CH_RIGHT 1  // PA1
#define CH_MIDDLE 4 // PA4

// robot modes
typedef enum {
  MODE_IDLE,   // Waiting for commands
  MODE_MANUAL, // Driving via IR remote
  MODE_AUTO    // Following perimeter wire via PID
} robot_mode_t;

// IR receiver state machine
typedef enum { IR_IDLE, IR_SYNC, IR_CMD } ir_state_t;
static volatile ir_state_t ir_state = IR_IDLE;
static volatile uint32_t ir_t_fall = 0;
static volatile uint8_t ir_bits = 0;
static volatile uint8_t ir_count = 0;
static volatile uint8_t ir_cmd = 0;
static volatile uint8_t ir_new = 0;

// what to do at each intersection
typedef enum { TURN_FWD, TURN_LFT, TURN_RGT, TURN_STP } turn_action_t;

#define MAX_INTERSECTIONS 8
const turn_action_t AUTO_PATHS[3][MAX_INTERSECTIONS] = {
    // Path 1
    {TURN_FWD, TURN_LFT, TURN_LFT, TURN_FWD, TURN_RGT, TURN_LFT, TURN_RGT,
     TURN_STP},
    // Path 2
    {TURN_LFT, TURN_RGT, TURN_LFT, TURN_RGT, TURN_FWD, TURN_FWD, TURN_STP,
     TURN_STP},
    // Path 3
    {TURN_RGT, TURN_FWD, TURN_RGT, TURN_LFT, TURN_RGT, TURN_LFT, TURN_FWD,
     TURN_STP}};

uint8_t active_path = 0;
uint8_t current_intersection_idx = 0;
int32_t intersection_cooldown = 0;

robot_mode_t current_mode = MODE_IDLE;

int get_current_mode(void) {
  return (int)current_mode;
}

typedef enum { TURN_NONE, TURN_BLIND, TURN_SEEK } turn_state_t;
turn_state_t current_turn_state = TURN_NONE;
uint32_t turn_timer_us = 0;
turn_action_t current_turn_dir = TURN_FWD;

// prototypes
static void waitms(int ms);
static void TIM21_Init(void);
static void EXTI_IR_Init(void);
void ADC_Init(void);
int Read_ADC(int channel);

static void wait_1ms(void) {
  SysTick->LOAD = (F_CPU / 1000U) - 1U;
  SysTick->VAL = 0;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
  while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0) {
  }
  SysTick->CTRL = 0;
}
static void waitms(int ms) {
  while (ms-- > 0)
    wait_1ms();
}

int main(void) {
  // hardware init (UART already set up by startup.c)
  Motor_Init();
  ADC_Init();
  TIM21_Init();
  EXTI_IR_Init();
  nema17_init();
  lidar_init();

  Motor_Stop();

  // PID setup - these values were tuned on the actual track
  pid_ctrl_t steering_pid;
  pid_init(&steering_pid, 75.0f, 0.05f, 5.0f);

  error_t current_state;

  printf("\x1b[2J\x1b[1;1H"); // Clear screen
  printf("=== UNIFIED FSM: ROBOT STARTED ===\r\n");
  printf("Initial State: MODE_IDLE\r\n");

  // main loop
  uint16_t last_tim21 = TIM21->CNT;
  uint32_t us_since_last_ir = 0;

  while (1) {
    // update microsecond counter (handles overflow)
    uint16_t current_tim21 = TIM21->CNT;
    uint32_t loop_us = (uint16_t)(current_tim21 - last_tim21);
    us_since_last_ir += loop_us;
    last_tim21 = current_tim21;

    global_time_us += loop_us;
    lidar_update();

    // IR timeout - reset if stuck mid-packet
    if (ir_state != IR_IDLE) {
      uint16_t elapsed = (uint16_t)(TIM21->CNT - ir_t_fall);
      if (elapsed > 40000U) { // 40 ms
        ir_state = IR_IDLE;
      }
    }

    if (ir_new) {
      uint8_t cmd = ir_cmd;
      ir_new = 0;
      us_since_last_ir = 0;

      // auto mode commands
      if (cmd == 0x08 || (cmd >= 0x11 && cmd <= 0x13)) {
        uint8_t requested_path = 0;
        if (cmd == 0x11)
          requested_path = 0;
        if (cmd == 0x12)
          requested_path = 1;
        if (cmd == 0x13)
          requested_path = 2;

        if (current_mode != MODE_AUTO || requested_path != active_path) {
          current_mode = MODE_AUTO;
          active_path = requested_path;
          current_intersection_idx = 0;
          current_turn_state = TURN_NONE;

          // clear PID memory so it doesn't jerk on mode switch
          steering_pid.integral = 0.0f;
          steering_pid.previous_error = 0.0f;
          printf("[STATE] AUTO MODE ENABLED (PATH %d)\r\n", active_path + 1);
        }
      }
      // manual joystick commands
      else if ((cmd >= 0x01 && cmd <= 0x06) || (cmd >= 0x09 && cmd <= 0x0C)) {
        if (current_mode == MODE_AUTO) {
          printf("[STATE] AUTO -> MANUAL/IDLE\r\n");
        }

        current_mode = MODE_MANUAL;

        // slow down if lidar sees something close
        int current_speed = SPEED;
        if (alert_mode == ALERT_WARNING) {
          current_speed = SPEED / 2;
        }

        switch (cmd) {
        case 0x01:
          Motor_Left(current_speed);
          Motor_Right(current_speed);
          printf("FWD\r\n");
          break;
        case 0x02:
          Motor_Left(-current_speed);
          Motor_Right(-current_speed);
          printf("BCK\r\n");
          break;
        case 0x03:
          Motor_Left(-current_speed);
          Motor_Right(current_speed);
          printf("LEFT\r\n");
          break;
        case 0x04:
          Motor_Left(current_speed);
          Motor_Right(-current_speed);
          printf("RIGHT\r\n");
          break;
        case 0x05:
          Motor_Stop();
          current_mode = MODE_IDLE;
          printf("STOP\r\n");
          break;
        case 0x06:
          Motor_Left(-current_speed);
          Motor_Right(current_speed);
          waitms(2100);
          Motor_Stop();
          current_mode = MODE_IDLE;
          printf("ROT180 complete\r\n");
          break;
        case 0x09:
          Motor_Left(current_speed);
          Motor_Right(current_speed / 2);
          printf("FWD-R\r\n");
          break;
        case 0x0A:
          Motor_Left(current_speed / 2);
          Motor_Right(current_speed);
          printf("FWD-L\r\n");
          break;
        case 0x0B:
          Motor_Left(-current_speed);
          Motor_Right(-current_speed / 2);
          printf("BCK-R\r\n");
          break;
        case 0x0C:
          Motor_Left(-current_speed / 2);
          Motor_Right(-current_speed);
          printf("BCK-L\r\n");
          break;
        }
      }
    }

    // emergency braking - lidar detected something too close
    static int collision_halted = 0;
    static unsigned int halt_start_sweep_count = 0;
    static bool sweep_track_started = false;

    if (alert_mode == ALERT_CRITICAL && current_mode != MODE_IDLE) {
      Motor_Stop();
      collision_halted = 1;
      sweep_track_started = false;
      continue; // dont do anything until obstacle is gone
    } else if (collision_halted == 1) {
      if (alert_mode == ALERT_CLEAR) {
        // wait for 2 full sweeps to make sure its actually gone
        if (!sweep_track_started) {
          halt_start_sweep_count = nema17_get_sweep_count();
          sweep_track_started = true;
          printf("[SAFETY] Obstacle removed. Scanning area twice before "
                 "resuming...\r\n");
        } else {
          if ((nema17_get_sweep_count() - halt_start_sweep_count) >= 2) {
            collision_halted = 0;
            sweep_track_started = false;
            printf("[SAFETY] Area clear! Resuming operation.\r\n");
          }
        }
      } else {
        // something came back, reset
        sweep_track_started = false;
      }

      Motor_Stop();
      continue;
    }

    // auto mode - follow the wire
    if (current_mode == MODE_AUTO) {

      if (intersection_cooldown > 0) {
        intersection_cooldown -= loop_us;
        if (intersection_cooldown < 0)
          intersection_cooldown = 0;
      }

      int L = Read_ADC(CH_LEFT);
      int R = Read_ADC(CH_RIGHT);
      int M = Read_ADC(CH_MIDDLE);

      if (current_turn_state == TURN_NONE) {
        // lost the wire? back up and try again
        if ((L + R) < 200) {
          printf("[SAFETY] Wire lost! L:%d R:%d. Reversing...\r\n", L, R);
          Motor_Left(-30);
          Motor_Right(-30);
          waitms(500);
          Motor_Stop();
          waitms(50);

          // creep forward to see if we found it again
          Motor_Left(20);
          Motor_Right(20);
          waitms(200);
          Motor_Stop();
          continue;
        }

        current_state = calc_error(L, R, M);

        // intersection detected?
        if (current_state.intersection && intersection_cooldown <= 0) {
          printf(">>> INTERSECTION %d DETECTED. <<<\r\n",
                 current_intersection_idx + 1);
          turn_action_t act = AUTO_PATHS[active_path][current_intersection_idx];

          if (current_intersection_idx < MAX_INTERSECTIONS - 1) {
            current_intersection_idx++;
          }

          if (act == TURN_STP) {
            printf("Action: STOP\r\n");
            Motor_Stop();
            current_mode = MODE_IDLE;
            continue;
          } else if (act == TURN_FWD) {
            printf("Action: FORWARD (Wait 1s)\r\n");
            intersection_cooldown = 1000000; // 1s cooldown so we dont re-trigger
          } else {
            printf("Action: %s (Turn)\r\n", act == TURN_LFT ? "LEFT" : "RIGHT");
            current_turn_state = TURN_BLIND;
            turn_timer_us = 0;
            current_turn_dir = act;

            // hard pivot
            if (act == TURN_LFT) {
              Motor_Left(-80);
              Motor_Right(80);
            } else {
              Motor_Left(80);
              Motor_Right(-80);
            }
            continue;
          }
        }

        float adjustment = pid_calc(&steering_pid, current_state.robot_error);

        int base_speed = 32;

        if (alert_mode == ALERT_WARNING) {
          base_speed = 13; // slow down, something nearby
        }

        int l_speed = base_speed - (int)adjustment;
        int r_speed = base_speed + (int)adjustment;

        if (l_speed < -100)
          l_speed = -100;
        if (l_speed > 100)
          l_speed = 100;
        if (r_speed < -100)
          r_speed = -100;
        if (r_speed > 100)
          r_speed = 100;

        Motor_Left(l_speed);
        Motor_Right(r_speed);

        // dont spam the serial, only print every ~80 loops
        static uint16_t auto_print_counter = 0;
        if (++auto_print_counter >= 80) {
          turn_action_t next_act =
              AUTO_PATHS[active_path][current_intersection_idx];
          const char *act_str = (next_act == TURN_LFT)   ? "LFT"
                                : (next_act == TURN_RGT) ? "RGT"
                                : (next_act == TURN_FWD) ? "FWD"
                                                         : "STOP";

          printf("SUM:%d(BL:%d) L:%4d R:%4d Err:%+5.2f Mot:%3d,%3d | INT #%d: %s\r\n", (L+R), (int)get_baseline_lr(), L,
                 R, (double)current_state.robot_error, l_speed, r_speed,
                 current_intersection_idx + 1, act_str);
          auto_print_counter = 0;
        }
      }
      // turning: first spin blindly for 650ms to get off the wire
      else if (current_turn_state == TURN_BLIND) {
        turn_timer_us += loop_us;
        if (turn_timer_us > 650000) {
          current_turn_state = TURN_SEEK;
          printf("650ms Blind Spin done. Seeking wire...\r\n");
        }
      } else if (current_turn_state == TURN_SEEK) {
        // keep spinning until we pick up the new wire
        turn_timer_us += loop_us;
        if ((L + R) > (int)(get_baseline_lr() * 0.6f)) {
          printf("Wire Locked! Resuming PID tracking...\r\n");

          // quick counter-thrust to kill spin momentum
          if (current_turn_dir == TURN_LFT) {
            Motor_Left(40);
            Motor_Right(-40);
          } else {
            Motor_Left(-40);
            Motor_Right(40);
          }
          waitms(30);

          current_turn_state = TURN_NONE;

          // reset PID so it doesnt freak out from the turn
          steering_pid.integral = 0.0f;
          steering_pid.previous_error = 0.0f;

          // cooldown so we dont immediately trigger the next intersection
          intersection_cooldown = 500000;
        } else if (turn_timer_us > 3000000) {
          // been spinning for 3 seconds, something went wrong
          printf("[ERROR] Failed to find wire after turn! Stopping.\r\n");
          Motor_Stop();
          current_mode = MODE_IDLE;
          current_turn_state = TURN_NONE;
        }
      }
    }
    // deadman switch - stop if we havent heard from the remote in 1 second
    else if (current_mode == MODE_MANUAL) {
      if (us_since_last_ir > 1000000UL) {
        Motor_Stop();
        current_mode = MODE_IDLE;
        printf("[SAFETY] Signal lost! Brakes applied.\r\n");
        us_since_last_ir = 0;
      }
    }
  }
}

// TIM21 setup - free running 1us counter for measuring IR pulses
static void TIM21_Init(void) {
  RCC->APB2ENR |= RCC_APB2ENR_TIM21EN;
  TIM21->PSC = 31; // 32 MHz / 32 = 1 MHz -> 1 us tick
  TIM21->ARR = 0xFFFF;
  TIM21->CNT = 0;
  TIM21->CR1 = TIM_CR1_CEN;
}

// set up PA11 as interrupt input for IR receiver
static void EXTI_IR_Init(void) {
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

  GPIOA->MODER &= ~(3U << (IR_PIN * 2));
  GPIOA->PUPDR = (GPIOA->PUPDR & ~(3U << (IR_PIN * 2))) | (1U << (IR_PIN * 2));

  SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~(0xFU << 12)) | (0U << 12);

  EXTI->IMR |= (1U << IR_PIN);  // enable
  EXTI->FTSR |= (1U << IR_PIN); // trigger on both edges
  EXTI->RTSR |= (1U << IR_PIN);

  NVIC_SetPriority(EXTI4_15_IRQn, 0);
  NVIC_EnableIRQ(EXTI4_15_IRQn);
}

// IR interrupt handler (called on every edge from TSOP33338)
void EXTI4_15_Handler(void) {
  if (!(EXTI->PR & (1U << IR_PIN)))
    return;
  EXTI->PR = (1U << IR_PIN); // clear pending

  if (!(GPIOA->IDR & (1U << IR_PIN))) {
    // falling edge = start of mark
    ir_t_fall = TIM21->CNT;
  } else {
    // rising edge = end of mark, measure how long it was
    uint16_t mark = (uint16_t)(TIM21->CNT - ir_t_fall);

    if (ir_state == IR_IDLE) {
      // start mark is ~2400us
      if (mark >= 1800U && mark <= 3200U) {
        ir_state = IR_SYNC;
        ir_bits = 0;
        ir_count = 0;
      }
    } else {
      // data bit: long mark = 1, short mark = 0
      uint8_t bit = (mark >= 900U) ? 1U : 0U;
      ir_bits |= (uint8_t)(bit << ir_count);
      ir_count++;

      if (ir_count == 8U) {
        if (ir_state == IR_SYNC) {
          ir_state = (ir_bits == SYNC_BYTE) ? IR_CMD : IR_IDLE;
        } else {
          ir_cmd = ir_bits;
          ir_new = 1;
          ir_state = IR_IDLE;
        }
        ir_bits = 0;
        ir_count = 0;
      }
    }
  }
}

// ADC init for reading the inductors
void ADC_Init(void) {
  RCC->IOPENR |= BIT0;
  RCC->APB2ENR |= BIT9;
  GPIOA->MODER |= (BIT0 | BIT1 | BIT2 | BIT3 | BIT8 | BIT9);

  // Enable VREFINT (Internal Reference)
  ADC->CCR |= BIT22;

  if ((ADC1->CR & BIT0) != 0)
    ADC1->CR |= BIT1;
  while ((ADC1->CR & BIT0) != 0)
    ;

  ADC1->CR |= BIT31;
  while (ADC1->CR & BIT31)
    ;

  // Increase Sample Time (SMP) to at least 12.5 cycles
  ADC1->SMPR |= (BIT0 | BIT1); // Longer sampling for 32MHz clock

  ADC1->CFGR2 |= BIT30;
}

int Read_ADC(int channel) {
  ADC1->CHSELR = (1 << channel);
  ADC1->CR |= BIT0;
  while (!(ADC1->ISR & BIT0))
    ;
  ADC1->CR |= BIT2;
  while (!(ADC1->ISR & BIT2))
    ;
  return ADC1->DR;
}
