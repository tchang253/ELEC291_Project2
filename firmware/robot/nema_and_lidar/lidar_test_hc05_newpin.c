// lidar + bluetooth telemetry + buzzer/LED alerts
// reads TFmini over I2C, sends CSV data over USART2 (HC-05)

#include "lidar_test_hc05_newpin.h"
#include "../Common/Include/stm32l051xx.h"
#include "nema17_test_newpin.h"
#include <stdint.h>
#include "../motor.h"

extern int get_current_mode(void);

#define TFMINI_ADDR_7BIT 0x10
#define SYSCLK 32000000L

// obstacle detection thresholds (in cm)
#define WARNING_MIN_CM 15.0f
#define WARNING_MAX_CM 20.0f
#define CRITICAL_MAX_CM 15.0f
#define DANGER_ANGLE_DEG 45.0f  // only care about stuff in front
#define MIN_STRENGTH 50U        // ignore weak readings
#define TRIGGER_COUNT 5U        // need 5 in a row to trigger

// buzzer timing (TIM6 runs at 4 kHz)
#define BUZZ_LATCH_TICKS 4000U  // 1 second of buzzing

volatile int alert_mode = ALERT_CLEAR;
volatile unsigned int critical_buzz_ticks = 0;
volatile unsigned int buzz_phase_div = 0;
volatile int buzz_phase_on = 0;

static unsigned int warning_count = 0;
static unsigned int critical_count = 0;
static unsigned int clear_count = 0;
static unsigned int led_latch_updates = 0;

static unsigned long timestamp_ms = 0;

#define BUZZ_PHASE_TICKS 1000U  // 0.25s beep cycle
#define LED_LATCH_UPDATES 200U  // keep LED on for 2s after detection

// USART2 for bluetooth (HC-05 on PA2/PA3)

static void uart2_init(void) {
  RCC->IOPENR |= BIT0;   // GPIOA clock
  RCC->APB1ENR |= BIT17; // USART2 clock

  GPIOA->MODER &= ~((3U << (2 * 2)) | (3U << (3 * 2)));
  GPIOA->MODER |= ((2U << (2 * 2)) | (2U << (3 * 2)));

  GPIOA->OTYPER &= ~(BIT2 | BIT3);
  GPIOA->OSPEEDR |= ((3U << (2 * 2)) | (3U << (3 * 2)));
  GPIOA->PUPDR &= ~((3U << (2 * 2)) | (3U << (3 * 2)));

  // AF4 = USART2 on PA2 / PA3
  GPIOA->AFR[0] &= ~((0xFU << (2 * 4)) | (0xFU << (3 * 4)));
  GPIOA->AFR[0] |= ((4U << (2 * 4)) | (4U << (3 * 4)));

  USART2->CR1 = 0;
  USART2->CR2 = 0;
  USART2->CR3 = 0;

  USART2->BRR = (uint32_t)(SYSCLK / 115200L);

  USART2->CR1 |= BIT3 | BIT2; // TE, RE
  USART2->CR1 |= BIT0;        // UE
}

static void uart2_putc(char c) {
  while ((USART2->ISR & BIT7) == 0)
    ;
  USART2->TDR = (uint8_t)c;
}

static void uart2_puts(const char *s) {
  while (*s) {
    uart2_putc(*s++);
  }
}

static void uart2_print_uint(unsigned long n) {
  char buf[10];
  int i = 0;

  if (n == 0) {
    uart2_putc('0');
    return;
  }

  while (n > 0) {
    buf[i++] = '0' + (n % 10);
    n /= 10;
  }

  while (i--) {
    uart2_putc(buf[i]);
  }
}

static void uart2_print_int(int n) {
  if (n < 0) {
    uart2_putc('-');
    uart2_print_uint((unsigned long)(-n));
  } else {
    uart2_print_uint((unsigned long)n);
  }
}

static void uart2_print_float_1dp(float x) {
  unsigned long whole;
  unsigned long frac;

  if (x < 0.0f) {
    uart2_putc('-');
    x = -x;
  }

  whole = (unsigned long)x;
  frac = (unsigned long)((x - (float)whole) * 10.0f + 0.5f);

  if (frac >= 10U) {
    whole++;
    frac = 0;
  }

  uart2_print_uint(whole);
  uart2_putc('.');
  uart2_putc((char)('0' + frac));
}

// GPIO for LEDs and buzzer

static void alert_gpio_init(void) {
  RCC->IOPENR |= BIT1 | BIT0; // GPIOB and GPIOA clocks

  // PB5 = Red LED output
  GPIOB->MODER &= ~(3U << (5 * 2));
  GPIOB->MODER |= (1U << (5 * 2));

  // PB4 = buzzer output
  GPIOB->MODER &= ~(3U << (4 * 2));
  GPIOB->MODER |= (1U << (4 * 2));

  // PA8 = Green LED output
  GPIOA->MODER &= ~(3U << (8 * 2));
  GPIOA->MODER |= (1U << (8 * 2));

  GPIOB->OTYPER &= ~(BIT5 | BIT4);
  GPIOB->ODR &= ~(BIT5 | BIT4);

  GPIOA->OTYPER &= ~(BIT8);
  GPIOA->ODR |= BIT8; // Turn on Green initially
}

// buzzer timer - 4kHz so we can also drive the stepper from here

static void buzzer_timer_init(void) {
  RCC->APB1ENR |= BIT4; // TIM6 clock enable

  TIM6->CR1 = 0;
  TIM6->PSC = 31;  // 32 MHz / 32 = 1 MHz
  TIM6->ARR = 249; // 4 kHz ISR (keeps NEMA17 timing correct)
  TIM6->CNT = 0;
  TIM6->EGR = BIT0;
  TIM6->SR = 0;
  TIM6->DIER |= BIT0;
  TIM6->CR1 |= BIT0;

  NVIC->ISER[0] |= (1U << 17);
}

void TIM6_Handler(void) {
  if (TIM6->SR & BIT0) {
    TIM6->SR &= ~BIT0;
    nema17_tick();

    // toggle PB4 at 4kHz = 2kHz square wave buzzer
    if (critical_buzz_ticks > 0U) {
      critical_buzz_ticks--;
      GPIOB->ODR ^= BIT4;
    } else {
      GPIOB->ODR &= ~BIT4;
    }
  }
}

// check if angle is in the danger zone (front of robot)

static int is_in_front_zone(float angle_deg) {
  return (angle_deg >= -DANGER_ANGLE_DEG) && (angle_deg <= DANGER_ANGLE_DEG);
}

static int qualifies_warning(float angle_deg, float dist_cm,
                             uint16_t strength) {
  if (dist_cm <= 0.0f)
    return 0;
  if (strength < MIN_STRENGTH)
    return 0;
  if (!is_in_front_zone(angle_deg))
    return 0;

  return (dist_cm > WARNING_MIN_CM && dist_cm <= WARNING_MAX_CM);
}

static int qualifies_critical(float angle_deg, float dist_cm,
                              uint16_t strength) {
  if (dist_cm < 0.0f)
    return 0;
  if (strength < MIN_STRENGTH)
    return 0;
  if (!is_in_front_zone(angle_deg))
    return 0;

  return (dist_cm >= 0.0f && dist_cm <= CRITICAL_MAX_CM);
}

static int classify_status(float angle_deg, float dist_cm, uint16_t strength) {
  if (qualifies_critical(angle_deg, dist_cm, strength))
    return ALERT_CRITICAL;
  if (qualifies_warning(angle_deg, dist_cm, strength))
    return ALERT_WARNING;
  return ALERT_CLEAR;
}

// update alert state based on latest reading

static void update_alerts(float angle_deg, float dist_cm, uint16_t strength) {
  int warning_now = qualifies_warning(angle_deg, dist_cm, strength);
  int critical_now = qualifies_critical(angle_deg, dist_cm, strength);

  if (critical_now) {
    critical_count++;
    warning_count = 0;
    clear_count = 0;

    critical_buzz_ticks = BUZZ_LATCH_TICKS;
    led_latch_updates = LED_LATCH_UPDATES;

    if (critical_count >= TRIGGER_COUNT)
      alert_mode = ALERT_CRITICAL;
  } else if (warning_now) {
    warning_count++;
    critical_count = 0;
    clear_count = 0;

    led_latch_updates = LED_LATCH_UPDATES;

    if (warning_count >= TRIGGER_COUNT)
      alert_mode = ALERT_WARNING;
  } else {
    clear_count++;
    warning_count = 0;
    critical_count = 0;

    if (clear_count >= TRIGGER_COUNT)
      alert_mode = ALERT_CLEAR;
  }

  if (led_latch_updates > 0U) {
    led_latch_updates--;

    if (alert_mode == ALERT_CRITICAL || alert_mode == ALERT_WARNING) {
      GPIOB->ODR |= BIT5;  // Turn Red ON
      GPIOA->ODR &= ~BIT8; // Turn Green OFF
    } else {
      // Still latching, leave it alone
    }
  } else {
    GPIOB->ODR &= ~BIT5; // Turn Red OFF
    GPIOA->ODR |= BIT8;  // Turn Green ON!
  }
}

// I2C1 for TFmini lidar (PB6=SCL, PB7=SDA)

static void i2c1_init(void) {
  RCC->IOPENR |= BIT1;
  RCC->APB1ENR |= BIT21;

  // PB6 = I2C1_SCL, PB7 = I2C1_SDA
  GPIOB->MODER &= ~((3U << (6 * 2)) | (3U << (7 * 2)));
  GPIOB->MODER |= ((2U << (6 * 2)) | (2U << (7 * 2)));

  GPIOB->OTYPER |= (BIT6 | BIT7);
  GPIOB->PUPDR &= ~((3U << (6 * 2)) | (3U << (7 * 2)));

  GPIOB->AFR[0] &= ~((0xFU << (6 * 4)) | (0xFU << (7 * 4)));
  GPIOB->AFR[0] |= ((1U << (6 * 4)) | (1U << (7 * 4)));

  I2C1->CR1 = 0;
  I2C1->TIMINGR = 0x00303D5B;

  I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
              I2C_ICR_ARLOCF | I2C_ICR_OVRCF | I2C_ICR_TIMOUTCF |
              I2C_ICR_ALERTCF;

  I2C1->CR1 |= I2C_CR1_PE;
}

static int i2c1_wait_while_busy(void) {
  int timeout = 100000;
  while ((I2C1->ISR & I2C_ISR_BUSY) && --timeout)
    ;
  return (timeout > 0);
}

static int i2c1_write(uint8_t addr7, const uint8_t *data, int len) {
  int i;
  int timeout;

  if (!i2c1_wait_while_busy())
    return 0;

  I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
              I2C_ICR_ARLOCF | I2C_ICR_OVRCF | I2C_ICR_TIMOUTCF |
              I2C_ICR_ALERTCF;

  I2C1->CR2 = 0;
  I2C1->CR2 |= ((uint32_t)addr7 << 1);
  I2C1->CR2 |= ((uint32_t)len << 16);
  I2C1->CR2 |= I2C_CR2_AUTOEND;
  I2C1->CR2 |= I2C_CR2_START;

  for (i = 0; i < len; i++) {
    timeout = 100000;
    while (!(I2C1->ISR & (I2C_ISR_TXIS | I2C_ISR_NACKF)) && --timeout)
      ;
    if (timeout == 0)
      return 0;

    if (I2C1->ISR & I2C_ISR_NACKF) {
      I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
      return 0;
    }

    I2C1->TXDR = data[i];
  }

  timeout = 100000;
  while (!(I2C1->ISR & (I2C_ISR_STOPF | I2C_ISR_NACKF)) && --timeout)
    ;
  if (timeout == 0)
    return 0;

  if (I2C1->ISR & I2C_ISR_NACKF) {
    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
    return 0;
  }

  I2C1->ICR = I2C_ICR_STOPCF;
  return 1;
}

static int i2c1_read(uint8_t addr7, uint8_t *data, int len) {
  int i;
  int timeout;

  if (!i2c1_wait_while_busy())
    return 0;

  I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
              I2C_ICR_ARLOCF | I2C_ICR_OVRCF | I2C_ICR_TIMOUTCF |
              I2C_ICR_ALERTCF;

  I2C1->CR2 = 0;
  I2C1->CR2 |= ((uint32_t)addr7 << 1);
  I2C1->CR2 |= I2C_CR2_RD_WRN;
  I2C1->CR2 |= ((uint32_t)len << 16);
  I2C1->CR2 |= I2C_CR2_AUTOEND;
  I2C1->CR2 |= I2C_CR2_START;

  for (i = 0; i < len; i++) {
    timeout = 100000;
    while (!(I2C1->ISR & (I2C_ISR_RXNE | I2C_ISR_NACKF)) && --timeout)
      ;
    if (timeout == 0)
      return 0;

    if (I2C1->ISR & I2C_ISR_NACKF) {
      I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
      return 0;
    }

    data[i] = (uint8_t)I2C1->RXDR;
  }

  timeout = 100000;
  while (!(I2C1->ISR & I2C_ISR_STOPF) && --timeout)
    ;
  if (timeout == 0)
    return 0;

  I2C1->ICR = I2C_ICR_STOPCF;
  return 1;
}

static int tfmini_read_frame(uint8_t *buf9) {
  static const uint8_t cmd[5] = {0x5A, 0x05, 0x00, 0x01, 0x60};

  if (!i2c1_write(TFMINI_ADDR_7BIT, cmd, 5))
    return 0;

  // replaced blocking delay with non-blocking poll in lidar_update()

  if (!i2c1_read(TFMINI_ADDR_7BIT, buf9, 9))
    return 0;

  return 1;
}



void lidar_init(void) {
  i2c1_init();
  uart2_init();
  alert_gpio_init();
  buzzer_timer_init();
  // delay_ms(50); // not needed anymore

  uart2_puts("\r\nTFmini I2C lidar USART2 test\r\n");
  uart2_puts("Format: time_ms,mode,left_pwm,right_pwm,angle_tenths,distance_cm,status\r\n");
  uart2_puts("Status: 0=clear, 1=warning, 2=critical\r\n");
  uart2_puts("Example: 100,2,-34,34,-450,37.0,1\r\n");
}

extern volatile uint32_t global_time_us;

static uint32_t last_lidar_us = 0;

void lidar_update(void) {
  if ((global_time_us - last_lidar_us) < 10000)
    return; // Wait 10ms
  last_lidar_us = global_time_us;
  timestamp_ms = global_time_us / 1000;
  uint8_t buf[9];
  uint16_t raw_dist;
  uint16_t strength = 0;
  float dist_cm;
  int angle_tenths;
  float angle_deg;
  int status;

  angle_tenths = nema17_get_angle_tenths();
  angle_deg = (float)angle_tenths / 10.0f;

  if (tfmini_read_frame(buf) && buf[0] == 0x59 && buf[1] == 0x59) {
    raw_dist = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
    strength = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
    dist_cm = (float)raw_dist;

    status = classify_status(angle_deg, dist_cm, strength);
    update_alerts(angle_deg, dist_cm, strength);

    uart2_print_uint(timestamp_ms);
    uart2_putc(',');
    uart2_print_int(get_current_mode());
    uart2_putc(',');
    uart2_print_int(Motor_GetLeftPWM());
    uart2_putc(',');
    uart2_print_int(Motor_GetRightPWM());
    uart2_putc(',');
    uart2_print_int(angle_tenths);
    uart2_putc(',');
    uart2_print_float_1dp(dist_cm);
    uart2_putc(',');
    uart2_print_int(status);
    uart2_puts("\r\n");
  } else {
    status = 0;
    update_alerts(angle_deg, 0.0f, 0U);

    uart2_print_uint(timestamp_ms);
    uart2_putc(',');
    uart2_print_int(get_current_mode());
    uart2_putc(',');
    uart2_print_int(Motor_GetLeftPWM());
    uart2_putc(',');
    uart2_print_int(Motor_GetRightPWM());
    uart2_putc(',');
    uart2_print_int(angle_tenths);
    uart2_putc(',');
    uart2_print_float_1dp(0.0f);
    uart2_putc(',');
    uart2_print_int(status);
    uart2_puts("\r\n");
  }
}
