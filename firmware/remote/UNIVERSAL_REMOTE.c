#include <EFM8LB1.h>
#include <stdio.h>
#include <string.h>

#define SYSCLK 72000000L // SYSCLK frequency in Hz
#define BAUDRATE 115200L // Baud rate of UART to match Python Controller exactly
#define SARCLK 18000000L

#define CMD_NONE 0
#define CMD_FORWARD 1
#define CMD_BACKWARD 2
#define CMD_LEFT 3
#define CMD_RIGHT 4
#define CMD_STOP 5
#define CMD_ROT180 6
#define CMD_AUTO 8
#define CMD_FWD_RIGHT 9
#define CMD_FWD_LEFT 10
#define CMD_BCK_RIGHT 11
#define CMD_BCK_LEFT 12



#define LCD_RS P1_7
#define LCD_E P2_0
#define LCD_D4 P1_3
#define LCD_D5 P1_2
#define LCD_D6 P1_1
#define LCD_D7 P1_0
#define CHARS_PER_LINE 16

#define IR_OUT P2_1
#define IR_START 0xAA
volatile bit ir_carrier_on = 0;

#define BTN_STOP P2_2
#define BTN_MODE P2_3
#define BTN_JS P2_4
#define BTN_PATH P2_6

#define JOY_X QFP32_MUX_P0_2 // P0.2
#define JOY_Y QFP32_MUX_P0_1 // P0.1

// function prototypes
void InitADC(void);
void InitPinADC(unsigned char portno, unsigned char pinno);
unsigned int ADC_at_Pin(unsigned char pin);
void PORT_Init(void);
char *get_command(unsigned int x, unsigned int y);
void Timer2_Init(void);
unsigned char map_command_to_byte(char *cmd);
void IR_send_mark(unsigned int us);
void IR_send_space(unsigned int us);
void IR_send_bit(bit b);
void IR_send_byte(unsigned char value);
void IR_send_command(unsigned char cmd);
void LCD_4BIT(void);
void LCDprint(char *string, unsigned char line, bit clear);
void waitms(unsigned int ms);

void InitPinADC(unsigned char portno, unsigned char pinno) {
  unsigned char mask = 1 << pinno;
  SFRPAGE = 0x20;
  switch (portno) {
  case 0:
    P0MDIN &= (~mask);
    P0SKIP |= mask;
    break;
  case 1:
    P1MDIN &= (~mask);
    P1SKIP |= mask;
    break;
  case 2:
    P2MDIN &= (~mask);
    P2SKIP |= mask;
    break;
  default:
    break;
  }
  SFRPAGE = 0x00;
}

void InitADC(void) {
  SFRPAGE = 0x00;
  ADEN = 0;
  ADC0CN1 = (0x1 << 6) | (0x0 << 3) | (0x0 << 0);
  ADC0CF0 = ((SYSCLK / SARCLK) << 3) | (0x0 << 2);
  ADC0CF1 = (0 << 7) | (0x1E << 0);
  ADC0CN0 = (0x0 << 7) | (0x0 << 6) | (0x0 << 5) | (0x0 << 4) | (0x0 << 3) |
            (0x0 << 2) | (0x0 << 0);
  ADC0CF2 = (0x0 << 7) | (0x1 << 5) | (0x1F << 0);
  ADC0CN2 = (0x0 << 7) | (0x0 << 0);
  ADEN = 1;
}

unsigned int ADC_at_Pin(unsigned char pin) {
  ADC0MX = pin;
  ADINT = 0;
  ADBUSY = 1;
  while (!ADINT)
    ;
  return ADC0;
}

void PORT_Init(void) {
  P2MDOUT |= 0x02;
  P2MDOUT &= ~0x1C;
  IR_OUT = 0;
}

char *get_command(unsigned int x, unsigned int y) {
  static char msg[3];
  if (BTN_STOP == 0)
    return "S ";
  if (BTN_MODE == 0)
    return "A ";
  if (BTN_JS == 0)
    return "X ";

  if (x > 3200)
    msg[1] = 'F';
  else if (x < 2800)
    msg[1] = 'B';
  else
    msg[1] = '-';

  if (y > 3200)
    msg[0] = 'R';
  else if (y < 2800)
    msg[0] = 'L';
  else
    msg[0] = '-';

  msg[2] = '\0';
  return msg;
}

unsigned char map_command_to_byte(char *cmd) {
  if (strcmp(cmd, "S ") == 0)
    return CMD_STOP;
  if (strcmp(cmd, "A ") == 0)
    return CMD_AUTO;
  if (strcmp(cmd, "X ") == 0)
    return CMD_ROT180;
  if (strcmp(cmd, "-F") == 0)
    return CMD_FORWARD;
  if (strcmp(cmd, "-B") == 0)
    return CMD_BACKWARD;
  if (strcmp(cmd, "L-") == 0)
    return CMD_LEFT;
  if (strcmp(cmd, "R-") == 0)
    return CMD_RIGHT;
  if (strcmp(cmd, "RF") == 0)
    return CMD_FWD_RIGHT;
  if (strcmp(cmd, "LF") == 0)
    return CMD_FWD_LEFT;
  if (strcmp(cmd, "RB") == 0)
    return CMD_BCK_RIGHT;
  if (strcmp(cmd, "LB") == 0)
    return CMD_BCK_LEFT;
  return CMD_STOP;
}

char _c51_external_startup(void) {
  SFRPAGE = 0x00;
  WDTCN = 0xDE;
  WDTCN = 0xAD;
  SFRPAGE = 0x10;
  PFE0CN = 0x20;
  SFRPAGE = 0x00;

  CLKSEL = 0x00;
  CLKSEL = 0x00;
  while ((CLKSEL & 0x80) == 0)
    ;
  CLKSEL = 0x03;
  CLKSEL = 0x03;
  while ((CLKSEL & 0x80) == 0)
    ;

  P0MDOUT |= 0x10;
  P2MDOUT |= 0b_0000_0010;
  XBR0 = 0x01;
  XBR1 = 0X00;
  XBR2 = 0x40;

  SCON0 = 0x10; // Enables Receiver!
  CKCON0 |= 0b_0000_0000;
  TH1 = 0x100 - ((SYSCLK / BAUDRATE) / (2L * 12L));
  TL1 = TH1;
  TMOD &= ~0xf0;
  TMOD |= 0x20;
  TR1 = 1;
  TI = 1;
  return 0;
}

void Timer2_Init(void) {
  CKCON0 |= 0b_0001_0000;
  TMR2CN0 = 0x00;
  TMR2RL = 0x10000L - (SYSCLK / (2L * 38000L));
  TMR2 = TMR2RL;
  ET2 = 1;
  TR2 = 0;
}

void Timer2_ISR(void) interrupt INTERRUPT_TIMER2 {
  TF2H = 0;
  if (ir_carrier_on)
    IR_OUT = !IR_OUT;
  else
    IR_OUT = 0;
}

void Timer3us(unsigned char us) {
  unsigned char i;
  CKCON0 |= 0b_0100_0000;
  TMR3RL = (-(SYSCLK) / 1000000L);
  TMR3 = TMR3RL;
  TMR3CN0 = 0x04;
  for (i = 0; i < us; i++) {
    while (!(TMR3CN0 & 0x80))
      ;
    TMR3CN0 &= ~(0x80);
  }
  TMR3CN0 = 0;
}

void waitms(unsigned int ms) {
  unsigned int j;
  unsigned char k;
  for (j = 0; j < ms; j++)
    for (k = 0; k < 4; k++)
      Timer3us(250);
}

void IR_send_mark(unsigned int us) {
  ir_carrier_on = 1;
  TR2 = 1;
  while (us >= 200) {
    Timer3us(200);
    us -= 200;
  }
  if (us > 0)
    Timer3us((unsigned char)us);
  ir_carrier_on = 0;
  TR2 = 0;
  IR_OUT = 0;
}

void IR_send_space(unsigned int us) {
  ir_carrier_on = 0;
  TR2 = 0;
  IR_OUT = 0;
  while (us >= 200) {
    Timer3us(200);
    us -= 200;
  }
  if (us > 0)
    Timer3us((unsigned char)us);
}

void IR_send_bit(bit b) {
  if (b) {
    IR_send_mark(1200);
    IR_send_space(600);
  } else {
    IR_send_mark(600);
    IR_send_space(1200);
  }
}

void IR_send_byte(unsigned char value) {
  unsigned char i;
  for (i = 0; i < 8; i++) {
    IR_send_bit(value & 0x01);
    value >>= 1;
  }
}

void IR_send_command(unsigned char cmd) {
  IR_send_mark(2400);
  IR_send_space(600);
  IR_send_byte(IR_START);
  IR_send_byte(cmd);
  IR_send_space(3000);
}

void LCD_pulse(void) {
  LCD_E = 1;
  Timer3us(40);
  LCD_E = 0;
}

void LCD_byte(unsigned char x) {
  ACC = x;
  LCD_D7 = ACC_7;
  LCD_D6 = ACC_6;
  LCD_D5 = ACC_5;
  LCD_D4 = ACC_4;
  LCD_pulse();
  Timer3us(40);
  ACC = x;
  LCD_D7 = ACC_3;
  LCD_D6 = ACC_2;
  LCD_D5 = ACC_1;
  LCD_D4 = ACC_0;
  LCD_pulse();
}

void WriteData(unsigned char x) {
  LCD_RS = 1;
  LCD_byte(x);
  waitms(2);
}
void WriteCommand(unsigned char x) {
  LCD_RS = 0;
  LCD_byte(x);
  waitms(5);
}

void LCD_4BIT(void) {
  LCD_E = 0;
  waitms(20);
  WriteCommand(0x33);
  WriteCommand(0x33);
  WriteCommand(0x32);
  WriteCommand(0x28);
  WriteCommand(0x0c);
  WriteCommand(0x01);
  waitms(20);
}

void LCDprint(char *string, unsigned char line, bit clear) {
  int j;
  WriteCommand(line == 2 ? 0xc0 : 0x80);
  waitms(5);
  for (j = 0; string[j] != 0; j++)
    WriteData(string[j]);
  if (clear)
    for (; j < CHARS_PER_LINE; j++)
      WriteData(' ');
}


void UART0_SendString(char *str)
{
    while(*str)
    {
        putchar(*str);
        str++;
    }
}
void main(void) {
  char *joy_cmd;
  char last_joy_cmd[3] = "  ";
  unsigned int x, y;

  char usb_char = 'S';
  unsigned char current_cmd_byte = CMD_STOP;

  unsigned int serial_watchdog = 0; // counts down when USB is active
  bit last_was_usb = 0;

  bit auto_mode_active = 0;
  bit last_btn_mode = 1;
  bit last_btn_path = 1;
  unsigned char current_path = 1;

  LCD_4BIT();
  PORT_Init();
  Timer2_Init();

  InitPinADC(0, 2); // joystick X
  InitPinADC(0, 1); // joystick Y
  InitADC();
  EA = 1;

  LCDprint("UNIVERSAL REMOTE", 1, 1);
  LCDprint("MODE: MANUAL    ", 2, 1);

  while (1) {
    // check if we got something from USB (CV mode)
    if (RI) {
      usb_char = SBUF0;
      RI = 0;
      // reset watchdog, if this expires we fall back to joystick
      serial_watchdog = 35;
    }

    if (serial_watchdog > 0) {
      // USB mode active
      serial_watchdog--;

      if (!last_was_usb) {
        LCDprint("MODE: CV_USB", 1, 1);
        last_was_usb = 1;
      }

      if (usb_char == 'F')
        current_cmd_byte = CMD_FORWARD;
      else if (usb_char == 'B')
        current_cmd_byte = CMD_BACKWARD;
      else if (usb_char == 'L')
        current_cmd_byte = CMD_LEFT;
      else if (usb_char == 'R')
        current_cmd_byte = CMD_RIGHT;
      else
        current_cmd_byte = CMD_STOP;

      // show direction on LCD
      switch (usb_char) {
      case 'F':
        LCDprint("-> FORWARD", 2, 1);
        break;
      case 'B':
        LCDprint("-> BACKWARD", 2, 1);
        break;
      case 'L':
        LCDprint("-> LEFT", 2, 1);
        break;
      case 'R':
        LCDprint("-> RIGHT", 2, 1);
        break;
      default:
        LCDprint("-> STOP", 2, 1);
        break;
      }

    } else {
      // joystick mode (USB timed out or not connected)
      if (last_was_usb) {
        LCDprint("MODE: MANUAL    ", 1, 1);
        last_was_usb = 0;
        auto_mode_active = 0;
        strcpy(last_joy_cmd, "  ");
      }

      // auto mode toggle (falling edge so holding doesnt spam)
      if (BTN_MODE == 0 && last_btn_mode == 1) {
        auto_mode_active = !auto_mode_active;
        if (auto_mode_active) {
          if (current_path == 1) {
            LCDprint("AUTO (PATH 1)  ", 1, 1);
            LCDprint("Seq: F L L F R L R S", 2, 1);
          } else if (current_path == 2) {
            LCDprint("AUTO (PATH 2)  ", 1, 1);
            LCDprint("Seq: L R L R F F S S", 2, 1);
          } else {
            LCDprint("AUTO (PATH 3)  ", 1, 1);
            LCDprint("Seq: R F R L R L F S", 2, 1);
          }
        } else {
          LCDprint("MODE: MANUAL    ", 1, 1);
        }
      }
      last_btn_mode = BTN_MODE;

      // path select button
      if (BTN_PATH == 0 && last_btn_path == 1) {
        current_path++;
        if (current_path > 3)
          current_path = 1;

        if (auto_mode_active) {
          if (current_path == 1) {
            LCDprint("AUTO (PATH 1)  ", 1, 1);
            LCDprint("Seq: F L L F R L R S", 2, 1);
          } else if (current_path == 2) {
            LCDprint("AUTO (PATH 2)  ", 1, 1);
            LCDprint("Seq: L R L R F F S S", 2, 1);
          } else {
            LCDprint("AUTO (PATH 3)  ", 1, 1);
            LCDprint("Seq: R F R L R L F S", 2, 1);
          }
        }
        // still changes in manual mode, just doesnt show on LCD
      }
      last_btn_path = BTN_PATH;

      x = ADC_at_Pin(JOY_X);
      y = ADC_at_Pin(JOY_Y);
      joy_cmd = get_command(x, y);
	printf("X=%u  Y=%u\r\n", x, y);
      // update LCD if joystick moved (manual mode only)
      if (!auto_mode_active && strcmp(joy_cmd, last_joy_cmd) != 0) {
        LCDprint(joy_cmd, 2, 1);
        strcpy(last_joy_cmd, joy_cmd);
      }

      current_cmd_byte = map_command_to_byte(joy_cmd);

      // in auto mode send path command instead of joystick
      if (auto_mode_active) {
        current_cmd_byte = 0x10 + current_path; // 0x11=path1, 0x12=path2, 0x13=path3
      }
    }

    // send the command over IR
    IR_send_command(current_cmd_byte);

    waitms(15); // ~20 packets/sec
  }
}
