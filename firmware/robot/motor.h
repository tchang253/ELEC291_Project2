#ifndef MOTOR_H
#define MOTOR_H

// motor PWM control, see motor.c for pin details

void Motor_Init(void);
void Motor_Left(int speed);   // -100 to 100
void Motor_Right(int speed);  // -100 to 100
int  Motor_GetLeftPWM(void);
int  Motor_GetRightPWM(void);
void Motor_Stop(void);        // electronic brake (both motors 0 duty cycle)

#endif
