#ifndef PIDCALC_H
#define PIDCALC_H

typedef struct{
    float Kp; // Proportional gain
    float Ki; // Integral gain
    float Kd; // Derivative gain
    float previous_error; // Previous error for derivative calculation
    float integral; // Integral of the error for integral calculation
}pid_ctrl_t;

// set up pid gains, zeros out prev error and integral
void pid_init(pid_ctrl_t* pid, float kp, float ki, float kd);

// feed in the current error, get back the correction value
float pid_calc(pid_ctrl_t* pid, float error);


#endif