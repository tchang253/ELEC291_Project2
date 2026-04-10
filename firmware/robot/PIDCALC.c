#include "PIDCALC.h"


void pid_init(pid_ctrl_t* pid, float kp, float ki, float kd){
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->previous_error = 0.0f;
    pid->integral = 0.0f;
}

float pid_calc(pid_ctrl_t* pid, float error){
    float P;
    float derivative;

    P = (pid->Kp)*error;
    derivative = error - (pid->previous_error);
    pid->integral += error;

    // clamp integral so it doesnt wind up forever
    if(pid->integral>20.0f){
        pid->integral = 20.0f;
    }
    if(pid->integral<-20.0f){
        pid->integral = -20.0f;
    }

    pid->previous_error = error;

    return P + (pid->integral * pid->Ki) + derivative*(pid->Kd);
}