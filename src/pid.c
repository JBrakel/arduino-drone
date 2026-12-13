#include "pid.h"

void pid_init(PID *pid){
  pid->integral = 0;
  pid->error_prev = 0;
}

// PID controller
float pid_compute(PID *pid, float desired, float measured, float dt){
  float error = desired - measured;
  pid->integral += error * dt;

  float derivative = (error - pid->error_prev) / dt;
  float output = pid->kp * error +
                 pid->ki * pid->integral +
                 pid->kd * derivative;

  pid->error_prev = error;
  return output;
}
