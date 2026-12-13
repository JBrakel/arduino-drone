#ifndef PID_H
#define PID_H
#include "config.h"

void pid_init(PID *pid);
float pid_compute(PID *pid, float desired, float measured, float dt);

#endif // PID_H
