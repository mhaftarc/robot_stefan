#ifndef MOTOR_H
#define MOTOR_H              // this module is going to be responsible for motor control

#include "esp_err.h"
#include "robot_types.h"

// setup pins and pwm, motors stay off
esp_err_t motor_init(void);

// left/right speed -1..1, minus = backwards
void motor_set(motor_cmd_t cmd);

// both motors off + driver in standby
void motor_stop(void);

#endif
