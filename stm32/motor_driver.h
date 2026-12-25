#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <stdint.h>

typedef enum
{
    MOTOR_REVERSE = -1,
    MOTOR_OFF = 0,
    MOTOR_FORWARD = 1
} MotorDirection;

void MotorDriver_Init(void);
void MotorDriver_Stop(void);
void MotorDriver_Drive(MotorDirection left, MotorDirection right,
                       uint8_t duty_a, uint8_t duty_b);

#endif
