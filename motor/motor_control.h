#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "i2c.h"
#include <stdlib.h>

// Initialize the motor control module with the I2C device
// must be called after Motor_Init()
int MotorControl_Init();

// Set Target RPM for left and right wheels
// need to call MotorControl_Update to see effect
void MotorControl_Set_Target_RPM(double rpmA, double rpmB);

// Turn RC car Functions
void TurnRight(int pwm);
void TurnLeft(int pwm);
void Backup(int pwm);
void Forward(int pwm);
void Stop();

// Updates encoder readouts and runs our PID control (hopefully)
void MotorControl_Update();

// Stop both motors
void MotorControl_Stop();

// Limits PWM based on a desired RPM
int PWM_From_RPM(double rpm);

// Get rpms
double MotorControl_GetRPM_A();
double MotorControl_GetRPM_B();

#endif
