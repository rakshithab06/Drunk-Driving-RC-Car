#include "motor_control.h"
#include "encoder.h"
#include "motor_hat.h"
#include <math.h>

// Internal Motor state
typedef struct {
  double targetRPM;   // requested rpm
  double measuredRPM; // last measured rpm
  double lastError;   // pervious error for derivative
  int pwm;            // current PWN level 0 - 4095
} MotorState;

MotorState motorA, motorB;
I2CDevice *motorDev = NULL;

// Init module and zero controllers
int MotorControl_Init() {
  motorA.targetRPM = motorA.measuredRPM = 0;
  motorB.targetRPM = motorB.measuredRPM = 0;
  motorA.lastError = 0.0;
  motorA.pwm = 0;
  motorB.lastError = 0.0;
  motorB.pwm = 0;
  Motor_SetPWMFreq(motorDev, 0);

  return 0;
}

// Set target rpm
// This still needs to call update to apply rpm top motors
void MotorControl_Set_Target_RPM(double rpmA, double rpmB) {
  motorA.targetRPM = rpmA;
  motorB.targetRPM = rpmB;

  // motorA.pwm = rpmA*6.825;
  // motorB.pwm = rpmB*6.825;
  // PWM_Output_A(motorA.pwm);
  // PWM_Output_B(motorB.pwm);
}

// Output PWM and direction + or - motor A
void PWM_Output_A(int pwm) {
  if (pwm == 0) {
    Motor_Stop_A(motorDev);
    return;
  }
  // Motor_Set_Speed_Forward_A(motorDev, pwm);
  // Motor_SetPWM(motorDev, 1, 0, 100 * (4096 / 100) - 1);
  Motor_Backward_A(motorDev, pwm);

  // Output PWM and direction + or - motor B
}

// Output PWM and direction for motor A
void PWM_Output_B(int pwm) {
  if (pwm == 0) {
    Motor_Stop_B(motorDev);
    return;
  }
  // Motor_Set_Speed_Forward_B(motorDev, pwm);
  // Motor_SetPWM(motorDev, 1, 0, 100 * (4096 / 100) - 1);
  Motor_Forward_B(motorDev, pwm);
}

void TurnLeft(int pwm) {
  // Motor_Backward_A(motorDev, 0);
  Motor_Forward_A(motorDev, pwm);
  Motor_Forward_B(motorDev, pwm);
  motorA.targetRPM = pwm;
  motorB.targetRPM = pwm;
}

void TurnRight(int pwm) {
  Motor_Backward_A(motorDev, pwm);
  // Motor_Forward_B(motorDev, 0);
  Motor_Backward_B(motorDev, pwm);
  motorA.targetRPM = pwm;
  motorB.targetRPM = pwm;
}

void Backup(int pwm) {
  Motor_Forward_A(motorDev, pwm);
  Motor_Backward_B(motorDev, pwm);
  motorA.targetRPM = pwm;
  motorB.targetRPM = pwm;
}

void Forward(int pwm) {
  Motor_Backward_A(motorDev, pwm);
  Motor_Forward_B(motorDev, pwm);
  motorA.targetRPM = pwm;
  motorB.targetRPM = pwm;
}

void Stop() {
  Motor_Backward_A(motorDev, 0);
  Motor_Forward_B(motorDev, 0);
  motorA.targetRPM = 0;
  motorB.targetRPM = 0;
}
/*
// Sync our motors
void Sync_RPM(MotorState* left, MotorState* right)
{
    // Comparing the two motor RPM rates to get difference
    double diff = abs(left->measuredRPM) - abs(right->measuredRPM);

    // COrrection gain
    double correction = 6.825; // approx 1 rpm = +- 6.825 pwm



    if(left->measuredRPM < left->targetRPM)
    {
        left->pwm -= (left->targetRPM - left->measuredRPM) * correction;
    }
    if(left->measuredRPM > left->targetRPM)
    {
       left->pwm += (left->measuredRPM - left->targetRPM) * correction;
    }

    if(right->measuredRPM < right->targetRPM)
    {
        right->pwm -= (right->targetRPM - right->measuredRPM) * correction;
    }
    if(right->measuredRPM > right->targetRPM)
    {
       right->pwm += (right->measuredRPM - right->targetRPM) * correction;
    }

    //printf("***TEST*** diff: %f\n", diff);
    //printf("***TEST*** left.pwm: %d right.pwm: %d\n", left->pwm, right->pwm);



    //printf("***TEST*** left.pwm: %d right.pwm: %d\n", left->pwm, right->pwm);

    // Safety check
    if(left->pwm < 0) left->pwm = 0;
    if(left->pwm > 4095) left->pwm = 4095;

    if(right->pwm < 0) right->pwm = 0;
    if(right->pwm > 4095) right->pwm = 4095;

    printf("[SYNC] Lrpm=%.1f Rrpm=%.1f  diff=%.1f  Lpwm=%d Rpwm=%d\n",
           left->measuredRPM, right->measuredRPM, diff, left->pwm, right->pwm);
}
*/
// Sync the two motors so they match RPM.
// The SLOWER motor becomes the leader.
// The FASTER motor reduces its target to match.
#define MIN_PWM 900 // motors stall below this, tune if needed
#define MAX_PWM 4095
#define RPM_GAIN 6.8 // how many PWM units per 1 rpm difference (tuneable)

void Sync_RPM(MotorState *left, MotorState *right) {
  double L = left->measuredRPM;
  double R = right->measuredRPM;

  // RPM difference (signed)
  double diff = L - R;

  // --- 1. If both motors are stopped, give them starting PWM ---
  if (L < 10 && R < 10) {
    left->pwm = MIN_PWM;
    right->pwm = MIN_PWM;

    printf("[SYNC] Motors stalled -> forcing start PWM L=%d R=%d\n", left->pwm,
           right->pwm);
    return;
  }

  // --- 2. Faster motor gets PWM reduced ---
  if (diff > 0) { // Left is faster
    left->pwm -= diff * RPM_GAIN;
    right->pwm += diff * RPM_GAIN;
  } else if (diff < 0) { // Right is faster
    right->pwm -= (-diff) * RPM_GAIN;
    left->pwm += (-diff) * RPM_GAIN;
  }

  // --- 3. Keep PWM within valid range ---
  if (left->pwm < MIN_PWM)
    left->pwm = MIN_PWM;
  if (right->pwm < MIN_PWM)
    right->pwm = MIN_PWM;

  if (left->pwm > MAX_PWM)
    left->pwm = MAX_PWM;
  if (right->pwm > MAX_PWM)
    right->pwm = MAX_PWM;

  printf("[SYNC] Lrpm=%.1f Rrpm=%.1f diff=%.1f Lpwm=%d Rpwm=%d\n", L, R, diff,
         left->pwm, right->pwm);
}

// Update Measured RPMs run PID steps and send commands to motor hat
void MotorControl_Update(void) {
  Encoder_Update();
  // absolute value avoid negative numbers for reading RPM
  motorA.measuredRPM = Encoder_GetRPM_0();
  motorB.measuredRPM = Encoder_GetRPM_1();

  // try to sync the motors to run at the same rpm before sending to Output_A/B
  // Sync_RPM(&motorA, &motorB);

  // apply to hardware
  printf("***TEST*** motorA.pwm: %d motorB.pwm: %d\n", motorA.pwm, motorB.pwm);
  PWM_Output_A(motorA.targetRPM);
  PWM_Output_B(motorB.targetRPM);
}

// Stop both motors and reset contreoller
void MotorControl_Stop(void) {
  motorA.pwm = motorB.pwm = 0;
  motorA.lastError = motorB.lastError = 0.0;
  Motor_Stop_A(motorDev);
  Motor_Stop_B(motorDev);
}

int PWM_From_RPM(double rpm) {
  const double MAXRPM = 600.0;
  const int MAXPWM = 4095;

  // Scale based on MAX RPM 600
  double scale = rpm / MAXRPM;
  int pwm = (int)(scale * MAXPWM);

  // Safety catch
  if (pwm < 0)
    pwm = 0;
  if (pwm > MAXPWM)
    pwm = MAXPWM;

  return pwm;
}

double MotorControl_GetRPM_A() { return Encoder_GetRPM_0(); }

double MotorControl_GetRPM_B() { return Encoder_GetRPM_1(); }
