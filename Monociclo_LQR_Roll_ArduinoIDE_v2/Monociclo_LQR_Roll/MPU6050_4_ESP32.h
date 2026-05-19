#ifndef MPU6050_4_ESP32_H
#define MPU6050_4_ESP32_H

#include "Wire.h"
#include "Control.h"
#include <Arduino.h>

#define MPU 0x68

typedef struct statesToControl
{
  float angle;
  float bias;
} state;

typedef struct kalmanFilter
{
  state Q;
  float R_meas;
  state U;
  float P[2][2];
  float K[2];
  bool initialized;
} kalman;

void imuSetup();

void angleCalc(angleControl *rollControl,
               angleControl *pitchControl,
               kalman *roll_angle,
               kalman *pitch_angle,
               float Ts);

void kalmanInit(kalman *kalmanFilter);

void executeKalman(angleControl *control,
                   kalman *filter,
                   float angle,
                   float gyroAxis,
                   float Ts);

#endif