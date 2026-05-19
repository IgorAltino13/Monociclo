#ifndef CONTROL_H
#define CONTROL_H

#include <ESP32Encoder.h>
#include <Arduino.h>
#include <stdint.h>
#include <math.h>

#define WHEEL_RADIUS_M              0.0425f
#define ENCODER_COUNTS_PER_REV      1800.0f
#define GEAR_SMALL_DIAMETER_MM      11.6f
#define GEAR_LARGE_DIAMETER_MM      52.9f
#define TRANSMISSION_EFFICIENCY     0.85f

#define DEFAULT_TR_LIMIT_NM         0.30f
#define DEFAULT_PWM_GAIN            180.0f
#define DEFAULT_PWM_MAX             45.0f

typedef struct controlStructure
{
  float K1;
  float K2;
  float K3;
  float K4;

  float body_position;
  float body_speed;

  float wheel_position;
  float wheel_speed;

  ESP32Encoder encoder;
  int64_t encoder_count;
  int64_t last_encoder_count;

  float wheel_radius_m;
  float encoder_counts_per_rev;
  float meters_per_count;
  float gear_ratio;
  float transmission_efficiency;

  float torque_ref_Nm;
  float motor_torque_ref_Nm;

  float torque_limit_Nm;

  // Conversao torque -> PWM
  // Agora nao existe mais zona morta fixa.
  // pwm = pwm_gain * Tr
  float pwm_gain;
  float pwm_max;

  int encoder_sign;
  int imu_sign;
  int motor_sign;
  float control_sign;

} angleControl;

void controlInit(angleControl *control,
                 float K1,
                 float K2,
                 float K3,
                 float K4,
                 ESP32Encoder encoder);

void controlSetMechanicalParams(angleControl *control,
                                float wheel_radius_m,
                                float encoder_counts_per_rev,
                                float gear_ratio,
                                float transmission_efficiency);

// Agora:
// parametro 1: controle
// parametro 2: limite de torque [N.m]
// parametro 3: ganho PWM por N.m
// parametro 4: PWM maximo
void controlSetTorqueToPwmParams(angleControl *control,
                                 float torque_limit_Nm,
                                 float pwm_gain,
                                 float pwm_max);

void controlSetSigns(angleControl *control,
                     int encoder_sign,
                     int imu_sign,
                     int motor_sign,
                     float control_sign);

void resetControl(angleControl *control);

void updateWheelStates(angleControl *control, float Ts);

float executeControlTorque(angleControl *control, float Ts);

int executeControl(angleControl *control, float Ts);

#endif