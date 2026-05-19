/*
 *  NIDEC24H_4_ESP32.h
 *
 *  Driver NIDEC24H mantido compativel com o codigo original.
 *  O PWM recebido por motorControl deve estar em [-255, 255].
 */

#ifndef NIDEC24H_4_ESP32_H
#define NIDEC24H_4_ESP32_H

#include "Control.h"
#include <Arduino.h>

#define TIMER_BIT 8
#define BASE_FREQ 20000
#define NIDEC_PWM_MAX 255

// No NIDEC usado no PFC, menor valor de duty no canal significa maior intensidade.
// Por isso o driver escreve 255 - pwm_abs.
#define NIDEC_PWM_ACTIVE_LOW 1

typedef struct motor
{
  int enc_a;  // Purple wire  - Signal A
  int enc_b;  // Orange wire  - Signal B
  int dir;    // Green wire   - Forward/Reverse
  int pwm;    // White wire   - PWM
  int brake;  // Yellow wire  - Start/Stop
  int pwm_ch; // PWM channel
} motor;

void motorInit(motor *motorToInit, int enc_a, int enc_b, int dir, int pwm, int brake, int pwm_ch);
void motorControl(motor *motorToControl, int pwm);
void motorStop(motor *motorToControl);
void motorSetup(motor *motorToSetup);
void encoderSetup(motor *motorToInit, angleControl *control);

#endif
