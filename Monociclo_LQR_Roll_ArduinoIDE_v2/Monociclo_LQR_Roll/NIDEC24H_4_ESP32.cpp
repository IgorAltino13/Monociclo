/*
 *  NIDEC24H_4_ESP32.cpp
 *
 *  Driver NIDEC24H adaptado para receber PWM assinado vindo do LQR.
 *  Compatível com Arduino-ESP32 core 2.x e 3.x.
 */

#include "NIDEC24H_4_ESP32.h"

static void nidecLedcWrite(motor *motorToControl, int duty)
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  // Arduino-ESP32 3.x: ledcWrite usa o pino GPIO.
  ledcWrite(motorToControl->pwm, duty);
#else
  // Arduino-ESP32 2.x: ledcWrite usa o canal PWM.
  ledcWrite(motorToControl->pwm_ch, duty);
#endif
}

static void nidecLedcAttach(motor *motorToSetup)
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  // Arduino-ESP32 3.x: ledcSetup/ledcAttachPin foram substituídos por ledcAttach.
  ledcAttach(motorToSetup->pwm, BASE_FREQ, TIMER_BIT);
#else
  // Arduino-ESP32 2.x.
  ledcSetup(motorToSetup->pwm_ch, BASE_FREQ, TIMER_BIT);
  ledcAttachPin(motorToSetup->pwm, motorToSetup->pwm_ch);
#endif
}

void motorInit(motor *motorToInit, int enc_a, int enc_b, int dir, int pwm, int brake, int pwm_ch)
{
  motorToInit->enc_a = enc_a;
  motorToInit->enc_b = enc_b;
  motorToInit->dir = dir;
  motorToInit->pwm = pwm;
  motorToInit->brake = brake;
  motorToInit->pwm_ch = pwm_ch;
}

void motorControl(motor *motorToControl, int pwm)
{
  int pwm_abs = pwm;

  if (pwm_abs < 0)
  {
    digitalWrite(motorToControl->dir, LOW);
    pwm_abs = -pwm_abs;
  }
  else
  {
    digitalWrite(motorToControl->dir, HIGH);
  }

  if (pwm_abs > NIDEC_PWM_MAX) pwm_abs = NIDEC_PWM_MAX;
  if (pwm_abs < 0) pwm_abs = 0;

#if NIDEC_PWM_ACTIVE_LOW
  nidecLedcWrite(motorToControl, NIDEC_PWM_MAX - pwm_abs);
#else
  nidecLedcWrite(motorToControl, pwm_abs);
#endif
}

void motorStop(motor *motorToControl)
{
  motorControl(motorToControl, 0);
}

void motorSetup(motor *motorToSetup)
{
  pinMode(motorToSetup->brake, OUTPUT);
  digitalWrite(motorToSetup->brake, HIGH);
  pinMode(motorToSetup->dir, OUTPUT);

  nidecLedcAttach(motorToSetup);

  motorStop(motorToSetup);
}

void encoderSetup(motor *motorToInit, angleControl *control)
{
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  control->encoder.attachFullQuad(motorToInit->enc_b, motorToInit->enc_a);
  control->encoder.clearCount();
  control->encoder_count = 0;
  control->last_encoder_count = 0;
}
