/*
 * Exemplo de uso do controlador LQR para roll com roda de tracao.
 */

#include <Wire.h>
#include <ESP32Encoder.h>
#include "Control.h"
#include "MPU6050_4_ESP32.h"
#include "NIDEC24H_4_ESP32.h"

// ==============================
// Pinos
// ==============================
#define TRAC_ENC_A   17
#define TRAC_ENC_B   25
#define TRAC_DIR     16
#define TRAC_PWM     27
#define TRAC_BRAKE   14
#define TRAC_PWM_CH  0

// ==============================
// Tempo
// ==============================
const float Ts = 0.01f;
unsigned long lastControlMicros = 0;
unsigned long lastDebugMillis = 0;

// ==============================
// Ganhos atuais
// ==============================
const float K1 = -0.00f;
const float K2 = -0.00f;
const float K3 = -4.17869902f;
const float K4 = -0.3572118f;

// ==============================
// Objetos
// ==============================
motor tractionMotor;
ESP32Encoder tractionEncoder;
ESP32Encoder dummyEncoder;

angleControl rollControl;
angleControl pitchControl;

kalman rollKalman;
kalman pitchKalman;

void setup()
{
  Serial.begin(115200);
  delay(1000);

  Wire.begin();

  imuSetup();
  kalmanInit(&rollKalman);
  kalmanInit(&pitchKalman);

  motorInit(&tractionMotor,
            TRAC_ENC_A,
            TRAC_ENC_B,
            TRAC_DIR,
            TRAC_PWM,
            TRAC_BRAKE,
            TRAC_PWM_CH);

  motorSetup(&tractionMotor);

  controlInit(&rollControl, K1, K2, K3, K4, tractionEncoder);
  controlInit(&pitchControl, 0.0f, 0.0f, 0.0f, 0.0f, dummyEncoder);

  // Parametros mecanicos
  controlSetMechanicalParams(&rollControl,
                             0.0425f,
                             1800.0f,
                             52.9f / 11.6f,
                             0.85f);

  // ============================================================
  // Nova conversao torque -> PWM
  //
  // torque_limit_Nm = 0.30 N.m
  // pwm_gain       = 180 PWM/N.m
  // pwm_max        = 45
  //
  // Sem zona morta fixa.
  // ============================================================
  controlSetTorqueToPwmParams(&rollControl,
                              0.30f,
                              100.0f,
                              55.0f);

  // Sinais
  // Ordem:
  // encoder_sign, imu_sign, motor_sign, control_sign
  //
  // Ajuste se o teste fisico mostrar sinal errado.
  controlSetSigns(&rollControl,
                  -1,
                  -1,
                  1,
                  1.0f);

  encoderSetup(&tractionMotor, &rollControl);

  resetControl(&rollControl);
  resetControl(&pitchControl);

  lastControlMicros = micros();

  Serial.println();
  Serial.println("Sistema inicializado - LQR Roll sem zona morta fixa");
  Serial.print("K1 = "); Serial.println(K1, 8);
  Serial.print("K2 = "); Serial.println(K2, 8);
  Serial.print("K3 = "); Serial.println(K3, 8);
  Serial.print("K4 = "); Serial.println(K4, 8);
  Serial.println();
}

void loop()
{
  unsigned long now = micros();

  if ((now - lastControlMicros) >= 10000UL)
  {
    float Ts_real = (now - lastControlMicros) / 1000000.0f;
    lastControlMicros = now;

    if (Ts_real <= 0.0f || Ts_real > 0.05f)
    {
      Ts_real = Ts;
    }

    // ==============================
    // Leitura da IMU
    // ==============================
    angleCalc(&rollControl,
              &pitchControl,
              &rollKalman,
              &pitchKalman,
              Ts_real);

    // ==============================
    // Protecao contra queda
    // ==============================
    if (fabsf(rollControl.body_position) > 12.0f * DEG_TO_RAD)
    {
      motorStop(&tractionMotor);
      resetControl(&rollControl);

      if (millis() - lastDebugMillis >= 500)
      {
        lastDebugMillis = millis();
        Serial.println("Protecao: angulo maior que 12 graus. Motor parado.");
      }

      return;
    }

    // ==============================
    // Executa LQR
    // ==============================
    int pwm = executeControl(&rollControl, Ts_real);

    // ==============================
    // Aplica no motor
    // ==============================
    motorControl(&tractionMotor, pwm);

    // ==============================
    // Debug
    // ==============================
    if (millis() - lastDebugMillis >= 250)
    {
      lastDebugMillis = millis();

      Serial.print("Ts_real=");
      Serial.print(Ts_real, 4);

      Serial.print(" theta_deg=");
      Serial.print(rollControl.body_position * RAD_TO_DEG, 3);

      Serial.print(" theta_dot_deg_s=");
      Serial.print(rollControl.body_speed * RAD_TO_DEG, 3);

      Serial.print(" x_m=");
      Serial.print(rollControl.wheel_position, 5);

      Serial.print(" xdot_m_s=");
      Serial.print(rollControl.wheel_speed, 5);

      Serial.print(" Tr_Nm=");
      Serial.print(rollControl.torque_ref_Nm, 4);

      Serial.print(" Tmotor_Nm=");
      Serial.print(rollControl.motor_torque_ref_Nm, 4);

      Serial.print(" pwm=");
      Serial.println(pwm);
    }
  }
}