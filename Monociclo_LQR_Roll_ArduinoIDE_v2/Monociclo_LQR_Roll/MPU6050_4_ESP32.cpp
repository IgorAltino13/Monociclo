#include "MPU6050_4_ESP32.h"

void imuSetup()
{
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  // Gyro config: +/- 500 graus/s
  Wire.beginTransmission(MPU);
  Wire.write(0x1B);
  Wire.write(1 << 3);
  Wire.endTransmission();

  // Acc config: +/- 2g
  Wire.beginTransmission(MPU);
  Wire.write(0x1C);
  Wire.write(0b00000000);
  Wire.endTransmission();
}

void angleCalc(angleControl *rollControl,
               angleControl *pitchControl,
               kalman *roll_angle,
               kalman *pitch_angle,
               float Ts)
{
  int16_t ax, ay, az, temp, gx, gy, gz;

  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14);

  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  temp = Wire.read() << 8 | Wire.read();
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();

  // Angulos em graus pelo acelerometro
  float ax_angle = atan2((float)ay,
                         sqrt((float)ax * (float)ax + (float)az * (float)az)) * RAD_TO_DEG;

  float ay_angle = atan2((float)ax,
                         sqrt((float)ay * (float)ay + (float)az * (float)az)) * RAD_TO_DEG;

  // Velocidades em graus/s
  float gyrox = (float)gx / 65.5f;
  float gyroy = (float)gy / 65.5f;

  // ==============================
  // ROLL DO MONOCICLO
  // ==============================
  // Caso esteja medindo frente/tras, esta linha troca para o outro eixo.
  // Se o sinal ficar invertido, troque para: -ay_angle, -gyroy
  executeKalman(rollControl, roll_angle, ay_angle, gyroy, Ts);

  // Pitch fica no outro eixo
  executeKalman(pitchControl, pitch_angle, ax_angle, gyrox, Ts);
}

void kalmanInit(kalman *kalmanFilter)
{
  // Parametros mais rapidos para controle de equilibrio
  kalmanFilter->Q.angle = 0.02f;
  kalmanFilter->Q.bias = 0.003f;
  kalmanFilter->R_meas = 0.08f;

  kalmanFilter->U.angle = 0.0f;
  kalmanFilter->U.bias = 0.0f;

  kalmanFilter->P[0][0] = 1.0f;
  kalmanFilter->P[0][1] = 0.0f;
  kalmanFilter->P[1][0] = 0.0f;
  kalmanFilter->P[1][1] = 1.0f;

  kalmanFilter->K[0] = 0.0f;
  kalmanFilter->K[1] = 0.0f;

  kalmanFilter->initialized = false;
}

void executeKalman(angleControl *control,
                   kalman *filter,
                   float angle,
                   float gyroAxis,
                   float Ts)
{
  if (Ts <= 0.0f) return;

  // Inicializa o filtro diretamente no angulo medido
  if (!filter->initialized)
  {
    filter->U.angle = angle;
    filter->U.bias = 0.0f;
    filter->initialized = true;
  }

  // Predicao
  filter->U.angle += (gyroAxis - filter->U.bias) * Ts;

  filter->P[0][0] += (filter->Q.angle - filter->P[0][1] - filter->P[1][0]) * Ts;
  filter->P[0][1] += -filter->P[1][1] * Ts;
  filter->P[1][0] += -filter->P[1][1] * Ts;
  filter->P[1][1] += filter->Q.bias * Ts;

  // Ganho de Kalman
  filter->K[0] = filter->P[0][0] / (filter->P[0][0] + filter->R_meas);
  filter->K[1] = filter->P[1][0] / (filter->P[0][0] + filter->R_meas);

  // Correcao
  float innovation = angle - filter->U.angle;

  filter->U.angle += filter->K[0] * innovation;
  filter->U.bias += filter->K[1] * innovation;

  float P00_temp = filter->P[0][0];
  float P01_temp = filter->P[0][1];

  filter->P[0][0] -= filter->K[0] * P00_temp;
  filter->P[0][1] -= filter->K[0] * P01_temp;
  filter->P[1][0] -= filter->K[1] * P00_temp;
  filter->P[1][1] -= filter->K[1] * P01_temp;

  // Saidas para o LQR em SI
  control->body_position = (float)control->imu_sign * filter->U.angle * DEG_TO_RAD;
  control->body_speed = (float)control->imu_sign * (gyroAxis - filter->U.bias) * DEG_TO_RAD;
}