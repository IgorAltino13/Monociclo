#include "Control.h"

static float clampFloat(float value, float min_value, float max_value)
{
  if (value > max_value) return max_value;
  if (value < min_value) return min_value;
  return value;
}

void controlInit(angleControl *control,
                 float K1,
                 float K2,
                 float K3,
                 float K4,
                 ESP32Encoder encoder)
{
  control->K1 = K1;
  control->K2 = K2;
  control->K3 = K3;
  control->K4 = K4;

  control->body_position = 0.0f;
  control->body_speed = 0.0f;

  control->wheel_position = 0.0f;
  control->wheel_speed = 0.0f;

  control->encoder = encoder;
  control->encoder_count = 0;
  control->last_encoder_count = 0;

  control->wheel_radius_m = WHEEL_RADIUS_M;
  control->encoder_counts_per_rev = ENCODER_COUNTS_PER_REV;

  control->meters_per_count =
      (2.0f * PI * control->wheel_radius_m) / control->encoder_counts_per_rev;

  control->gear_ratio = GEAR_LARGE_DIAMETER_MM / GEAR_SMALL_DIAMETER_MM;
  control->transmission_efficiency = TRANSMISSION_EFFICIENCY;

  control->torque_ref_Nm = 0.0f;
  control->motor_torque_ref_Nm = 0.0f;

  control->torque_limit_Nm = DEFAULT_TR_LIMIT_NM;
  control->pwm_gain = DEFAULT_PWM_GAIN;
  control->pwm_max = DEFAULT_PWM_MAX;

  control->encoder_sign = 1;
  control->imu_sign = 1;
  control->motor_sign = 1;
  control->control_sign = 1.0f;
}

void controlSetMechanicalParams(angleControl *control,
                                float wheel_radius_m,
                                float encoder_counts_per_rev,
                                float gear_ratio,
                                float transmission_efficiency)
{
  control->wheel_radius_m = wheel_radius_m;
  control->encoder_counts_per_rev = encoder_counts_per_rev;
  control->gear_ratio = gear_ratio;
  control->transmission_efficiency = transmission_efficiency;

  control->meters_per_count =
      (2.0f * PI * control->wheel_radius_m) / control->encoder_counts_per_rev;
}

void controlSetTorqueToPwmParams(angleControl *control,
                                 float torque_limit_Nm,
                                 float pwm_gain,
                                 float pwm_max)
{
  if (torque_limit_Nm > 0.0f)
  {
    control->torque_limit_Nm = torque_limit_Nm;
  }

  if (pwm_gain > 0.0f)
  {
    control->pwm_gain = pwm_gain;
  }

  if (pwm_max > 0.0f)
  {
    control->pwm_max = pwm_max;
  }
}

void controlSetSigns(angleControl *control,
                     int encoder_sign,
                     int imu_sign,
                     int motor_sign,
                     float control_sign)
{
  control->encoder_sign = encoder_sign;
  control->imu_sign = imu_sign;
  control->motor_sign = motor_sign;
  control->control_sign = control_sign;
}

void resetControl(angleControl *control)
{
  control->body_position = 0.0f;
  control->body_speed = 0.0f;

  control->wheel_position = 0.0f;
  control->wheel_speed = 0.0f;

  control->encoder.clearCount();
  control->encoder_count = 0;
  control->last_encoder_count = 0;

  control->torque_ref_Nm = 0.0f;
  control->motor_torque_ref_Nm = 0.0f;
}

void updateWheelStates(angleControl *control, float Ts)
{
  if (Ts <= 0.0f) return;

  int64_t count_now = control->encoder.getCount();
  int64_t delta_count = count_now - control->last_encoder_count;

  control->last_encoder_count = count_now;
  control->encoder_count = count_now;

  float delta_m =
      (float)control->encoder_sign *
      (float)delta_count *
      control->meters_per_count;

  control->wheel_position += delta_m;
  control->wheel_speed = delta_m / Ts;
}

float executeControlTorque(angleControl *control, float Ts)
{
  updateWheelStates(control, Ts);

  float Tr = -(control->K1 * control->wheel_position +
               control->K2 * control->wheel_speed +
               control->K3 * control->body_position +
               control->K4 * control->body_speed);

  Tr = control->control_sign * Tr;

  Tr = clampFloat(Tr,
                  -control->torque_limit_Nm,
                   control->torque_limit_Nm);

  control->torque_ref_Nm = Tr;

  if (control->gear_ratio > 0.0f && control->transmission_efficiency > 0.0f)
  {
    control->motor_torque_ref_Nm =
        Tr / (control->gear_ratio * control->transmission_efficiency);
  }
  else
  {
    control->motor_torque_ref_Nm = Tr;
  }

  return Tr;
}

int executeControl(angleControl *control, float Ts)
{
  float Tr = executeControlTorque(control, Ts);

  // ============================================================
  // Nova conversao torque -> PWM
  // Sem zona morta fixa.
  //
  // pwm = pwm_gain * Tr
  //
  // Exemplo com pwm_gain = 180:
  // Tr = 0.05 N.m -> pwm = 9
  // Tr = 0.10 N.m -> pwm = 18
  // Tr = 0.20 N.m -> pwm = 36
  // Tr = 0.30 N.m -> pwm = 54, depois satura em pwm_max
  // ============================================================

  float pwm_float = control->pwm_gain * Tr;

  pwm_float = clampFloat(pwm_float,
                         -control->pwm_max,
                          control->pwm_max);

  int pwm_signed = (int)roundf(pwm_float);

  return control->motor_sign * pwm_signed;
}