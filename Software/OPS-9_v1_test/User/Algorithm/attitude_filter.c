#include "attitude_filter.h"

#include <math.h>

#define RAD_PER_DEG 0.01745329252f
#define DEG_PER_RAD 57.29577951f
void Attitude_Init(AttitudeFilter *filter)
{
  *filter = (AttitudeFilter){1.0f, 0.0f, 0.0f, 0.0f};
}

void Attitude_Update(AttitudeFilter *filter, const float gyro_dps[3], float dt_seconds)
{
  float gx = gyro_dps[0] * RAD_PER_DEG;
  float gy = gyro_dps[1] * RAD_PER_DEG;
  float gz = gyro_dps[2] * RAD_PER_DEG;
  float w = filter->w;
  float x = filter->x;
  float y = filter->y;
  float z = filter->z;
  float half_dt = 0.5f * dt_seconds;
  float dw = -x * gx - y * gy - z * gz;
  float dx =  w * gx + y * gz - z * gy;
  float dy =  w * gy + z * gx - x * gz;
  float dz =  w * gz + x * gy - y * gx;
  float mw = w + dw * half_dt * 0.5f;
  float mx = x + dx * half_dt * 0.5f;
  float my = y + dy * half_dt * 0.5f;
  float mz = z + dz * half_dt * 0.5f;
  float inv_norm;

  /* Second-order Runge-Kutta (midpoint), evaluating the derivative at q(t+dt/2). */
  filter->w = w + (-mx * gx - my * gy - mz * gz) * half_dt;
  filter->x = x + ( mw * gx + my * gz - mz * gy) * half_dt;
  filter->y = y + ( mw * gy + mz * gx - mx * gz) * half_dt;
  filter->z = z + ( mw * gz + mx * gy - my * gx) * half_dt;

  inv_norm = 1.0f / sqrtf(filter->w * filter->w + filter->x * filter->x +
                          filter->y * filter->y + filter->z * filter->z);
  filter->w *= inv_norm;
  filter->x *= inv_norm;
  filter->y *= inv_norm;
  filter->z *= inv_norm;
}

AttitudeAngles Attitude_GetAngles(const AttitudeFilter *filter)
{
  float w = filter->w;
  float x = filter->x;
  float y = filter->y;
  float z = filter->z;
  float sin_pitch = 2.0f * (w * y - z * x);
  AttitudeAngles angles;

  angles.yaw = DEG_PER_RAD * atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
  angles.pitch = DEG_PER_RAD * asinf(fmaxf(-1.0f, fminf(1.0f, sin_pitch)));
  angles.roll = DEG_PER_RAD * atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
  return angles;
}
