#ifndef ATTITUDE_FILTER_H
#define ATTITUDE_FILTER_H

/* Unit quaternion representing the rotation from sensor axes to world axes. */
typedef struct
{
  float w;
  float x;
  float y;
  float z;
} AttitudeFilter;

typedef struct
{
  float yaw;
  float pitch;
  float roll;
} AttitudeAngles;

/* Use the startup orientation as zero. */
void Attitude_Init(AttitudeFilter *filter);

/* Integrate body-axis angular rates in degrees/s. */
void Attitude_Update(AttitudeFilter *filter, const float gyro_dps[3], float dt_seconds);

/* Z-Y-X Euler angles in degrees. */
AttitudeAngles Attitude_GetAngles(const AttitudeFilter *filter);

#endif
