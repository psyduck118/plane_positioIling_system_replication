#ifndef PLANAR_ODOMETRY_H
#define PLANAR_ODOMETRY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  /* Signed scale and positive measurement direction in the body XY plane. */
  float mm_per_count;
  float direction_deg;
  /* Signed wheel travel in mm per radian of positive rotation about the origin. */
  float rotation_mm_per_rad;
} OdometryWheel;

typedef struct
{
  OdometryWheel wheel[2];
  /* Heading assigned to the body +X axis in the navigation frame at reset. */
  float initial_heading_deg;
} PlanarOdometryConfig;

typedef struct
{
  PlanarOdometryConfig config;
  float inverse[2][2];
  double x_mm;
  double y_mm;
  float previous_yaw_deg;
  float reference_yaw_deg;
  uint32_t lost_intervals;
  bool configured;
  bool referenced;
} PlanarOdometry;

typedef struct
{
  float dx_body_mm;
  float dy_body_mm;
  float dx_world_mm;
  float dy_world_mm;
} PlanarOdometryStep;

bool PlanarOdometry_Init(PlanarOdometry *state, const PlanarOdometryConfig *config);
/* Reset location and use current IMU yaw as the reference. */
void PlanarOdometry_Reset(PlanarOdometry *state, float yaw_deg);
float PlanarOdometry_Heading(const PlanarOdometry *state, float yaw_deg);
/* Heading in [-180, 180] degrees. Both wheel deltas and heading refer to the
 * same preceding sample interval. Invalid intervals are counted and skipped. */
bool PlanarOdometry_Update(PlanarOdometry *state, const int16_t delta[2],
                          float yaw_deg, bool interval_valid, PlanarOdometryStep *step);

#endif
