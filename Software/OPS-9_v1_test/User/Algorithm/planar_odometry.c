#include "planar_odometry.h"
#include <math.h>

#define DEG_TO_RAD 0.0174532925199433f
#define MIN_DETERMINANT 0.1f

static float WrapDegrees(float angle)
{
  float wrapped = fmodf(angle, 360.0f);
  if (wrapped >= 180.0f)
    wrapped -= 360.0f;
  else if (wrapped < -180.0f)
    wrapped += 360.0f;
  return wrapped;
}

bool PlanarOdometry_Init(PlanarOdometry *state, const PlanarOdometryConfig *config)
{
  float c0, s0, c1, s1, determinant;
  uint32_t i;

  *state = (PlanarOdometry){0};
  if (!config || !isfinite(config->initial_heading_deg))
    return false;
  for (i = 0U; i < 2U; ++i)
  {
    if (!isfinite(config->wheel[i].mm_per_count) ||
        config->wheel[i].mm_per_count == 0.0f ||
        !isfinite(config->wheel[i].direction_deg) ||
        !isfinite(config->wheel[i].rotation_mm_per_rad))
      return false;
  }
  c0 = cosf(config->wheel[0].direction_deg * DEG_TO_RAD);
  s0 = sinf(config->wheel[0].direction_deg * DEG_TO_RAD);
  c1 = cosf(config->wheel[1].direction_deg * DEG_TO_RAD);
  s1 = sinf(config->wheel[1].direction_deg * DEG_TO_RAD);
  determinant = c0 * s1 - s0 * c1;
  if (fabsf(determinant) < MIN_DETERMINANT)
    return false;

  /* Invert the two wheel-direction projections to recover body displacement. */
  state->inverse[0][0] = s1 / determinant;
  state->inverse[0][1] = -s0 / determinant;
  state->inverse[1][0] = -c1 / determinant;
  state->inverse[1][1] = c0 / determinant;
  state->config = *config;
  state->configured = true;
  return true;
}

void PlanarOdometry_Reset(PlanarOdometry *state, float yaw_deg)
{
  state->x_mm = 0.0;
  state->y_mm = 0.0;
  state->lost_intervals = 0U;
  state->reference_yaw_deg = yaw_deg;
  state->previous_yaw_deg = yaw_deg;
  state->referenced = state->configured && isfinite(yaw_deg);
}

float PlanarOdometry_Heading(const PlanarOdometry *state, float yaw_deg)
{
  return WrapDegrees(yaw_deg - state->reference_yaw_deg + state->config.initial_heading_deg);
}

bool PlanarOdometry_Update(PlanarOdometry *state, const int16_t delta[2],
                          float yaw_deg, bool interval_valid, PlanarOdometryStep *step)
{
  float delta_yaw, heading_mid, ds[2], c, s;
  uint32_t i;

  *step = (PlanarOdometryStep){0};
  if (!state->referenced)
    return false;
  if (!isfinite(yaw_deg))
  {
    state->referenced = false;
    ++state->lost_intervals;
    return false;
  }

  /* Midpoint heading must cross the +/-180 degree boundary by the short arc. */
  delta_yaw = WrapDegrees(yaw_deg - state->previous_yaw_deg);
  heading_mid = (PlanarOdometry_Heading(state, state->previous_yaw_deg) +
                 0.5f * delta_yaw) * DEG_TO_RAD;
  state->previous_yaw_deg = yaw_deg;

  if (!interval_valid || !delta ||
      delta[0] <= -2048 || delta[0] >= 2048 ||
      delta[1] <= -2048 || delta[1] >= 2048)
  {
    ++state->lost_intervals;
    return false;
  }

  for (i = 0U; i < 2U; ++i)
  {
    const OdometryWheel *wheel = &state->config.wheel[i];
    ds[i] = wheel->mm_per_count * (float)delta[i] -
            wheel->rotation_mm_per_rad * delta_yaw * DEG_TO_RAD;
  }
  step->dx_body_mm = state->inverse[0][0] * ds[0] + state->inverse[0][1] * ds[1];
  step->dy_body_mm = state->inverse[1][0] * ds[0] + state->inverse[1][1] * ds[1];
  c = cosf(heading_mid);
  s = sinf(heading_mid);
  step->dx_world_mm = c * step->dx_body_mm - s * step->dy_body_mm;
  step->dy_world_mm = s * step->dx_body_mm + c * step->dy_body_mm;
  state->x_mm += step->dx_world_mm;
  state->y_mm += step->dy_world_mm;
  return true;
}
