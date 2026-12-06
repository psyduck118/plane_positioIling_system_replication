#include "gyro_compensation.h"

#include <math.h>
#include <string.h>

/* Tunable initial parameters for the ICM42688, in degrees/s. */
#define MIN_MEASUREMENT_VARIANCE 0.00002f
#define MIN_PROCESS_RATIO         0.05f
#define MAX_PROCESS_VARIANCE     2500.0f
#define RATE_DEADBAND             0.15f
#define STATIONARY_RATE           0.04f
#define SECONDARY_BIAS_RATE       0.02f /* 0.0001 dps per 5 ms, as in the paper. */
#define TWO_PI                    6.28318530718f

/* Solve the least-squares projection (A^T A)^-1 A^T once at initialization. */
static bool InitVibrationProjection(GyroCompensation *state)
{
  float basis[GYRO_VIBRATION_SAMPLES][GYRO_VIBRATION_TERMS];
  float matrix[GYRO_VIBRATION_TERMS][GYRO_VIBRATION_TERMS * 2U] = {{0}};
  float frequency = state->config.vibration_frequency_hz;
  float dt = state->config.vibration_sample_period_s;
  uint32_t i, j, k;

  if (frequency <= 0.0f || dt <= 0.0f || 1.5f * frequency * dt >= 0.5f ||
      frequency * dt * GYRO_VIBRATION_SAMPLES < 2.0f ||
      state->config.vibration_min_amplitude <= 0.0f)
    return false;

  for (i = 0U; i < GYRO_VIBRATION_SAMPLES; ++i)
  {
    float phase = TWO_PI * frequency * dt * (float)i;
    basis[i][0] = 1.0f;
    for (j = 0U; j < 3U; ++j)
    {
      float harmonic = phase * (0.5f + 0.5f * (float)j);
      basis[i][1U + 2U * j] = sinf(harmonic);
      basis[i][2U + 2U * j] = cosf(harmonic);
    }
  }
  for (i = 0U; i < GYRO_VIBRATION_TERMS; ++i)
  {
    for (j = 0U; j < GYRO_VIBRATION_TERMS; ++j)
      for (k = 0U; k < GYRO_VIBRATION_SAMPLES; ++k)
        matrix[i][j] += basis[k][i] * basis[k][j];
    matrix[i][GYRO_VIBRATION_TERMS + i] = 1.0f;
  }
  for (i = 0U; i < GYRO_VIBRATION_TERMS; ++i)
  {
    uint32_t pivot = i;
    float scale, factor;
    for (j = i + 1U; j < GYRO_VIBRATION_TERMS; ++j)
      if (fabsf(matrix[j][i]) > fabsf(matrix[pivot][i]))
        pivot = j;
    if (fabsf(matrix[pivot][i]) < 0.0001f)
      return false;
    for (j = 0U; j < GYRO_VIBRATION_TERMS * 2U; ++j)
    {
      float value = matrix[i][j];
      matrix[i][j] = matrix[pivot][j];
      matrix[pivot][j] = value;
    }
    scale = matrix[i][i];
    for (j = 0U; j < GYRO_VIBRATION_TERMS * 2U; ++j)
      matrix[i][j] /= scale;
    for (k = 0U; k < GYRO_VIBRATION_TERMS; ++k)
    {
      if (k == i)
        continue;
      factor = matrix[k][i];
      for (j = 0U; j < GYRO_VIBRATION_TERMS * 2U; ++j)
        matrix[k][j] -= factor * matrix[i][j];
    }
  }
  for (i = 0U; i < GYRO_VIBRATION_TERMS; ++i)
    for (j = 0U; j < GYRO_VIBRATION_SAMPLES; ++j)
      for (k = 0U; k < GYRO_VIBRATION_TERMS; ++k)
        state->vibration_projection[i][j] += matrix[i][GYRO_VIBRATION_TERMS + k] * basis[j][k];
  return true;
}

void GyroCompensation_Init(GyroCompensation *state, const GyroCompensationConfig *config)
{
  memset(state, 0, sizeof(*state));
  if (config)
    state->config = *config;
  state->vibration_ready = InitVibrationProjection(state);
}

void GyroCompensation_ResetCalibration(GyroCompensation *state)
{
  if (state->calibrated || state->calibration_samples == 0U)
    return;

  ++state->calibration_rejections;
  state->calibration_samples = 0U;
  state->temperature_samples = 0U;
  state->reference_temperature = 0.0f;
  memset(state->mean, 0, sizeof(state->mean));
  memset(state->m2, 0, sizeof(state->m2));
}

bool GyroCompensation_Calibrate(GyroCompensation *state, const float rate[3],
                               float temperature_c, bool temperature_valid)
{
  uint32_t i;

  if (state->calibrated)
    return true;
  ++state->calibration_samples;
  for (i = 0U; i < GYRO_AXIS_COUNT; ++i)
  {
    /* Welford mean and variance avoid subtracting large, nearly equal squares. */
    float delta = rate[i] - state->mean[i];
    state->mean[i] += delta / (float)state->calibration_samples;
    state->m2[i] += delta * (rate[i] - state->mean[i]);
    if (state->calibration_samples == 1U)
    {
      state->calibration_min[i] = rate[i];
      state->calibration_max[i] = rate[i];
    }
    else
    {
      state->calibration_min[i] = fminf(state->calibration_min[i], rate[i]);
      state->calibration_max[i] = fmaxf(state->calibration_max[i], rate[i]);
    }
    /* Check stability relative to the observed offset, even when the offset is large. */
    if (state->calibration_max[i] - state->calibration_min[i] > GYRO_CALIBRATION_MAX_RANGE_DPS)
    {
      GyroCompensation_ResetCalibration(state);
      return false;
    }
  }
  if (temperature_valid)
  {
    ++state->temperature_samples;
    state->reference_temperature += (temperature_c - state->reference_temperature) /
                                    (float)state->temperature_samples;
  }
  if (state->calibration_samples < GYRO_CALIBRATION_SAMPLES)
    return false;

  /* Reject a noisy window before committing either the bias or measurement variance. */
  for (i = 0U; i < GYRO_AXIS_COUNT; ++i)
  {
    float variance = state->m2[i] / (float)(state->calibration_samples - 1U);
    if (variance > GYRO_CALIBRATION_MAX_STD_DPS * GYRO_CALIBRATION_MAX_STD_DPS)
    {
      GyroCompensation_ResetCalibration(state);
      return false;
    }
  }

  for (i = 0U; i < GYRO_AXIS_COUNT; ++i)
  {
    GyroKalmanAxis *axis = &state->axis[i];
    axis->measurement_variance = fmaxf(MIN_MEASUREMENT_VARIANCE,
        state->m2[i] / (float)(state->calibration_samples - 1U));
    axis->estimate = state->mean[i];
    axis->covariance = axis->measurement_variance;
    axis->process_variance = MIN_PROCESS_RATIO * axis->measurement_variance;
    state->bias[i] = state->mean[i];
  }
  state->temperature_reference_valid = state->temperature_samples > 0U;
  state->calibrated = true;
  return true;
}

static float KalmanUpdate(GyroKalmanAxis *axis, float measurement)
{
  float innovation = measurement - axis->estimate;
  float predicted = axis->covariance + axis->process_variance;
  float gain = predicted / (predicted + axis->measurement_variance);
  float energy = 0.0f;
  uint32_t i;

  axis->estimate += gain * innovation;
  axis->covariance = (1.0f - gain) * predicted;

  /* Paper (3.10)-(3.12): Q = K^2 times innovation mean square, window N=10.
   * Keep positive bounds for a usable scalar filter and responsive motion. */
  axis->innovations[axis->head] = innovation;
  axis->head = (uint8_t)((axis->head + 1U) % GYRO_INNOVATION_WINDOW);
  if (axis->count < GYRO_INNOVATION_WINDOW)
    ++axis->count;
  for (i = 0U; i < axis->count; ++i)
    energy += axis->innovations[i] * axis->innovations[i];
  axis->process_variance = fminf(MAX_PROCESS_VARIANCE,
      fmaxf(MIN_PROCESS_RATIO * axis->measurement_variance,
            gain * gain * energy / (float)axis->count));
  return axis->estimate;
}

void GyroCompensation_ResetStationary(GyroCompensation *state)
{
  state->stationary_samples = 0U;
  state->encoder_motion[0] = state->encoder_motion[1] = 0U;
  state->encoder_head = 0U;
  memset(state->encoder_history, 0, sizeof(state->encoder_history));
  memset(state->residual_history, 0, sizeof(state->residual_history));
  memset(state->residual_sum, 0, sizeof(state->residual_sum));
}

static uint8_t DetectVibration(GyroCompensation *state, const float rate[3], bool encoders_quiet,
                              float dt_seconds)
{
  uint32_t axis, j, k;
  uint8_t mask = 0U;
  if (!state->vibration_ready)
    return 0U;
  if (!encoders_quiet || fabsf(dt_seconds - state->config.vibration_sample_period_s) > 0.0005f)
  {
    state->vibration_count = 0U;
    state->vibration_head = 0U;
    return 0U;
  }
  for (axis = 0U; axis < GYRO_AXIS_COUNT; ++axis)
    state->vibration_rates[axis][state->vibration_head] = rate[axis];
  state->vibration_head = (uint8_t)((state->vibration_head + 1U) % GYRO_VIBRATION_SAMPLES);
  if (state->vibration_count < GYRO_VIBRATION_SAMPLES)
    ++state->vibration_count;
  if (state->vibration_count < GYRO_VIBRATION_SAMPLES)
    return 0U;

  for (axis = 0U; axis < GYRO_AXIS_COUNT; ++axis)
  {
    float coeff[GYRO_VIBRATION_TERMS] = {0};
    float energy = 0.0f;
    float main_harmonic, other_harmonics;
    for (j = 0U; j < GYRO_VIBRATION_SAMPLES; ++j)
    {
      float value = state->vibration_rates[axis][(state->vibration_head + j) % GYRO_VIBRATION_SAMPLES];
      energy += value * value;
      for (k = 0U; k < GYRO_VIBRATION_TERMS; ++k)
        coeff[k] += state->vibration_projection[k][j] * value;
    }
    main_harmonic = coeff[3] * coeff[3] + coeff[4] * coeff[4];
    other_harmonics = coeff[1] * coeff[1] + coeff[2] * coeff[2] +
                      coeff[5] * coeff[5] + coeff[6] * coeff[6];
    if (main_harmonic >= state->config.vibration_min_amplitude * state->config.vibration_min_amplitude &&
        main_harmonic > 9.0f * other_harmonics &&
        main_harmonic > 1.2f * energy / GYRO_VIBRATION_SAMPLES &&
        fabsf(coeff[0]) <= RATE_DEADBAND)
      mask |= (uint8_t)(1U << axis);
  }
  return mask;
}

void GyroCompensation_Update(GyroCompensation *state, const float rate[3],
                            float temperature_c, bool temperature_valid,
                            const int16_t encoder_delta[2], bool encoders_valid,
                            float dt_seconds, GyroCompensationOutput *output)
{
  float residual[GYRO_AXIS_COUNT];
  float raw_residual[GYRO_AXIS_COUNT];
  bool quiet = encoders_valid;
  bool encoders_quiet = encoders_valid;
  uint32_t i;

  *output = (GyroCompensationOutput){0};
  if (!state->calibrated)
    return;
  output->temperature_active = state->config.temperature_enabled &&
      state->temperature_reference_valid && temperature_valid &&
      temperature_c >= state->config.temperature_min_c &&
      temperature_c <= state->config.temperature_max_c &&
      state->reference_temperature >= state->config.temperature_min_c &&
      state->reference_temperature <= state->config.temperature_max_c;

  for (i = 0U; i < GYRO_AXIS_COUNT; ++i)
  {
    float thermal_bias = output->temperature_active ?
        state->config.temperature_slope[i] * (temperature_c - state->reference_temperature) : 0.0f;
    float base_bias = state->bias[i] + thermal_bias + state->secondary_bias[i];
    float raw_limit = fmaxf(RATE_DEADBAND, 3.0f * sqrtf(state->axis[i].measurement_variance));
    output->filtered[i] = KalmanUpdate(&state->axis[i], rate[i]);
    residual[i] = output->filtered[i] - base_bias;
    raw_residual[i] = rate[i] - base_bias;
    /* Reject actual movement immediately; judge the small static residual
     * by the window mean so individual noise samples do not restart it. */
    if (fabsf(residual[i]) > RATE_DEADBAND || fabsf(rate[i] - base_bias) > raw_limit)
      quiet = false;
    state->residual_sum[i] -= state->residual_history[i][state->encoder_head];
    state->residual_history[i][state->encoder_head] = residual[i];
    state->residual_sum[i] += residual[i];
  }

  /* Require both encoder axes to remain within one count per sample and
   * fewer than five absolute counts across the confirmation interval. */
  for (i = 0U; i < 2U; ++i)
  {
    int32_t delta = encoder_delta[i];
    uint32_t movement = (uint32_t)(delta >= 0 ? delta : -delta);
    if (movement > 1U)
    {
      quiet = false;
      encoders_quiet = false;
    }
    /* Vibration suppression also requires no observed wheel displacement. */
    if (movement != 0U)
      encoders_quiet = false;
    state->encoder_motion[i] -= state->encoder_history[i][state->encoder_head];
    state->encoder_history[i][state->encoder_head] = (uint8_t)(movement <= 1U ? movement : 0U);
    state->encoder_motion[i] += state->encoder_history[i][state->encoder_head];
    if (state->encoder_motion[i] >= 5U)
      quiet = false;
  }
  state->encoder_head = (uint8_t)((state->encoder_head + 1U) % GYRO_STATIONARY_SAMPLES);
  if (!quiet)
    GyroCompensation_ResetStationary(state);
  else
  {
    if (state->stationary_samples < GYRO_STATIONARY_SAMPLES)
      ++state->stationary_samples;
    if (state->stationary_samples == GYRO_STATIONARY_SAMPLES)
    {
      output->stationary = true;
      for (i = 0U; i < GYRO_AXIS_COUNT; ++i)
        if (fabsf(state->residual_sum[i] / (float)GYRO_STATIONARY_SAMPLES) > STATIONARY_RATE)
          output->stationary = false;

      if (output->stationary)
      {
        for (i = 0U; i < GYRO_AXIS_COUNT; ++i)
        {
          float mean = state->residual_sum[i] / (float)GYRO_STATIONARY_SAMPLES;
          float step = SECONDARY_BIAS_RATE * dt_seconds;
          float correction = fmaxf(-step, fminf(step, mean));
          state->secondary_bias[i] += correction;
          residual[i] -= correction;
        }
      }
    }
  }

  output->vibration_mask = DetectVibration(state, raw_residual, encoders_quiet, dt_seconds);
  for (i = 0U; i < GYRO_AXIS_COUNT; ++i)
  {
    if (output->vibration_mask & (1U << i))
      residual[i] *= 0.4f;
    output->residual[i] = residual[i];
    output->corrected[i] = fabsf(residual[i]) < RATE_DEADBAND ? 0.0f : residual[i];
  }
}
