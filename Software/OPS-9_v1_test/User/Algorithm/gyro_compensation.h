#ifndef GYRO_COMPENSATION_H
#define GYRO_COMPENSATION_H

#include <stdbool.h>
#include <stdint.h>

#define GYRO_AXIS_COUNT 3U
#define GYRO_INNOVATION_WINDOW 10U
#define GYRO_CALIBRATION_SAMPLES 300U
#define GYRO_CALIBRATION_MAX_STD_DPS 0.15f
#define GYRO_CALIBRATION_MAX_RANGE_DPS 1.0f
#define GYRO_STATIONARY_SAMPLES 20U
#define GYRO_VIBRATION_SAMPLES 20U
#define GYRO_VIBRATION_TERMS 7U

typedef struct
{
  float estimate;
  float covariance;
  float measurement_variance;
  float process_variance;
  float innovations[GYRO_INNOVATION_WINDOW];
  uint8_t head;
  uint8_t count;
} GyroKalmanAxis;

typedef struct
{
  /* Fit independent slopes in (degrees/s)/C from stationary temperature data.
   * Constant/intercept is absorbed by the startup bias at reference_temperature. */
  float temperature_slope[GYRO_AXIS_COUNT];
  bool temperature_enabled;
  float temperature_min_c;
  float temperature_max_c;
  /* Enable only after measuring a repeatable vibration frequency and amplitude.
   * The third harmonic pair is at 1.5 times vibration_frequency_hz. */
  float vibration_frequency_hz;
  float vibration_sample_period_s;
  float vibration_min_amplitude;
} GyroCompensationConfig;

typedef struct
{
  GyroKalmanAxis axis[GYRO_AXIS_COUNT];
  GyroCompensationConfig config;
  float mean[GYRO_AXIS_COUNT];
  float m2[GYRO_AXIS_COUNT];
  float calibration_min[GYRO_AXIS_COUNT];
  float calibration_max[GYRO_AXIS_COUNT];
  float bias[GYRO_AXIS_COUNT];
  float secondary_bias[GYRO_AXIS_COUNT];
  float reference_temperature;
  uint32_t temperature_samples;
  uint32_t calibration_samples;
  uint32_t calibration_rejections;
  uint32_t stationary_samples;
  uint32_t encoder_motion[2];
  uint8_t encoder_history[2][GYRO_STATIONARY_SAMPLES];
  float residual_history[GYRO_AXIS_COUNT][GYRO_STATIONARY_SAMPLES];
  float residual_sum[GYRO_AXIS_COUNT];
  uint8_t encoder_head;
  bool calibrated;
  bool temperature_reference_valid;
  float vibration_projection[GYRO_VIBRATION_TERMS][GYRO_VIBRATION_SAMPLES];
  float vibration_rates[GYRO_AXIS_COUNT][GYRO_VIBRATION_SAMPLES];
  uint8_t vibration_head;
  uint8_t vibration_count;
  bool vibration_ready;
} GyroCompensation;

typedef struct
{
  float filtered[GYRO_AXIS_COUNT];
  float residual[GYRO_AXIS_COUNT]; /* After zero-bias compensation, before deadband. */
  float corrected[GYRO_AXIS_COUNT];
  bool stationary;
  bool temperature_active;
  uint8_t vibration_mask;
} GyroCompensationOutput;

void GyroCompensation_Init(GyroCompensation *state, const GyroCompensationConfig *config);
/* Collect while the unit is held still. Large constant bias is accepted. */
bool GyroCompensation_Calibrate(GyroCompensation *state, const float rate[3],
                               float temperature_c, bool temperature_valid);
/* Discard an incomplete or unstable startup window. */
void GyroCompensation_ResetCalibration(GyroCompensation *state);
/* encoder_delta contains the two signed per-sample displacement counts.
 * Invalid or unavailable encoder evidence prevents runtime zero-bias learning. */
void GyroCompensation_Update(GyroCompensation *state, const float rate[3],
                            float temperature_c, bool temperature_valid,
                            const int16_t encoder_delta[2], bool encoders_valid,
                            float dt_seconds, GyroCompensationOutput *output);
void GyroCompensation_ResetStationary(GyroCompensation *state);

#endif
