#include "ops9_app.h"
#include "ops9_config.h"
#include "planar_odometry.h"
#include "attitude_filter.h"
#include "gyro_compensation.h"
#include "bsp_board.h"

#include <stdio.h>

/* The existing IMU profile runs at 110 Hz. */
#define SAMPLE_PERIOD_TICKS   10U
#define STREAM_PERIOD_TICKS   40U
#define MAX_INTEGRATION_TICKS 30U
#define IMU_SETTLING_TICKS    1000U

static const PlanarOdometryConfig odometry_config = {
  .wheel = {
    {OPS9_X_MM_PER_COUNT, OPS9_X_DIRECTION_DEG, OPS9_X_ROTATION_MM_PER_RAD},
    {OPS9_Y_MM_PER_COUNT, OPS9_Y_DIRECTION_DEG, OPS9_Y_ROTATION_MM_PER_RAD}
  },
  .initial_heading_deg = OPS9_INITIAL_HEADING_DEG
};

/* Set from the stationary temperature calibration of this actual IMU. */
static const GyroCompensationConfig compensation_config = {
  .temperature_slope = {0.0f, 0.0f, 0.0f},
  .temperature_enabled = false,
  .temperature_min_c = 0.0f,
  .temperature_max_c = 0.0f,
  .vibration_frequency_hz = 0.0f,
  .vibration_sample_period_s = 0.010f,
  .vibration_min_amplitude = 0.0f
};

typedef enum
{
  ATTITUDE_INITIALIZING,
  ATTITUDE_RUNNING,
  ATTITUDE_INIT_ERROR,
  ATTITUDE_READ_ERROR,
  ATTITUDE_SAMPLE_GAP,
  ATTITUDE_CALIBRATING,
  ATTITUDE_SETTLING
} AttitudeStatus;

typedef enum
{
  POSE_WAITING,
  POSE_TRACKING,
  POSE_INTERVAL_LOST,
  POSE_RESET_REQUIRED,
  POSE_CONFIG_ERROR
} PoseStatus;

typedef struct
{
  double x_mm;
  double y_mm;
  float heading;
  PlanarOdometryStep step;
  int16_t delta[2];
  uint32_t lost_intervals;
  bool quality_valid;
  PoseStatus status;
} PoseFrame;

typedef struct
{
  AttitudeAngles angles;
  PoseFrame pose;
  AttitudeAngles raw_angles;
  float raw_rate[3];
  float corrected_rate[3];
  float temperature_c;
  uint32_t calibration_samples;
  AttitudeStatus status;
  bool stationary;
  bool temperature_active;
  bool temperature_valid;
  uint8_t vibration_mask;
  float residual_rate[3];
  bool encoders_valid;
  uint32_t stationary_samples;
  uint32_t calibration_rejections;
} AttitudeFrame;

typedef struct
{
  uint16_t angle[2];
  bool valid[2];
} EncoderHistory;

static AttitudeFrame latest_frame;
static bool zero_requested;
volatile ICM42688_Result attitudeImuResult;
volatile ICM42688_Diagnostics attitudeImuDiagnostics;
/* Watch the measured noise variance and bias in Keil. */
static GyroCompensation compensation;

static void Publish(const AttitudeFrame *frame)
{
  int32_t lock = osKernelLock();
  latest_frame = *frame;
  osKernelRestoreLock(lock);
}

static void WaitForNextSample(uint32_t tick)
{
  if (osDelayUntil(tick + SAMPLE_PERIOD_TICKS) != osOK)
    osDelay(1U);
}

static bool ReadGyro(float gyro_dps[3])
{
  ICM42688_Sample sample;
  uint32_t axis;

  attitudeImuResult = ICM42688_Read(&bsp_imu, &sample);
  if (attitudeImuResult != ICM42688_OK)
    return false;
  for (axis = 0U; axis < 3U; ++axis)
    gyro_dps[axis] = 0.001f * (float)ICM42688_GyroMilliDps(sample.gyro_raw[axis]);
  return true;
}

static bool ReadEncoderDeltas(EncoderHistory *history, int16_t delta[2], bool *samples_valid)
{
  uint32_t axis;
  bool valid = true;
  *samples_valid = true;

  for (axis = 0U; axis < 2U; ++axis)
  {
    AS5045_Sample sample;
    bool acquired = BSP_Board_EncoderRead((BSP_EncoderAxis)axis, &sample);
    delta[axis] = 0;
    if (!acquired || !sample.valid)
    {
      history->valid[axis] = false;
      *samples_valid = false;
      valid = false;
      continue;
    }
    if (history->valid[axis])
    {
      if (!AS5045_AngleDelta(history->angle[axis], sample.angle, &delta[axis]))
        valid = false;
    }
    else
      valid = false;
    history->angle[axis] = sample.angle;
    history->valid[axis] = true;
  }
  return valid;
}

static void UpdatePose(PlanarOdometry *odometry, PoseFrame *pose,
                       const int16_t delta[2], float yaw, bool samples_valid,
                       bool deltas_valid, bool *reset_required)
{
  int32_t lock;
  bool reset = false;

  if (!odometry->configured)
  {
    pose->status = POSE_CONFIG_ERROR;
    return;
  }

  if (samples_valid)
  {
    lock = osKernelLock();
    reset = zero_requested;
    zero_requested = false;
    osKernelRestoreLock(lock);
  }

  if (reset || (!odometry->referenced && !*reset_required && samples_valid))
  {
    PlanarOdometry_Reset(odometry, yaw);
    *reset_required = false;
    *pose = (PoseFrame){0};
    pose->status = POSE_TRACKING;
  }
  else if (*reset_required)
  {
    pose->status = POSE_RESET_REQUIRED;
  }
  else if (odometry->referenced)
  {
    pose->delta[0] = deltas_valid ? delta[0] : 0;
    pose->delta[1] = deltas_valid ? delta[1] : 0;
    pose->status = PlanarOdometry_Update(odometry, delta, yaw, deltas_valid, &pose->step) ?
                   POSE_TRACKING : POSE_INTERVAL_LOST;
  }
  else
    pose->status = POSE_WAITING;

  pose->x_mm = odometry->x_mm;
  pose->y_mm = odometry->y_mm;
  if (odometry->referenced && !*reset_required)
    pose->heading = PlanarOdometry_Heading(odometry, yaw);
  pose->lost_intervals = odometry->lost_intervals;
  pose->quality_valid = odometry->referenced && !*reset_required &&
                        odometry->lost_intervals == 0U && pose->status == POSE_TRACKING;
}

static void InvalidatePose(PlanarOdometry *odometry, PoseFrame *pose)
{
  pose->step = (PlanarOdometryStep){0};
  pose->delta[0] = pose->delta[1] = 0;
  if (odometry->referenced)
  {
    if (odometry->lost_intervals < UINT32_MAX)
      ++odometry->lost_intervals;
    pose->lost_intervals = odometry->lost_intervals;
    pose->status = POSE_RESET_REQUIRED;
    pose->quality_valid = false;
  }
}

void OPS9_App_SampleTask(bool position_mode)
{
  PlanarOdometry odometry;
  PoseFrame saved_pose = {0};
  bool reset_required = false;

  PlanarOdometry_Init(&odometry, &odometry_config);
  for (;;)
  {
    ICM42688_Diagnostics diagnostics;
    AttitudeFilter attitude, raw_attitude;
    AttitudeFrame frame = {0};
    EncoderHistory encoders = {0};
    uint32_t previous_tick;
    uint32_t settling_start_tick;
    uint32_t last_temperature_tick;

    Attitude_Init(&attitude);
    Attitude_Init(&raw_attitude);
    frame.pose = saved_pose;
    if (!odometry.configured)
      frame.pose.status = POSE_CONFIG_ERROR;
    GyroCompensation_Init(&compensation, &compensation_config);
    Publish(&frame);
    attitudeImuResult = ICM42688_Init(&bsp_imu, &diagnostics);
    attitudeImuDiagnostics = diagnostics;
    if (attitudeImuResult != ICM42688_OK)
    {
      frame.status = ATTITUDE_INIT_ERROR;
      Publish(&frame);
      osDelay(1000U);
      continue;
    }

    previous_tick = osKernelGetTickCount();
    settling_start_tick = previous_tick;
    last_temperature_tick = previous_tick - 100U;
    while (ReadGyro(frame.raw_rate))
    {
      uint32_t tick = osKernelGetTickCount();
      uint32_t elapsed = tick - previous_tick;
      previous_tick = tick;
      if ((tick - last_temperature_tick) >= 100U)
      {
        frame.temperature_valid =
            ICM42688_ReadTemperature(&bsp_imu, &frame.temperature_c) == ICM42688_OK &&
            frame.temperature_c >= -40.0f && frame.temperature_c <= 85.0f;
        last_temperature_tick = tick;
      }

      if ((tick - settling_start_tick) < IMU_SETTLING_TICKS)
      {
        /* Observe the startup transient without polluting the bias or noise estimate. */
        frame.status = ATTITUDE_SETTLING;
      }
      else if (!compensation.calibrated)
      {
        int16_t delta[2];
        bool samples_valid;
        bool encoder_valid = ReadEncoderDeltas(&encoders, delta, &samples_valid);
        frame.status = ATTITUDE_CALIBRATING;
        frame.encoders_valid = encoder_valid;
        if (elapsed > MAX_INTEGRATION_TICKS ||
            (encoder_valid && (delta[0] < -1 || delta[0] > 1 ||
                               delta[1] < -1 || delta[1] > 1)))
          GyroCompensation_ResetCalibration(&compensation);
        else
          GyroCompensation_Calibrate(&compensation, frame.raw_rate,
                                     frame.temperature_c, frame.temperature_valid);
        frame.calibration_samples = compensation.calibration_samples;
        frame.calibration_rejections = compensation.calibration_rejections;
      }
      else if ((elapsed == 0U) || (elapsed > MAX_INTEGRATION_TICKS))
      {
        frame.status = ATTITUDE_SAMPLE_GAP;
        frame.stationary = false;
        frame.encoders_valid = false;
        frame.stationary_samples = 0U;
        frame.vibration_mask = 0U;
        encoders = (EncoderHistory){0};
        GyroCompensation_ResetStationary(&compensation);
        compensation.vibration_count = 0U;
        compensation.vibration_head = 0U;
        if (position_mode && !reset_required)
        {
          /* An unintegrated angular interval invalidates the heading reference. */
          InvalidatePose(&odometry, &frame.pose);
          reset_required = odometry.referenced;
        }
      }
      else
      {
        GyroCompensationOutput corrected;
        int16_t delta[2];
        bool samples_valid;
        bool encoder_valid = ReadEncoderDeltas(&encoders, delta, &samples_valid);
        float dt = 0.001f * (float)elapsed;
        uint32_t axis;

        GyroCompensation_Update(&compensation, frame.raw_rate, frame.temperature_c,
                               frame.temperature_valid, delta, encoder_valid, dt, &corrected);
        for (axis = 0U; axis < 3U; ++axis)
        {
          frame.corrected_rate[axis] = corrected.corrected[axis];
          frame.residual_rate[axis] = corrected.residual[axis];
        }
        Attitude_Update(&attitude, corrected.corrected, dt);
        Attitude_Update(&raw_attitude, frame.raw_rate, dt);
        frame.angles = Attitude_GetAngles(&attitude);
        frame.raw_angles = Attitude_GetAngles(&raw_attitude);
        if (position_mode)
          UpdatePose(&odometry, &frame.pose, delta, OPS9_YAW_SIGN * frame.angles.yaw,
                     samples_valid, encoder_valid, &reset_required);
        frame.stationary = corrected.stationary;
        frame.encoders_valid = encoder_valid;
        frame.stationary_samples = compensation.stationary_samples;
        frame.temperature_active = corrected.temperature_active;
        frame.vibration_mask = corrected.vibration_mask;
        frame.status = ATTITUDE_RUNNING;
      }
      Publish(&frame);
      WaitForNextSample(tick);
    }
    if (position_mode && odometry.referenced)
    {
      if (!reset_required)
        InvalidatePose(&odometry, &frame.pose);
      reset_required = true;
      saved_pose = frame.pose;
    }
    frame.status = ATTITUDE_READ_ERROR;
    frame.stationary = false;
    frame.encoders_valid = false;
    frame.stationary_samples = 0U;
    frame.vibration_mask = 0U;
    Publish(&frame);
    osDelay(1000U);
  }
}

void OPS9_App_StreamTask(bool position_mode)
{
  static char line[280];
  uint8_t discarded_rx[16];

  for (;;)
  {
    uint32_t tick = osKernelGetTickCount();
    AttitudeFrame frame;
    int32_t lock;
    int length;

    uint16_t received = BSP_UART_Read(&bsp_debug_uart, discarded_rx, sizeof(discarded_rx));
    bool reset = false;
    uint16_t index;
    for (index = 0U; index < received; ++index)
      if (discarded_rx[index] == 'z' || discarded_rx[index] == 'Z')
        reset = true;
    lock = osKernelLock();
    if (position_mode && reset)
      zero_requested = true;
    frame = latest_frame;
    osKernelRestoreLock(lock);

    if (position_mode)
    {
      /* X and Y are the first two channels for the VOFA XY trajectory. */
      length = snprintf(line, sizeof(line),
          "pose:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d,%u,%u,%u,%lu,%u,%u\n",
          frame.pose.x_mm, frame.pose.y_mm, (double)frame.pose.heading,
          (double)frame.angles.pitch, (double)frame.angles.roll,
          (double)frame.pose.step.dx_body_mm, (double)frame.pose.step.dy_body_mm,
          (int)frame.pose.delta[0], (int)frame.pose.delta[1],
          (unsigned int)frame.status, (unsigned int)frame.calibration_samples,
          (unsigned int)frame.pose.status, (unsigned long)frame.pose.lost_intervals,
          (unsigned int)frame.pose.quality_valid, (unsigned int)frame.stationary);
    }
    else
    {
      /* First three fields remain the VOFA Cube's Yaw/Pitch/Roll mapping. */
      length = snprintf(line, sizeof(line),
        "attitude:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%u,%u,%u,%u,%u,%.3f,%.3f,%.3f,%u,%u,%lu\n",
        (double)frame.angles.yaw, (double)frame.angles.pitch, (double)frame.angles.roll,
        (double)frame.raw_angles.yaw, (double)frame.raw_angles.pitch, (double)frame.raw_angles.roll,
        (double)frame.raw_rate[0], (double)frame.raw_rate[1], (double)frame.raw_rate[2],
        (double)frame.corrected_rate[0], (double)frame.corrected_rate[1], (double)frame.corrected_rate[2],
        (double)(frame.temperature_valid ? frame.temperature_c : -273.15f),
        (unsigned int)frame.status, (unsigned int)frame.calibration_samples,
        (unsigned int)frame.stationary, (unsigned int)frame.temperature_active,
        (unsigned int)frame.vibration_mask,
        (double)frame.residual_rate[0], (double)frame.residual_rate[1],
        (double)frame.residual_rate[2], (unsigned int)frame.encoders_valid,
        (unsigned int)frame.stationary_samples, (unsigned long)frame.calibration_rejections);
    }
    if ((length > 0) && (length < (int)sizeof(line)))
      BSP_UART_Write(&bsp_debug_uart, (const uint8_t *)line, (uint16_t)length, 30U);
    if (osDelayUntil(tick + STREAM_PERIOD_TICKS) != osOK)
      osDelay(1U);
  }
}
