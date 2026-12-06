#include "encoder_calibration.h"
#include "bsp_board.h"

#include <stdio.h>

/* FreeRTOS uses a 1 kHz tick on OPS-9 V1. */
#define SAMPLE_PERIOD_TICKS 5U
#define STREAM_PERIOD_TICKS 20U

typedef struct
{
  int64_t count;
  uint32_t faults;
  uint16_t previous_angle;
  bool has_previous;
} AxisCounter;

typedef struct
{
  int64_t count[BSP_ENCODER_COUNT];
  uint32_t faults[BSP_ENCODER_COUNT];
  bool valid[BSP_ENCODER_COUNT];
} CalibrationFrame;

/* Only the two tasks below access shared state, under the scheduler lock. */
static CalibrationFrame latest_frame;
static bool zero_requested;

static bool UpdateAxis(AxisCounter *axis, const AS5045_Sample *sample,
                       bool frame_valid, bool sample_gap)
{
  int16_t delta;

  if (!frame_valid)
  {
    ++axis->faults;
    axis->has_previous = false;
    return false;
  }

  if (sample_gap)
  {
    ++axis->faults;
    axis->has_previous = false;
  }
  if (!axis->has_previous)
  {
    axis->previous_angle = sample->angle;
    axis->has_previous = true;
    return !sample_gap;
  }

  bool delta_valid = AS5045_AngleDelta(axis->previous_angle, sample->angle, &delta);
  axis->previous_angle = sample->angle;
  if (!delta_valid)
  {
    ++axis->faults;
    return false;
  }
  axis->count += delta;
  return true;
}

void EncoderCalibration_SampleTask(void)
{
  AxisCounter axes[BSP_ENCODER_COUNT] = {0};
  CalibrationFrame frame;
  uint32_t previous_tick;
  uint32_t channel;

  osDelay(500U); /* Allow the encoders to finish power-on compensation. */
  previous_tick = osKernelGetTickCount();
  for (;;)
  {
    uint32_t tick = osKernelGetTickCount();
    bool sample_gap = (tick - previous_tick) > 2U * SAMPLE_PERIOD_TICKS;
    int32_t lock = osKernelLock();
    bool zero = zero_requested;
    zero_requested = false;
    osKernelRestoreLock(lock);
    previous_tick = tick;

    for (channel = 0U; channel < BSP_ENCODER_COUNT; ++channel)
    {
      AS5045_Sample sample;
      bool acquired = BSP_Board_EncoderRead((BSP_EncoderAxis)channel, &sample);

      if (zero)
        axes[channel] = (AxisCounter){0};
      frame.valid[channel] = UpdateAxis(&axes[channel], &sample,
                                        acquired && sample.valid, sample_gap && !zero);
      frame.count[channel] = axes[channel].count;
      frame.faults[channel] = axes[channel].faults;
    }

    lock = osKernelLock();
    latest_frame = frame;
    osKernelRestoreLock(lock);
    if (osDelayUntil(tick + SAMPLE_PERIOD_TICKS) != osOK)
      osDelay(1U);
  }
}

void EncoderCalibration_StreamTask(void)
{
  uint8_t commands[32];
  char line[96];

  for (;;)
  {
    uint32_t tick = osKernelGetTickCount();
    uint16_t count = BSP_UART_Read(&bsp_debug_uart, commands, sizeof(commands));
    bool zero = false;
    uint16_t i;
    int32_t lock;
    CalibrationFrame frame;
    int length;

    for (i = 0U; i < count; ++i)
    {
      if ((commands[i] == 'z') || (commands[i] == 'Z'))
        zero = true;
    }

    lock = osKernelLock();
    if (zero)
      zero_requested = true;
    frame = latest_frame;
    osKernelRestoreLock(lock);

    /* VOFA+ FireWater expects one comma-separated text frame per newline. */
    length = snprintf(line, sizeof(line), "encoder:%lld,%lld,%lu,%lu,%u,%u\n",
                      (long long)frame.count[BSP_ENCODER_X],
                      (long long)frame.count[BSP_ENCODER_Y],
                      (unsigned long)frame.faults[BSP_ENCODER_X],
                      (unsigned long)frame.faults[BSP_ENCODER_Y],
                      (unsigned int)frame.valid[BSP_ENCODER_X],
                      (unsigned int)frame.valid[BSP_ENCODER_Y]);
    if ((length > 0) && (length < (int)sizeof(line)))
      BSP_UART_Write(&bsp_debug_uart, (const uint8_t *)line, (uint16_t)length, 20U);
    if (osDelayUntil(tick + STREAM_PERIOD_TICKS) != osOK)
      osDelay(1U);
  }
}
