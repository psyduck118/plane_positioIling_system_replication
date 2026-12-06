#include "bsp_test.h"
#include "bsp_board.h"

#include <stdarg.h>
#include <stdio.h>

/* Set to 1 to print IMU samples alongside the encoder test. */
#define IMU_TEST_ENABLED 0U
#define TEST_TX_TIMEOUT_MS 100U

volatile uint32_t imuReadCount;
volatile uint32_t imuErrorCount;
volatile uint32_t imuFlatFrameCount;
volatile uint8_t imuChipId;
volatile uint8_t imuTestEnabled = IMU_TEST_ENABLED;

volatile uint32_t encoderReadCount[BSP_ENCODER_COUNT];
volatile uint32_t encoderErrorCount[BSP_ENCODER_COUNT];
volatile uint32_t encoderParityErrorCount[BSP_ENCODER_COUNT];
volatile uint32_t encoderLastFrame[BSP_ENCODER_COUNT];
volatile uint16_t encoderLastValidAngle[BSP_ENCODER_COUNT];
volatile uint8_t encoderSampleValid[BSP_ENCODER_COUNT];

static void TestLog(const char *format, ...)
{
  char line[224];
  int length;
  va_list args;

  va_start(args, format);
  length = vsnprintf(line, sizeof(line), format, args);
  va_end(args);
  if (length <= 0)
    return;
  if (length >= (int)sizeof(line))
    length = sizeof(line) - 1U;
  BSP_UART_Write(&bsp_debug_uart, (const uint8_t *)line, (uint16_t)length, TEST_TX_TIMEOUT_MS);
}

void BSP_Test_UartTask(void)
{
  static const uint8_t message[] =
      "\r\nUSART1 ready (IRQ RX). Send characters to echo.\r\n";
  uint8_t tx_buffer[64];
  uint16_t count = 0U;

  BSP_UART_Write(&bsp_debug_uart, message, sizeof(message) - 1U, TEST_TX_TIMEOUT_MS);
  for (;;)
  {
    if (count == 0U)
      count = BSP_UART_Read(&bsp_debug_uart, tx_buffer, sizeof(tx_buffer));
    if ((count != 0U) &&
        (BSP_UART_Write(&bsp_debug_uart, tx_buffer, count, TEST_TX_TIMEOUT_MS) == HAL_OK))
      count = 0U;
    else
      osDelay(1U);
  }
}

static void LogImuSample(const ICM42688_Sample *sample, bool dedicated)
{
  int32_t accel_mg[3];
  int32_t gyro_mdps[3];
  uint32_t axis;
  bool all_zero = true;
  bool all_ones = true;

  for (axis = 0U; axis < 3U; ++axis)
  {
    accel_mg[axis] = ICM42688_AccelMilliG(sample->accel_raw[axis]);
    gyro_mdps[axis] = ICM42688_GyroMilliDps(sample->gyro_raw[axis]);
    all_zero = all_zero && (sample->accel_raw[axis] == 0) && (sample->gyro_raw[axis] == 0);
    all_ones = all_ones && (sample->accel_raw[axis] == -1) && (sample->gyro_raw[axis] == -1);
  }
  if (all_zero || all_ones)
    ++imuFlatFrameCount;

  if (dedicated)
  {
    TestLog("imu:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%lu,%lu\n",
            (double)gyro_mdps[0] / 1000.0, (double)gyro_mdps[1] / 1000.0,
            (double)gyro_mdps[2] / 1000.0, (double)accel_mg[0] / 1000.0,
            (double)accel_mg[1] / 1000.0, (double)accel_mg[2] / 1000.0,
            (unsigned long)imuReadCount, (unsigned long)imuFlatFrameCount);
  }
  else
  {
    TestLog("[IMU] n=%lu A_mg(X,Y,Z)=%ld,%ld,%ld G_mdps(X,Y,Z)=%ld,%ld,%ld\r\n",
            (unsigned long)imuReadCount,
            (long)accel_mg[0], (long)accel_mg[1], (long)accel_mg[2],
            (long)gyro_mdps[0], (long)gyro_mdps[1], (long)gyro_mdps[2]);
  }
}

void BSP_Test_ImuTask(bool dedicated)
{
  ICM42688_Diagnostics diagnostics;
  ICM42688_Result result;
  ICM42688_Sample sample;

  while (!dedicated && (imuTestEnabled == 0U))
    osDelay(1000U);
  TestLog("\r\n[IMU] SPI1 mode0 1.3125MHz, TOKMAS profile, ID[1F]=A1\r\n");
  for (;;)
  {
    result = ICM42688_Init(&bsp_imu, &diagnostics);
    imuChipId = diagnostics.chip_id;
    if (result != ICM42688_OK)
    {
      ++imuErrorCount;
      if (result == ICM42688_WRONG_ID)
      {
        TestLog("[IMU] Unsupported ID[1F]=%02X/%02X, expected A1\r\n",
                (unsigned int)diagnostics.chip_id, (unsigned int)diagnostics.repeated_id);
        if (diagnostics.alternate_id_read)
          TestLog("[IMU] ID[75]=%02X\r\n", (unsigned int)diagnostics.alternate_id);
      }
      else if (result == ICM42688_CONFIG_MISMATCH)
        TestLog("[IMU] Config mismatch reg=0x%02X read=0x%02X expected=0x%02X\r\n",
                (unsigned int)diagnostics.reg, (unsigned int)diagnostics.actual,
                (unsigned int)diagnostics.expected);
      else
        TestLog("[IMU] Initialization failed, result=%u\r\n", (unsigned int)result);
      osDelay(2000U);
      continue;
    }
    TestLog("[IMU] ID[1F]=%02X/%02X, Config readback OK: +/-2g, +/-500dps, ODR=%uHz\r\n",
            (unsigned int)diagnostics.chip_id, (unsigned int)diagnostics.repeated_id,
            (unsigned int)ICM42688_ODR_HZ);
    for (;;)
    {
      if (ICM42688_Read(&bsp_imu, &sample) != ICM42688_OK)
      {
        ++imuErrorCount;
        TestLog("[IMU] Sample SPI read FAILED. Reinitializing.\r\n");
        osDelay(1000U);
        break;
      }
      ++imuReadCount;
      LogImuSample(&sample, dedicated);
      osDelay(dedicated ? 20U : 200U);
    }
  }
}

static const char *EncoderResult(const AS5045_Sample *sample)
{
  if (sample->flat_frame) return "LINE_OR_POWER";
  if (!sample->parity_ok) return "PARITY_FAIL";
  if (!sample->ocf) return "NOT_READY";
  if (sample->cof) return "CORDIC_ERROR";
  if (sample->lin) return "MAGNET_ALIGNMENT";
  return "OK";
}

void BSP_Test_EncoderTask(void)
{
  AS5045_Sample samples[BSP_ENCODER_COUNT];
  bool acquired[BSP_ENCODER_COUNT];
  uint32_t channel;

  osDelay(500U);
  if (!BSP_Board_EncoderReady())
  {
    TestLog("[ENC-XY] ERROR: DWT cycle counter unavailable\r\n");
    osThreadExit();
    return;
  }
  TestLog("\r\n[ENC-XY] AS5045B SSI: X_CS=PB12 Y_CS=PB0 CLK=PB13 DO=PB14\r\n");
  TestLog("[ENC-XY] raw=0..4095, deg=raw*360/4096. Accept angle only with valid=1.\r\n");
  for (;;)
  {
    for (channel = 0U; channel < BSP_ENCODER_COUNT; ++channel)
      acquired[channel] = BSP_Board_EncoderRead((BSP_EncoderAxis)channel, &samples[channel]);

    for (channel = 0U; channel < BSP_ENCODER_COUNT; ++channel)
    {
      const AS5045_Sample *sample = &samples[channel];
      char axis = (channel == BSP_ENCODER_X) ? 'X' : 'Y';
      uint32_t milli_degrees;

      if (!acquired[channel])
      {
        encoderSampleValid[channel] = 0U;
        ++encoderErrorCount[channel];
        TestLog("[ENC-%c] SSI read failed\r\n", axis);
        continue;
      }

      ++encoderReadCount[channel];
      encoderLastFrame[channel] = sample->frame;
      encoderSampleValid[channel] = sample->valid;
      if (!sample->parity_ok)
        ++encoderParityErrorCount[channel];
      if (sample->valid)
        encoderLastValidAngle[channel] = sample->angle;
      else
        ++encoderErrorCount[channel];
      milli_degrees = AS5045_AngleMilliDegrees(sample->angle);
      TestLog("[ENC-%c] n=%lu frame=%05lX raw=%u deg=%lu.%03lu OCF=%u COF=%u LIN=%u MI=%u MD=%u P=%s valid=%u %s err=%lu\r\n",
              axis, (unsigned long)encoderReadCount[channel],
              (unsigned long)sample->frame, (unsigned int)sample->angle,
              (unsigned long)(milli_degrees / 1000U), (unsigned long)(milli_degrees % 1000U),
              (unsigned int)sample->ocf, (unsigned int)sample->cof, (unsigned int)sample->lin,
              (unsigned int)sample->mag_inc, (unsigned int)sample->mag_dec,
              sample->parity_ok ? "OK" : "BAD", (unsigned int)sample->valid,
              EncoderResult(sample), (unsigned long)encoderErrorCount[channel]);
    }
    osDelay(200U);
  }
}
