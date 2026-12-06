#include "icm42688.h"

#define REG_DATA_START   0x00U
#define REG_CHIP_ID      0x1FU
#define REG_ACCEL_FILTER 0x20U
#define REG_ACCEL_CONFIG 0x21U
#define REG_ACCEL_LPF    0x22U
#define REG_GYRO_FILTER  0x23U
#define REG_GYRO_CONFIG  0x24U
#define REG_GYRO_LPF     0x25U
#define REG_RESET        0x2BU
#define REG_MODE         0x30U
#define REG_TDK_WHO_AM_I 0x75U
#define REG_PAGE_SELECT  0x7FU
#define REG_ADC_ON_PAGE2 0x51U
#define PAGE_SELECT_BIT  0x01U

static bool RestorePage(ICM42688_Device *device)
{
  const ICM42688_Bus *bus = &device->bus;
  device->page_restore_pending =
      !bus->write(bus->context, REG_PAGE_SELECT, device->normal_page);
  return !device->page_restore_pending;
}

static bool ResetAdc(ICM42688_Device *device)
{
  const ICM42688_Bus *bus = &device->bus;
  uint8_t page;
  bool reset_ok;

  if (!bus->read(bus->context, REG_PAGE_SELECT, &page, 1U))
    return false;

  /* The 7-bit SPI address 0x51 refers to 0xD1 when page 2 is selected. */
  device->normal_page = (uint8_t)(page & ~PAGE_SELECT_BIT);
  reset_ok = bus->write(bus->context, REG_PAGE_SELECT, (uint8_t)(page | PAGE_SELECT_BIT)) &&
             bus->write(bus->context, REG_ADC_ON_PAGE2, 0x6BU) &&
             bus->write(bus->context, REG_ADC_ON_PAGE2, 0x68U);
  if (!RestorePage(device))
    return false;
  return reset_ok;
}

ICM42688_Result ICM42688_Init(ICM42688_Device *device, ICM42688_Diagnostics *diagnostics)
{
  static const uint8_t config[][2] = {
    {REG_ACCEL_FILTER, 0x01U}, /* Digital filter enabled. */
    {REG_ACCEL_CONFIG, 0x03U}, /* +/-2 g, 110 Hz. */
    {REG_ACCEL_LPF,    0x00U}, /* Low-pass cutoff 0.4 * ODR. */
    {REG_GYRO_FILTER,  0x01U},
    {REG_GYRO_CONFIG,  0x43U}, /* +/-500 degrees/s, 110 Hz. */
    {REG_GYRO_LPF,     0x00U}
  };
  ICM42688_Diagnostics local = {0};
  const ICM42688_Bus *bus;
  uint32_t i;

  if (!diagnostics)
    diagnostics = &local;
  *diagnostics = local;
  if (!device)
    return ICM42688_INVALID_ARGUMENT;
  device->initialized = false;
  bus = &device->bus;
  if (!bus->read || !bus->write || !bus->delay_ms)
    return ICM42688_INVALID_ARGUMENT;

  bus->delay_ms(bus->context, 500U);
  /* Recover a failed page restore from an earlier initialization of this device. */
  if (device->page_restore_pending && !RestorePage(device))
    return ICM42688_BUS_ERROR;
  if (!bus->read(bus->context, REG_CHIP_ID, &diagnostics->chip_id, 1U) ||
      !bus->read(bus->context, REG_CHIP_ID, &diagnostics->repeated_id, 1U))
    return ICM42688_BUS_ERROR;
  if ((diagnostics->chip_id != ICM42688_EXPECTED_ID) ||
      (diagnostics->repeated_id != ICM42688_EXPECTED_ID))
  {
    /* Read-only hint for the similarly named TDK variant. */
    diagnostics->alternate_id_read =
        bus->read(bus->context, REG_TDK_WHO_AM_I, &diagnostics->alternate_id, 1U);
    return ICM42688_WRONG_ID;
  }

  /* TOKMAS startup and normal-mode sequences. */
  if (!bus->write(bus->context, REG_RESET, 0x01U) ||
      !bus->write(bus->context, REG_DATA_START, 0x73U))
    return ICM42688_BUS_ERROR;
  bus->delay_ms(bus->context, 400U);
  if (!ResetAdc(device) || !bus->write(bus->context, REG_MODE, 0x00U))
    return ICM42688_BUS_ERROR;
  bus->delay_ms(bus->context, 100U);
  if (!ResetAdc(device))
    return ICM42688_BUS_ERROR;

  for (i = 0U; i < sizeof(config) / sizeof(config[0]); ++i)
  {
    diagnostics->reg = config[i][0];
    diagnostics->expected = config[i][1];
    if (!bus->write(bus->context, diagnostics->reg, diagnostics->expected) ||
        !bus->read(bus->context, diagnostics->reg, &diagnostics->actual, 1U))
      return ICM42688_BUS_ERROR;
    if (diagnostics->actual != diagnostics->expected)
      return ICM42688_CONFIG_MISMATCH;
  }

  bus->delay_ms(bus->context, 100U);
  diagnostics->reg = REG_CHIP_ID;
  diagnostics->expected = ICM42688_EXPECTED_ID;
  if (!bus->read(bus->context, REG_CHIP_ID, &diagnostics->actual, 1U))
    return ICM42688_BUS_ERROR;
  if (diagnostics->actual != ICM42688_EXPECTED_ID)
    return ICM42688_CONFIG_MISMATCH;

  device->initialized = true;
  return ICM42688_OK;
}

static int16_t DecodeSigned16(const uint8_t *bytes)
{
  uint32_t value = (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8);
  return (int16_t)((value & 0x8000U) ? (int32_t)value - 65536 : (int32_t)value);
}

ICM42688_Result ICM42688_Read(ICM42688_Device *device, ICM42688_Sample *sample)
{
  uint8_t data[12];
  uint32_t axis;

  if (!device || !sample)
    return ICM42688_INVALID_ARGUMENT;
  if (!device->initialized)
    return ICM42688_NOT_INITIALIZED;
  if (!device->bus.read(device->bus.context, REG_DATA_START, data, sizeof(data)))
    return ICM42688_BUS_ERROR;

  for (axis = 0U; axis < 3U; ++axis)
  {
    sample->accel_raw[axis] = DecodeSigned16(&data[2U * axis]);
    sample->gyro_raw[axis] = DecodeSigned16(&data[6U + 2U * axis]);
  }
  return ICM42688_OK;
}

int32_t ICM42688_AccelMilliG(int16_t raw)
{
  return (int32_t)raw * 1000 / 16384;
}

ICM42688_Result ICM42688_ReadTemperature(ICM42688_Device *device, float *temperature_c)
{
  uint8_t data[2], reference[2];
  int32_t raw, room;

  if (!device || !temperature_c)
    return ICM42688_INVALID_ARGUMENT;
  if (!device->initialized)
    return ICM42688_NOT_INITIALIZED;
  if (!device->bus.read(device->bus.context, 0x0CU, data, sizeof(data)) ||
      !device->bus.read(device->bus.context, 0x29U, reference, sizeof(reference)))
    return ICM42688_BUS_ERROR;

  raw = (int32_t)data[0] | ((int32_t)(data[1] & 0x0FU) << 8);
  room = (int32_t)reference[0] | ((int32_t)(reference[1] & 0x0FU) << 8);
  *temperature_c = 25.0f + (float)(raw - room) / 14.0f;
  return ICM42688_OK;
}

int32_t ICM42688_GyroMilliDps(int16_t raw)
{
  return (int32_t)raw * 2000 / 131;
}
