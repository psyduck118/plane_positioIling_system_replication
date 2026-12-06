#ifndef ICM42688_H
#define ICM42688_H

#include <stdbool.h>
#include <stdint.h>

/* TOKMAS register map used by the OPS-9 V1 board. */
#define ICM42688_EXPECTED_ID 0xA1U
#define ICM42688_ODR_HZ      110U

typedef struct
{
  void *context;
  bool (*read)(void *context, uint8_t reg, uint8_t *data, uint16_t length);
  bool (*write)(void *context, uint8_t reg, uint8_t value);
  void (*delay_ms)(void *context, uint32_t ms);
} ICM42688_Bus;

typedef enum
{
  ICM42688_OK,
  ICM42688_INVALID_ARGUMENT,
  ICM42688_BUS_ERROR,
  ICM42688_WRONG_ID,
  ICM42688_CONFIG_MISMATCH,
  ICM42688_NOT_INITIALIZED
} ICM42688_Result;

typedef struct
{
  uint8_t chip_id;
  uint8_t repeated_id;
  uint8_t alternate_id;
  bool alternate_id_read;
  uint8_t reg;
  uint8_t expected;
  uint8_t actual;
} ICM42688_Diagnostics;

typedef struct
{
  ICM42688_Bus bus;
  bool initialized;
  bool page_restore_pending;
  uint8_t normal_page;
} ICM42688_Device;

typedef struct
{
  int16_t accel_raw[3]; /* X, Y, Z at +/-2 g */
  int16_t gyro_raw[3];  /* X, Y, Z at +/-500 degrees/s */
} ICM42688_Sample;

/* Set .bus and zero-initialize the remaining fields before first use.
 * Serialize Init and Read calls to the same device. Diagnostics is optional. */
ICM42688_Result ICM42688_Init(ICM42688_Device *device, ICM42688_Diagnostics *diagnostics);
ICM42688_Result ICM42688_Read(ICM42688_Device *device, ICM42688_Sample *sample);
/* Read the unsigned 12-bit temperature and factory room-temperature reference. */
ICM42688_Result ICM42688_ReadTemperature(ICM42688_Device *device, float *temperature_c);
int32_t ICM42688_AccelMilliG(int16_t raw);
int32_t ICM42688_GyroMilliDps(int16_t raw);

#endif
