#include "bsp_board.h"
#include "main.h"

#include <string.h>

#define IMU_SPI_TIMEOUT_MS 50U
#define IMU_MAX_READ_BYTES 12U

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
} EncoderSelect;

BSP_UART bsp_debug_uart;
ICM42688_Device bsp_imu;

static osMutexId_t encoder_mutex;
static bool encoder_timing_ready;
static EncoderSelect encoder_select[BSP_ENCODER_COUNT] = {
  {ENC_CS_X_GPIO_Port, ENC_CS_X_Pin},
  {ENC_CS_Y_GPIO_Port, ENC_CS_Y_Pin}
};

static bool EnableCycleCounter(void)
{
  uint32_t start;
  uint32_t i;

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  __DSB();
  __ISB();
  start = DWT->CYCCNT;
  for (i = 0U; i < 64U; ++i)
    __NOP();
  return DWT->CYCCNT != start;
}

static void EncoderDelay(void *context, uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t cycles_per_us = (SystemCoreClock + 999999U) / 1000000U;
  (void)context;
  while ((uint32_t)(DWT->CYCCNT - start) < cycles_per_us * us)
    __NOP();
}

static void EncoderSetCs(void *context, bool high)
{
  const EncoderSelect *select = context;
  HAL_GPIO_WritePin(select->port, select->pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void EncoderSetClock(void *context, bool high)
{
  (void)context;
  HAL_GPIO_WritePin(ENC_CLK_GPIO_Port, ENC_CLK_Pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool EncoderReadData(void *context)
{
  (void)context;
  return HAL_GPIO_ReadPin(ENC_DO_GPIO_Port, ENC_DO_Pin) == GPIO_PIN_SET;
}

static bool ImuTransfer(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx, uint16_t length)
{
  HAL_StatusTypeDef status;
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  status = HAL_SPI_TransmitReceive(spi, tx, rx, length, IMU_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  return status == HAL_OK;
}

static bool ImuRead(void *context, uint8_t reg, uint8_t *data, uint16_t length)
{
  uint8_t tx[1U + IMU_MAX_READ_BYTES] = {0};
  uint8_t rx[sizeof(tx)];

  if ((length == 0U) || (length > IMU_MAX_READ_BYTES))
    return false;
  tx[0] = (reg & 0x7FU) | 0x80U;
  if (!ImuTransfer(context, tx, rx, (uint16_t)(length + 1U)))
    return false;
  memcpy(data, &rx[1], length);
  return true;
}

static bool ImuWrite(void *context, uint8_t reg, uint8_t value)
{
  uint8_t tx[] = {reg & 0x7FU, value};
  uint8_t rx[sizeof(tx)];
  return ImuTransfer(context, tx, rx, sizeof(tx));
}

static void ImuDelay(void *context, uint32_t ms)
{
  uint32_t ticks = (ms * osKernelGetTickFreq() + 999U) / 1000U;
  (void)context;
  /* Account for a partial tick at entry so the sensor gets the full delay. */
  osDelay(ticks + 1U);
}

bool BSP_Board_Init(UART_HandleTypeDef *debug_uart, SPI_HandleTypeDef *imu_spi)
{
  static const osMutexAttr_t mutex_attributes = {
    .name = "bspEncoder",
    .attr_bits = osMutexPrioInherit
  };

  if (!imu_spi)
    return false;
  encoder_mutex = osMutexNew(&mutex_attributes);
  if (!encoder_mutex)
    return false;
  if (BSP_UART_Init(&bsp_debug_uart, debug_uart) != HAL_OK)
  {
    osMutexDelete(encoder_mutex);
    encoder_mutex = NULL;
    return false;
  }

  HAL_GPIO_WritePin(ENC_CS_X_GPIO_Port, ENC_CS_X_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(ENC_CS_Y_GPIO_Port, ENC_CS_Y_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(ENC_CLK_GPIO_Port, ENC_CLK_Pin, GPIO_PIN_SET);
  encoder_timing_ready = EnableCycleCounter();
  bsp_imu.bus.context = imu_spi;
  bsp_imu.bus.read = ImuRead;
  bsp_imu.bus.write = ImuWrite;
  bsp_imu.bus.delay_ms = ImuDelay;
  return true;
}

bool BSP_Board_EncoderReady(void)
{
  return encoder_timing_ready;
}

bool BSP_Board_EncoderRead(BSP_EncoderAxis axis, AS5045_Sample *sample)
{
  AS5045_Bus bus = {0};
  bool acquired;

  if (!sample || ((unsigned int)axis >= BSP_ENCODER_COUNT) || !encoder_timing_ready)
    return false;
  if (osMutexAcquire(encoder_mutex, osWaitForever) != osOK)
    return false;
  bus.context = &encoder_select[axis];
  bus.set_cs = EncoderSetCs;
  bus.set_clk = EncoderSetClock;
  bus.read_do = EncoderReadData;
  bus.delay_us = EncoderDelay;
  acquired = AS5045_Read(&bus, sample);
  osMutexRelease(encoder_mutex);
  return acquired;
}
