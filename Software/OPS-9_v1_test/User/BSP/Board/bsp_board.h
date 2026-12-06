#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "as5045.h"
#include "bsp_uart.h"
#include "icm42688.h"

typedef enum
{
  BSP_ENCODER_X,
  BSP_ENCODER_Y,
  BSP_ENCODER_COUNT
} BSP_EncoderAxis;

extern BSP_UART bsp_debug_uart;
extern ICM42688_Device bsp_imu;

/* Bind the CubeMX peripherals after osKernelInitialize and before osKernelStart. */
bool BSP_Board_Init(UART_HandleTypeDef *debug_uart, SPI_HandleTypeDef *imu_spi);
bool BSP_Board_EncoderReady(void);
/* Task context. Both encoder channels share one lock for the SSI bus. */
bool BSP_Board_EncoderRead(BSP_EncoderAxis axis, AS5045_Sample *sample);

#endif
