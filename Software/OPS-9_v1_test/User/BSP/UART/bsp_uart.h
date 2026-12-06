#ifndef BSP_UART_H
#define BSP_UART_H

#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"

#define BSP_UART_RX_BUFFER_SIZE 256U

typedef struct
{
  UART_HandleTypeDef *handle;
  osMutexId_t tx_mutex;
  uint8_t rx_byte;
  volatile uint8_t rx_buffer[BSP_UART_RX_BUFFER_SIZE];
  volatile uint16_t rx_head;
  volatile uint16_t rx_tail;
  volatile uint8_t rx_rearm_pending;
  volatile uint32_t rx_count;
  volatile uint32_t rx_overflows;
  volatile uint32_t rx_errors;
  volatile uint32_t rx_rearm_errors;
  volatile uint32_t last_rx_error;
  volatile uint32_t tx_errors;
} BSP_UART;

/* Call once per instance after HAL and osKernelInitialize have run. */
HAL_StatusTypeDef BSP_UART_Init(BSP_UART *uart, UART_HandleTypeDef *handle);

/* Task context. Use one reader per instance. Any task can write. */
uint16_t BSP_UART_Read(BSP_UART *uart, uint8_t *data, uint16_t capacity);
HAL_StatusTypeDef BSP_UART_Write(BSP_UART *uart, const uint8_t *data,
                                uint16_t length, uint32_t timeout_ms);

/* Forward these from the HAL callbacks. Events for other handles are ignored. */
void BSP_UART_OnRxComplete(BSP_UART *uart, UART_HandleTypeDef *handle);
void BSP_UART_OnError(BSP_UART *uart, UART_HandleTypeDef *handle);

#endif
