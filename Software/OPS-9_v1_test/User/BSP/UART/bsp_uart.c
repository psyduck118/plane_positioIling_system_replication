#include "bsp_uart.h"

static HAL_StatusTypeDef ArmReceive(BSP_UART *uart)
{
  HAL_StatusTypeDef status = HAL_UART_Receive_IT(uart->handle, &uart->rx_byte, 1U);
  uart->rx_rearm_pending = (status != HAL_OK);
  if (status != HAL_OK)
    ++uart->rx_rearm_errors;
  return status;
}

static HAL_StatusTypeDef RecoverReceive(BSP_UART *uart)
{
  /* This instance uses interrupt RX and polling TX. Abort only reception. */
  HAL_UART_AbortReceive(uart->handle);
  __HAL_UART_CLEAR_OREFLAG(uart->handle);
  return ArmReceive(uart);
}

HAL_StatusTypeDef BSP_UART_Init(BSP_UART *uart, UART_HandleTypeDef *handle)
{
  static const osMutexAttr_t mutex_attributes = {
    .name = "bspUartTx",
    .attr_bits = osMutexPrioInherit
  };
  uint32_t primask;
  HAL_StatusTypeDef status;

  if (!uart || !handle)
    return HAL_ERROR;
  *uart = (BSP_UART){0};
  uart->tx_mutex = osMutexNew(&mutex_attributes);
  if (!uart->tx_mutex)
    return HAL_ERROR;
  uart->handle = handle;

  primask = __get_PRIMASK();
  __disable_irq();
  __HAL_UART_CLEAR_OREFLAG(handle);
  status = ArmReceive(uart);
  __set_PRIMASK(primask);
  if (status != HAL_OK)
  {
    osMutexDelete(uart->tx_mutex);
    uart->tx_mutex = NULL;
    uart->handle = NULL;
  }
  return status;
}

uint16_t BSP_UART_Read(BSP_UART *uart, uint8_t *data, uint16_t capacity)
{
  uint16_t count = 0U;
  uint16_t tail;
  uint32_t primask;

  if (!uart || !uart->handle || !data)
    return 0U;
  if (uart->rx_rearm_pending)
  {
    primask = __get_PRIMASK();
    __disable_irq();
    if (uart->rx_rearm_pending)
      RecoverReceive(uart);
    __set_PRIMASK(primask);
  }
  tail = uart->rx_tail;
  while ((count < capacity) && (tail != uart->rx_head))
  {
    data[count++] = uart->rx_buffer[tail];
    tail = (uint16_t)((tail + 1U) % BSP_UART_RX_BUFFER_SIZE);
  }
  uart->rx_tail = tail;
  return count;
}

HAL_StatusTypeDef BSP_UART_Write(BSP_UART *uart, const uint8_t *data,
                                uint16_t length, uint32_t timeout_ms)
{
  HAL_StatusTypeDef status;

  if (!uart || !uart->tx_mutex || !data || (length == 0U))
    return HAL_ERROR;
  if (osMutexAcquire(uart->tx_mutex, osWaitForever) != osOK)
    return HAL_ERROR;

  status = HAL_UART_Transmit(uart->handle, data, length, timeout_ms);
  if (status != HAL_OK)
    ++uart->tx_errors;
  osMutexRelease(uart->tx_mutex);
  return status;
}

void BSP_UART_OnRxComplete(BSP_UART *uart, UART_HandleTypeDef *handle)
{
  uint16_t next;

  if (!uart || (uart->handle != handle))
    return;
  /* HAL may complete the byte before reporting the error via OnError. */
  if (HAL_UART_GetError(handle) != HAL_UART_ERROR_NONE)
    return;

  next = (uint16_t)((uart->rx_head + 1U) % BSP_UART_RX_BUFFER_SIZE);
  ++uart->rx_count;
  if (next != uart->rx_tail)
  {
    uart->rx_buffer[uart->rx_head] = uart->rx_byte;
    uart->rx_head = next;
  }
  else
  {
    ++uart->rx_overflows;
  }
  ArmReceive(uart);
}

void BSP_UART_OnError(BSP_UART *uart, UART_HandleTypeDef *handle)
{
  if (!uart || (uart->handle != handle))
    return;
  uart->last_rx_error = HAL_UART_GetError(handle);
  ++uart->rx_errors;
  RecoverReceive(uart);
}
