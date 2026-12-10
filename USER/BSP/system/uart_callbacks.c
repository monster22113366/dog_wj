#include "rs485.h"
#ifdef HAL_UART5_SBUS
#include "sbus_uart.h"
#endif

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
#ifdef HAL_UART5_SBUS
    if (uart == &huart5) {
        sbus_uart_error();
        return;
    }
#endif
    rs485_uart_error(uart);
}
