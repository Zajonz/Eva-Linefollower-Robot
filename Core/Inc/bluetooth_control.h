#ifndef INC_BLUETOOTH_CONTROL_H_
#define INC_BLUETOOTH_CONTROL_H_

#include "main.h"

/* Komunikacja z aplikacja przez HC-04 (USART3, 9600), HAL:
 * HAL_UART_Receive_IT / HAL_UART_Transmit_IT + bufory kolowe - wysylanie
 * NIE blokuje petli regulacji, bledy UART (ORE) wznawiaja odbior.
 * Wymaga wlaczonego "USART3 global interrupt" (NVIC) w CubeMX. */
void bluetooth_control_init(UART_HandleTypeDef *huart);
void bluetooth_control_process(void);
void bt_send(const char *text);

#endif /* INC_BLUETOOTH_CONTROL_H_ */
