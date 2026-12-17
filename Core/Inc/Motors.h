/*
 * Motors.h
 *
 *  Created on: Apr 10, 2026
 *      Author: Windows
 */

#ifndef INC_MOTORS_H_
#define INC_MOTORS_H_
#include "main.h"

void motor_setup(void);
void drive(int motor1, int motor2);
int constrain(int x, int min, int max);
void delay_us(uint16_t us);

#endif /* INC_MOTORS_H_ */
