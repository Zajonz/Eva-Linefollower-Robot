/*
 * Motors.c
 *
 *  Created on: Apr 10, 2026
 *      Author: Windows
 */
#include <Motors.h>
#include <main.h>
#include <tim.h>
#include <stdlib.h>

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim6;

void delay_us(uint16_t us)
{
    // Wyzeruj licznik
    __HAL_TIM_SET_COUNTER(&htim6, 0);

    // Uruchom timer
    HAL_TIM_Base_Start(&htim6);

    // Czekaj aż doliczy do zadanej wartości mikrosekund
    while (__HAL_TIM_GET_COUNTER(&htim6) < us);

    // Zatrzymaj timer (opcjonalnie, oszczędza energię)
    HAL_TIM_Base_Stop(&htim6);
}

void motor_setup(void) {
    // 1. Hard Reset na początek
    HAL_GPIO_WritePin(LEFT_SLEEP_GPIO_Port, LEFT_SLEEP_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RIGHT_SLEEP_GPIO_Port, RIGHT_SLEEP_Pin, GPIO_PIN_RESET);
    HAL_Delay(100);

    // 2. Wybudzenie (Zbocze narastające)
    HAL_GPIO_WritePin(LEFT_SLEEP_GPIO_Port, LEFT_SLEEP_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RIGHT_SLEEP_GPIO_Port, RIGHT_SLEEP_Pin, GPIO_PIN_SET);

    // t_READY: Dokumentacja mówi max 1ms. Dajemy 5ms dla pewności.
    HAL_Delay(5);

    // 3. IMPULS RESET (CLR_FLT) - Krytyczny moment
    // Musi trwać między 5 a 20 mikrosekund.
    HAL_GPIO_WritePin(LEFT_SLEEP_GPIO_Port, LEFT_SLEEP_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RIGHT_SLEEP_GPIO_Port, RIGHT_SLEEP_Pin, GPIO_PIN_RESET);

    // Pętla opóźniająca - ok. 10-15 us dla 170MHz
    // Jeśli masz inny zegar, to też powinno zadziałać (tolerancja układu)
    for(volatile int i = 0; i < 800; i++) {
        __NOP();
    }

    HAL_GPIO_WritePin(LEFT_SLEEP_GPIO_Port, LEFT_SLEEP_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RIGHT_SLEEP_GPIO_Port, RIGHT_SLEEP_Pin, GPIO_PIN_SET);

    // 4. Czas na ustabilizowanie
    HAL_Delay(5);
}

void drive(int motor1, int motor2) {
    motor1 = constrain(motor1, -999, 999);
    motor2 = constrain(motor2, -999, 999);

    // Lewy silnik
    if (motor1 >= 0) {
        HAL_GPIO_WritePin(LEFT_DIR_GPIO_Port, LEFT_DIR_Pin, GPIO_PIN_RESET);  // forward
    } else {
        HAL_GPIO_WritePin(LEFT_DIR_GPIO_Port, LEFT_DIR_Pin, GPIO_PIN_SET);    // reverse
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, abs(motor1));

    // Prawy silnik
    if (motor2 >= 0) {
        HAL_GPIO_WritePin(RIGHT_DIR_GPIO_Port, RIGHT_DIR_Pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(RIGHT_DIR_GPIO_Port, RIGHT_DIR_Pin, GPIO_PIN_SET);
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, abs(motor2));
}
int constrain(int x, int min, int max) {
	if (x < min) return min;
	if (x > max) return max;
	return x;
}
