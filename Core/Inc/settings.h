#ifndef INC_SETTINGS_H_
#define INC_SETTINGS_H_

#include "main.h"

/* Zapis nastaw PID i kalibracji w ostatniej stronie FLASH.
 * Zapisywac tylko gdy robot stoi (zapis blokuje CPU na kilkadziesiat ms). */
uint8_t settings_load(void);   /* 1 = wczytano poprawne dane */
uint8_t settings_save(void);   /* 1 = OK */

#endif /* INC_SETTINGS_H_ */
