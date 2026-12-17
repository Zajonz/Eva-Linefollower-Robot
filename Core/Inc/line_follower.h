#ifndef INC_LINE_FOLLOWER_H_
#define INC_LINE_FOLLOWER_H_

#include "main.h"

#define LF_SENSOR_COUNT   14
#define LF_PERIOD_MS      2U      /* okres petli regulacji (500 Hz) */

/* Nastawy zmieniane z aplikacji - tylko to, co naprawde trzeba stroic.
 * Reszta (progi czujnikow, filtry, czasy) to stale w line_follower.c.
 * Wzmocnienia PID: blad -6500..6500, czlon D liczony "na 5 ms". */
typedef struct {
    float   kp;
    float   ki;
    float   kd;
    int32_t base;      /* predkosc na prostej (0..999) */
    int32_t maxspd;    /* maks. PWM kola w PRZOD; do tylu zawsze pelne -999 */
    int32_t limit;     /* jeden limit ADC dla wszystkich 14 czujnikow: odczyt za nim = linia.
                          Ustawia go kalibracja, mozna wpisac wlasny; 0 = policz
                          z kalibracji (zostaje 0, gdy czujniki za bardzo sie roznia -
                          wtedy kazdy ma wlasny, 30% swojego zakresu) */
    float   inertia;   /* bezwladnosc robota [ms] - robot uczy sie jej sam na zakretach 90;
                          z niej licza sie hamowanie i predkosc na zakrecie */
    int32_t manspd;    /* maks. predkosc jazdy recznej (joystick) */
    int32_t invl;      /* 1 = odwroc kierunek lewego silnika (zamienione M+/M-) */
    int32_t invr;      /* 1 = odwroc kierunek prawego silnika */
    int32_t swap;      /* 1 = zamien lewy silnik z prawym */
} LfParams;

/* manewr na poprzecznej linii (telemetria) */
typedef enum {
    LF_TR_NONE = 0,     /* zwykla jazda PID */
    LF_TR_BAR = 1,      /* nad poprzeczka (zakret / skrzyzowanie) */
    LF_TR_DECIDE = 2,   /* za poprzeczka - czy linia jest dalej prosto? */
    LF_TR_BRAKE = 3,    /* hamowanie przed obrotem */
    LF_TR_PIVOT_L = 4,  /* obrot w lewo */
    LF_TR_PIVOT_R = 5   /* obrot w prawo */
} LfTurnState;

typedef enum {
    LF_MANEUVER_NONE = 0,
    LF_MANEUVER_STRAIGHT = 1,   /* skrzyzowanie - prosto */
    LF_MANEUVER_LEFT = 2,       /* zakret w lewo */
    LF_MANEUVER_RIGHT = 3       /* zakret w prawo */
} LfManeuver;

typedef enum {
    LF_STATE_IDLE = 0,
    LF_STATE_RUN = 1,
    LF_STATE_CAL_AUTO = 2,
    LF_STATE_CAL_MANUAL = 3,
    LF_STATE_MANUAL = 4,       /* jazda reczna z joysticka */
    LF_STATE_CLEAN = 6         /* (5 wolne) czyszczenie opon: oba kola powoli do przodu */
} LfState;

typedef enum {
    LF_EVENT_NONE = 0,
    LF_EVENT_CAL_DONE,
    LF_EVENT_LOST_STOP,
    LF_EVENT_CLEAN_DONE        /* czyszczenie opon skonczone po czasie */
} LfEvent;

/* czyszczenie opon - PWM kol */
#define LF_CLEAN_PWM_DEF    150
#define LF_CLEAN_PWM_MIN    40
#define LF_CLEAN_PWM_MAX    400

/* wynik kalibracji - bity diag */
#define LF_CAL_NO_LINE      0x01U   /* nie widac linii pod listwa */
#define LF_CAL_TIMEOUT      0x02U   /* linia nie zeszla z krawedzi listwy (zaslabo kreci / druga linia) */
#define LF_CAL_FEW          0x04U   /* za malo dobrze skalibrowanych czujnikow (< 10) */
#define LF_CAL_LOW_CONTRAST 0x08U   /* slaby kontrast linia/tlo */
#define LF_CAL_NOT_CENTER   0x10U   /* nie udalo sie ustawic na srodku linii */
#define LF_CAL_POL_UNSURE   0x20U   /* niepewne, czy linia jest ciemna czy jasna */
#define LF_CAL_ABORT        0x40U   /* przerwana (STOP) */

typedef struct {
    uint8_t ok;          /* 1 = nowa kalibracja przyjeta, 0 = przywrocono poprzednia */
    uint8_t good;        /* czujniki z dobrym zakresem */
    uint8_t diag;        /* bity LF_CAL_* */
    uint8_t line_high;   /* 1 = linia daje WYZSZY odczyt ADC niz tlo */
} LfCalInfo;

void      line_follower_init(void);
void      line_follower_set_defaults(void);
LfParams *line_follower_params(void);
void      line_follower_sanitize(void);

void      line_follower_update(const volatile uint16_t adc1_data[11],
                               const volatile uint16_t adc2_data[3]);

void      line_follower_start(void);
void      line_follower_stop(void);
/* autokalibracja: postaw robota na linii; sam obraca sie az linia zejdzie
 * z obu krawedzi listwy, potem ustawia sie na srodku */
void      line_follower_cal_auto(void);
void      line_follower_cal_manual_begin(void);
void      line_follower_cal_manual_end(void);
/* joystick: x = skret, y = przod/tyl, oba -100..100. Zwraca 0 gdy robot
 * jest zajety (jazda po linii / kalibracja). Bez nowej komendy przez
 * 300 ms silniki staja (utrata zasiegu BT = robot sie zatrzymuje). */
uint8_t   line_follower_manual_drive(int32_t x, int32_t y);
/* test silnika: side 0 = lewy, 1 = prawy; kreci kolem do przodu ~0,6 s.
 * Zwraca 0 gdy robot jest zajety. */
uint8_t   line_follower_motor_test(uint8_t side);
/* czyszczenie opon: oba kola kreca sie powoli do przodu z danym PWM
 * (LF_CLEAN_PWM_MIN..MAX), lagodny rozped. Konczy STOP / START / CAL albo
 * po 60 s. Wywolane w trakcie zmienia tylko predkosc. Zwraca 0 gdy robot
 * jest zajety (jazda po linii / kalibracja). */
uint8_t   line_follower_clean_start(int32_t pwm);
int32_t   line_follower_clean_pwm(void);

void      line_follower_get_cal(uint16_t min[LF_SENSOR_COUNT], uint16_t max[LF_SENSOR_COUNT]);
void      line_follower_set_cal(const uint16_t min[LF_SENSOR_COUNT], const uint16_t max[LF_SENSOR_COUNT],
                                uint8_t line_high);
void      line_follower_auto_limit(void);   /* LIMIT = 0 -> policz z kalibracji */
uint8_t   line_follower_cal_good_count(void);
uint8_t   line_follower_get_line_high(void);
void      line_follower_get_cal_info(LfCalInfo *info);

LfState   line_follower_get_state(void);
LfEvent   line_follower_take_event(void);
int16_t   line_follower_get_position(void);
uint16_t  line_follower_get_line_strength(void);
int16_t   line_follower_get_left(void);
int16_t   line_follower_get_right(void);
uint32_t  line_follower_get_run_ms(void);
void      line_follower_get_sensors(uint16_t out[LF_SENSOR_COUNT]);
void      line_follower_get_raw(uint16_t out[LF_SENSOR_COUNT]);
LfTurnState line_follower_get_turn_state(void);
LfManeuver  line_follower_get_last_maneuver(void);

#endif /* INC_LINE_FOLLOWER_H_ */
