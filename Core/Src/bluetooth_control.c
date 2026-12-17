#include "bluetooth_control.h"

#include "line_follower.h"
#include "settings.h"
#include "motors.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * PROTOKOL (linie tekstowe zakonczone \n, wielkosc liter bez znaczenia,
 * kilka komend w linii mozna oddzielic ';'):
 *
 *  START / STOP          - jazda
 *  CAL                   - autokalibracja (robot obraca sie nad linia)
 *  CALM / CALEND         - kalibracja reczna (przesuwasz robota reka)
 *  CALGET                - wynik kalibracji -> "CD ..."
 *  SAVE / LOAD           - zapis/odczyt nastaw + kalibracji z FLASH
 *                          (SAVE w trakcie jazdy wykona sie po zatrzymaniu)
 *  DEFAULTS              - nastawy fabryczne (podlaczenie silnikow zostaje)
 *  GET                   - nastawy -> "P KP=.. KI=.. ..." + "ST .."
 *  STATUS                - "ST <stan> <dobre_czujniki> <linia_wysoka>"
 *  RAW                   - surowe odczyty ADC -> "RAW v1 .. v14"
 *  TELE=1 / TELE=0       - telemetria co 100 ms:
 *                          "T <stan> <pozycja> <sila> <L> <R> <14 znakow hex 0-F> <czas_ms>
 *                             <manewr 0-5> <ostatnia decyzja 0-3>"
 *  PING                  - "PONG"
 *  TESTL / TESTR         - test: lewe / prawe kolo kreci sie ~0,6 s do przodu
 *  CLEAN=<pwm> / CLEAN   - czyszczenie opon: oba kola powoli do przodu (PWM 40-400,
 *                          bez liczby = ostatnie / 150); STOP konczy, sam staje po 60 s.
 *                          Odpowiedz "OK CLEAN=<pwm>" albo "ERR BUSY"
 *  J=<x>,<y>             - jazda reczna (joystick), x/y -100..100, bez odpowiedzi;
 *                          brak komendy przez 300 ms = stop
 *  <KLUCZ>=<wartosc>     - nastawa, odpowiedz "OK KLUCZ=wartosc"
 *                          KP KI KD BASE MAX LIMIT MANSPD INVL INVR SWAP
 *                          LIMIT = jeden prog ADC dla 14 czujnikow (0 = policz z kalibracji)
 *
 * Zdarzenia wysylane same:
 *  "EV CAL <ok> <dobre> <diag>" + "CD ..." + "P LIMIT=.."  koniec kalibracji (udana = zapis do FLASH)
 *  "EV LOST"                                zatrzymanie po zgubieniu linii
 *  "EV CLEAN END"                           czyszczenie opon skonczone po 60 s
 *
 *  CD <ok> <dobre> <diag> <linia_wysoka> <min1> <max1> ... <min14> <max14>
 */

#define BT_RX_SIZE      256U
#define BT_TX_SIZE      1024U
#define BT_LINE_SIZE    200U
#define BT_TELE_MS      100U
#define BT_LINE_TIMEOUT 1000U   /* niedokonczona linia jest porzucana */

static UART_HandleTypeDef *bt_uart;

static volatile uint8_t  rx_buf[BT_RX_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static uint8_t           rx_byte;
static uint8_t           tx_buf[BT_TX_SIZE];
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;
static volatile uint16_t tx_chunk;   /* ile bajtow wysyla aktualnie HAL_UART_Transmit_IT */
static volatile uint8_t  tx_busy;

static char     line[BT_LINE_SIZE];
static uint8_t  line_len;
static uint32_t last_rx_tick;
static uint8_t  tele_on;
static uint32_t last_tele_tick;
static uint8_t  save_pending;        /* SAVE poprosony w trakcie jazdy / po kalibracji */

/* ---------------- tabela nastaw ---------------- */

typedef struct {
    const char *key;
    uint8_t     is_float;
    uint16_t    offset;
} BtParam;

static const BtParam bt_params[] = {
    { "KP",      1, offsetof(LfParams, kp) },
    { "KI",      1, offsetof(LfParams, ki) },
    { "KD",      1, offsetof(LfParams, kd) },
    { "BASE",    0, offsetof(LfParams, base) },
    { "MAX",     0, offsetof(LfParams, maxspd) },
    { "LIMIT",   0, offsetof(LfParams, limit) },
    { "MANSPD",  0, offsetof(LfParams, manspd) },
    { "INVL",    0, offsetof(LfParams, invl) },
    { "INVR",    0, offsetof(LfParams, invr) },
    { "SWAP",    0, offsetof(LfParams, swap) },
};
#define BT_PARAM_COUNT (sizeof(bt_params) / sizeof(bt_params[0]))

/* ---------------- UART na przerwaniach (HAL) ---------------- */

/* wywolywane z przerwania lub z wylaczonymi przerwaniami */
static void tx_kick(void)
{
    uint16_t head = tx_head;
    uint16_t tail = tx_tail;
    uint16_t len;

    if (tx_busy || head == tail) {
        return;
    }
    /* ciagly fragment bufora: od tail do head albo do konca bufora */
    len = (head > tail) ? (uint16_t)(head - tail) : (uint16_t)(BT_TX_SIZE - tail);
    tx_chunk = len;
    tx_busy = 1;
    if (HAL_UART_Transmit_IT(bt_uart, &tx_buf[tail], len) != HAL_OK) {
        tx_busy = 0;
        tx_chunk = 0;
    }
}

static void rx_arm(void)
{
    (void)HAL_UART_Receive_IT(bt_uart, &rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != bt_uart) return;
    uint16_t next = (uint16_t)((rx_head + 1U) % BT_RX_SIZE);
    if (next != rx_tail) {
        rx_buf[rx_head] = rx_byte;
        rx_head = next;
    }
    rx_arm();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != bt_uart) return;
    tx_tail = (uint16_t)((tx_tail + tx_chunk) % BT_TX_SIZE);
    tx_chunk = 0;
    tx_busy = 0;
    tx_kick();
}

/* Przepelnienie / blad ramki (np. szum przy laczeniu BT): HAL przerywa
 * odbior - kasujemy flagi i uruchamiamy go ponownie, inaczej robot
 * "gluchnie" do resetu. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != bt_uart) return;
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    if (huart->RxState == HAL_UART_STATE_READY) {
        rx_arm();
    }
    if (huart->gState == HAL_UART_STATE_READY && tx_busy) {
        /* nadawanie przerwane - wyslij fragment jeszcze raz */
        tx_busy = 0;
        tx_chunk = 0;
        tx_kick();
    }
}

void bt_send(const char *text)
{
    if (bt_uart == NULL) {
        return;
    }
    while (*text) {
        uint16_t next = (uint16_t)((tx_head + 1U) % BT_TX_SIZE);
        if (next == tx_tail) {
            break;              /* bufor pelny - gubimy, ale nie blokujemy */
        }
        tx_buf[tx_head] = (uint8_t)*text++;
        tx_head = next;
    }
    __disable_irq();
    tx_kick();
    __enable_irq();
}

static uint16_t tx_free(void)
{
    uint16_t used = (uint16_t)((tx_head + BT_TX_SIZE - tx_tail) % BT_TX_SIZE);
    return (uint16_t)(BT_TX_SIZE - 1U - used);
}

/* ---------------- formatowanie ---------------- */

static int fmt_float(char *out, size_t n, float v)
{
    long scaled = (long)(v * 10000.0f + (v >= 0.0f ? 0.5f : -0.5f));
    const char *sign = "";
    if (scaled < 0) {
        sign = "-";
        scaled = -scaled;
    }
    return snprintf(out, n, "%s%ld.%04ld", sign, scaled / 10000L, scaled % 10000L);
}

static int fmt_param(char *out, size_t n, const BtParam *p)
{
    uint8_t *base = (uint8_t *)line_follower_params();
    int len = snprintf(out, n, "%s=", p->key);
    if (len < 0 || (size_t)len >= n) return 0;
    if (p->is_float) {
        len += fmt_float(out + len, n - (size_t)len, *(float *)(base + p->offset));
    } else {
        len += snprintf(out + len, n - (size_t)len, "%ld", (long)*(int32_t *)(base + p->offset));
    }
    return len;
}

static void send_params(void)
{
    char out[200];
    int len = snprintf(out, sizeof(out), "P");
    for (uint8_t i = 0; i < BT_PARAM_COUNT && len < (int)sizeof(out) - 24; i++) {
        out[len++] = ' ';
        len += fmt_param(out + len, sizeof(out) - (size_t)len, &bt_params[i]);
    }
    snprintf(out + len, sizeof(out) - (size_t)len, "\r\n");
    bt_send(out);
}

static void send_status(void)
{
    char out[48];
    snprintf(out, sizeof(out), "ST %u %u %u\r\n",
             (unsigned)line_follower_get_state(),
             (unsigned)line_follower_cal_good_count(),
             (unsigned)line_follower_get_line_high());
    bt_send(out);
}

static void send_caldata(void)
{
    uint16_t mn[LF_SENSOR_COUNT], mx[LF_SENSOR_COUNT];
    LfCalInfo ci;
    char out[200];
    int len;

    line_follower_get_cal(mn, mx);
    line_follower_get_cal_info(&ci);
    len = snprintf(out, sizeof(out), "CD %u %u %u %u",
                   (unsigned)ci.ok, (unsigned)ci.good, (unsigned)ci.diag, (unsigned)ci.line_high);
    for (uint8_t i = 0; i < LF_SENSOR_COUNT && len < (int)sizeof(out) - 14; i++) {
        len += snprintf(out + len, sizeof(out) - (size_t)len, " %u %u", mn[i], mx[i]);
    }
    snprintf(out + len, sizeof(out) - (size_t)len, "\r\n");
    bt_send(out);
}

static void send_raw(void)
{
    uint16_t raw[LF_SENSOR_COUNT];
    char out[100];
    int len = snprintf(out, sizeof(out), "RAW");
    line_follower_get_raw(raw);
    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        len += snprintf(out + len, sizeof(out) - (size_t)len, " %u", raw[i]);
    }
    snprintf(out + len, sizeof(out) - (size_t)len, "\r\n");
    bt_send(out);
}

static void send_telemetry(void)
{
    static const char hex[] = "0123456789ABCDEF";
    uint16_t s[LF_SENSOR_COUNT];
    char bars[LF_SENSOR_COUNT + 1];
    char out[96];

    if (tx_free() < 80U) {
        return;   /* nie zapychaj lacza - pominij ramke */
    }
    line_follower_get_sensors(s);
    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        uint32_t v = ((uint32_t)s[i] * 15U + 500U) / 1000U;
        bars[i] = hex[v > 15U ? 15U : v];
    }
    bars[LF_SENSOR_COUNT] = '\0';

    snprintf(out, sizeof(out), "T %u %d %u %d %d %s %lu %u %u\r\n",
             (unsigned)line_follower_get_state(),
             line_follower_get_position(),
             line_follower_get_line_strength(),
             line_follower_get_left(),
             line_follower_get_right(),
             bars,
             (unsigned long)line_follower_get_run_ms(),
             (unsigned)line_follower_get_turn_state(),
             (unsigned)line_follower_get_last_maneuver());
    bt_send(out);
}

/* ---------------- parser ---------------- */

static void to_upper(char *s)
{
    for (; *s; s++) {
        if (*s >= 'a' && *s <= 'z') *s = (char)(*s - 'a' + 'A');
    }
}

static char *trim(char *s)
{
    char *e;
    while (*s == ' ' || *s == '\t') s++;
    e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t')) *--e = '\0';
    return s;
}

static uint8_t is_idle(void)
{
    return line_follower_get_state() == LF_STATE_IDLE;
}

static void do_save(void)
{
    save_pending = 0;
    bt_send(settings_save() ? "OK SAVE\r\n" : "ERR SAVE\r\n");
}

static void handle_assignment(char *key, char *value)
{
    char out[48];

    /* joystick "J=x,y" - wysylany ~20x/s, bez odpowiedzi (oszczedza lacze) */
    if (strcmp(key, "J") == 0) {
        char *end;
        long x = strtol(value, &end, 10);
        long y = (*end == ',') ? strtol(end + 1, NULL, 10) : 0;
        if (!line_follower_manual_drive((int32_t)x, (int32_t)y) && (x != 0 || y != 0)) {
            static uint32_t last_busy;
            if (HAL_GetTick() - last_busy > 1000U) {
                last_busy = HAL_GetTick();
                bt_send("ERR BUSY\r\n");
            }
        }
        return;
    }

    if (strcmp(key, "CLEAN") == 0) {
        char *end;
        long v = strtol(value, &end, 10);
        if (end == value || *end != '\0') {
            bt_send("ERR VAL\r\n");
        } else if (line_follower_clean_start((int32_t)v)) {
            snprintf(out, sizeof(out), "OK CLEAN=%ld\r\n", (long)line_follower_clean_pwm());
            bt_send(out);
        } else {
            bt_send("ERR BUSY\r\n");
        }
        return;
    }

    if (strcmp(key, "TELE") == 0) {
        tele_on = (atoi(value) != 0) ? 1U : 0U;
        bt_send(tele_on ? "OK TELE=1\r\n" : "OK TELE=0\r\n");
        return;
    }

    for (uint8_t i = 0; i < BT_PARAM_COUNT; i++) {
        const BtParam *p = &bt_params[i];
        if (strcmp(key, p->key) == 0) {
            uint8_t *base = (uint8_t *)line_follower_params();
            char *end = NULL;
            if (p->is_float) {
                /* "0,087" z polska klawiatura tez dziala */
                for (char *c = value; *c; c++) {
                    if (*c == ',') *c = '.';
                }
                float v = strtof(value, &end);
                if (end == value || *end != '\0') {
                    bt_send("ERR VAL\r\n");   /* zla liczba NIE zeruje nastawy */
                    return;
                }
                *(float *)(base + p->offset) = v;
            } else {
                long v = strtol(value, &end, 10);
                if (end == value || *end != '\0') {
                    bt_send("ERR VAL\r\n");
                    return;
                }
                *(int32_t *)(base + p->offset) = (int32_t)v;
            }
            line_follower_sanitize();
            line_follower_auto_limit();
            int len = snprintf(out, sizeof(out), "OK ");
            len += fmt_param(out + len, sizeof(out) - (size_t)len, p);
            snprintf(out + len, sizeof(out) - (size_t)len, "\r\n");
            bt_send(out);
            return;
        }
    }
    bt_send("ERR KEY\r\n");
}

static void handle_command(char *cmd)
{
    char *eq;

    cmd = trim(cmd);
    if (*cmd == '\0') return;
    to_upper(cmd);

    eq = strchr(cmd, '=');
    if (eq != NULL) {
        *eq = '\0';
        handle_assignment(trim(cmd), trim(eq + 1));
        return;
    }

    if (strcmp(cmd, "START") == 0) {
        line_follower_start();
        bt_send("OK START\r\n");
    } else if (strcmp(cmd, "STOP") == 0) {
        line_follower_stop();
        bt_send("OK STOP\r\n");
    } else if (strcmp(cmd, "CAL") == 0) {
        line_follower_cal_auto();
        bt_send("OK CAL\r\n");
    } else if (strcmp(cmd, "CALM") == 0) {
        line_follower_cal_manual_begin();
        bt_send("OK CALM\r\n");
    } else if (strcmp(cmd, "CALEND") == 0) {
        line_follower_cal_manual_end();
        bt_send("OK CALEND\r\n");
    } else if (strcmp(cmd, "CALGET") == 0) {
        send_caldata();
    } else if (strcmp(cmd, "SAVE") == 0) {
        if (is_idle()) {
            do_save();
        } else {
            save_pending = 1;   /* zapis spowalnia procesor - dopiero po zatrzymaniu */
            bt_send("OK SAVE LATER\r\n");
        }
    } else if (strcmp(cmd, "LOAD") == 0) {
        if (!is_idle()) {
            bt_send("ERR BUSY\r\n");
        } else {
            bt_send(settings_load() ? "OK LOAD\r\n" : "ERR LOAD\r\n");
            send_params();
            send_caldata();
        }
    } else if (strcmp(cmd, "DEFAULTS") == 0) {
        /* podlaczenie silnikow to sprzet, nie nastawa - zostaje; limit nalezy do kalibracji */
        LfParams *lp = line_follower_params();
        int32_t invl = lp->invl, invr = lp->invr, swap = lp->swap, limit = lp->limit;
        line_follower_set_defaults();
        lp->invl = invl;
        lp->invr = invr;
        lp->swap = swap;
        lp->limit = limit;
        bt_send("OK DEFAULTS\r\n");
        send_params();
    } else if (strcmp(cmd, "GET") == 0) {
        send_params();
        send_status();
    } else if (strcmp(cmd, "STATUS") == 0) {
        send_status();
    } else if (strcmp(cmd, "RAW") == 0) {
        send_raw();
    } else if (strcmp(cmd, "TESTL") == 0 || strcmp(cmd, "TESTR") == 0) {
        uint8_t right = (cmd[4] == 'R') ? 1U : 0U;
        if (line_follower_motor_test(right)) {
            bt_send(right ? "OK TESTR\r\n" : "OK TESTL\r\n");
        } else {
            bt_send("ERR BUSY\r\n");
        }
    } else if (strcmp(cmd, "CLEAN") == 0) {
        if (line_follower_clean_start(line_follower_clean_pwm())) {
            char out[24];
            snprintf(out, sizeof(out), "OK CLEAN=%ld\r\n", (long)line_follower_clean_pwm());
            bt_send(out);
        } else {
            bt_send("ERR BUSY\r\n");
        }
    } else if (strcmp(cmd, "PING") == 0) {
        bt_send("PONG\r\n");
    } else if (strcmp(cmd, "HELP") == 0) {
        bt_send("CMD START STOP CAL CALM CALEND CALGET SAVE LOAD DEFAULTS GET STATUS RAW PING TELE=0/1 "
                "TESTL TESTR CLEAN CLEAN=pwm J=x,y KP KI KD BASE MAX LIMIT MANSPD INVL INVR SWAP\r\n");
    } else {
        bt_send("ERR CMD\r\n");
    }
}

static void handle_line(char *l)
{
    char *start = l;
    for (char *p = l; ; p++) {
        if (*p == ';' || *p == '\0') {
            char end = *p;
            *p = '\0';
            handle_command(start);
            if (end == '\0') break;
            start = p + 1;
        }
    }
}

/* ---------------- API ---------------- */

void bluetooth_control_init(UART_HandleTypeDef *huart)
{
    bt_uart = huart;
    rx_head = rx_tail = 0;
    tx_head = tx_tail = 0;
    tx_busy = 0;
    tx_chunk = 0;
    line_len = 0;
    tele_on = 0;
    save_pending = 0;

    __HAL_UART_CLEAR_FLAG(bt_uart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    rx_arm();

    bt_send("\r\nBT READY\r\n");
}

void bluetooth_control_process(void)
{
    uint32_t now = HAL_GetTick();

    if (bt_uart == NULL) {
        return;
    }

    /* zabezpieczenie: gdyby odbior z jakiegos powodu stanal - uzbroj ponownie */
    __disable_irq();
    if (bt_uart->RxState == HAL_UART_STATE_READY) {
        rx_arm();
    }
    __enable_irq();

    while (rx_tail != rx_head) {
        char c = (char)rx_buf[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) % BT_RX_SIZE);
        last_rx_tick = now;

        if (c == '\n' || c == '\r') {
            if (line_len > 0) {
                line[line_len] = '\0';
                handle_line(line);
                line_len = 0;
            }
        } else if (line_len < BT_LINE_SIZE - 1U) {
            line[line_len++] = c;
        } else {
            line_len = 0;
            bt_send("ERR LONG\r\n");
        }
    }

    /* Polowa komendy (np. "KP=0.0" bez reszty) NIE jest wykonywana */
    if (line_len > 0 && (now - last_rx_tick) > BT_LINE_TIMEOUT) {
        line_len = 0;
    }

    LfEvent ev = line_follower_take_event();
    switch (ev) {
    case LF_EVENT_CAL_DONE: {
        LfCalInfo ci;
        char out[40];
        line_follower_get_cal_info(&ci);
        snprintf(out, sizeof(out), "EV CAL %u %u %u\r\n",
                 (unsigned)ci.ok, (unsigned)ci.good, (unsigned)ci.diag);
        bt_send(out);
        send_caldata();
        snprintf(out, sizeof(out), "P LIMIT=%ld\r\n", (long)line_follower_params()->limit);
        bt_send(out);
        if (ci.ok) {
            save_pending = 1;   /* udana kalibracja przetrwa wylaczenie robota */
        }
        break;
    }
    case LF_EVENT_LOST_STOP:
        bt_send("EV LOST\r\n");
        break;
    case LF_EVENT_CLEAN_DONE:
        bt_send("EV CLEAN END\r\n");
        break;
    default:
        break;
    }

    if (save_pending && is_idle()) {
        do_save();
    }

    if (tele_on && (now - last_tele_tick) >= BT_TELE_MS) {
        last_tele_tick = now;
        send_telemetry();
    }
}
