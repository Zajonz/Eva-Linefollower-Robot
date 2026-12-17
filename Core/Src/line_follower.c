#include "line_follower.h"

#include "motors.h"

#include <math.h>
#include <string.h>

#define LF_ADC_MAX          4095U
#define LF_NORM_MAX         1000
#define LF_HALF_SPAN        6500    /* pozycja -6500 .. +6500, + = linia po prawej (czujnik 14) */
#define LF_DT_RATIO         ((float)LF_PERIOD_MS / 5.0f)
#define LF_MS(ticks)        ((uint32_t)(ticks) * LF_PERIOD_MS)
#define LF_TICKS(ms)        ((uint32_t)(ms) / LF_PERIOD_MS)

/* --- czujniki --- */
#define CAL_MIN_RANGE       300U    /* czujnik bez takiego zakresu = nieskalibrowany */
#define CAL_MIN_GOOD        10U     /* ponizej = ostrzezenie "za malo czujnikow" */
#define LIMIT_SPAN          80      /* najmniejszy odstep limitu od tla i od linii w skali czujnika */
#define LIMIT_MIN_SEP       300     /* najmniejszy odstep tlo-linia (wszystkie czujniki) dla jednego limitu */
#define DEFAULT_WHITE       1500U   /* uzywane gdy brak kalibracji */
#define DEFAULT_BLACK       3500U
#define SENS_BG             150     /* tlo odejmowane przy liczeniu pozycji (skala 0..1000) */
#define SENS_BLACK          300     /* od tej wartosci czujnik "widzi linie" (= LIMIT w ADC) */
#define SENS_EDGE           500     /* krawedz linii = przejscie przez 50% */
#define LINE_W_INIT         2100    /* poczatkowa szerokosc linii (18 mm / 8.5 mm) */
#define LINE_W_MIN          800
#define LINE_W_MAX          3500
#define LINE_WIDER          700     /* pas szerszy o tyle = cos dochodzi do linii */
#define MERGE_SHIFT         300     /* srodek pasa skoczyl o tyle w bok = dolaczyla obca linia */
#define EDGE_TOL            400     /* krawedz "nasza", gdy tak blisko zapamietanej */
#define HOLD_MAX_MS         500U    /* najdluzej tyle jazdy na zapamietanej pozycji */
#define HOLD_CLEAN_MS       40U     /* linia czysta tyle czasu = obca linia odeszla */
#define LINE_WIDE           4       /* pas od tylu czujnikow = cos dochodzi do linii */
#define MAX_RUNS            7

/* --- jazda --- */
#define RAMP_MS             150U    /* lagodny start */
#define D_FILT              0.3f    /* filtr czlonu D */
#define GAP_MS              150U    /* przerwa w linii przy srodku - jedz prosto */
#define LOST_STOP_MS        2000U   /* tyle bez linii = stop */
#define SIDE_EXIT           3000    /* |pozycja| ponizej = linia zniknela przy srodku */
#define EDGE_EXIT           5000    /* |pozycja| powyzej = linia uciekla za krawedz */

/* --- zakrety 90 / skrzyzowania / odgalezienia ---
 * Poprzeczka = ciagly czarny pas szerszy niz linia, ktory od pozycji linii
 * sprzed wjazdu siega co najmniej 3 czujniki w bok. */
#define BAR_MIN_WIDTH       5
#define BAR_EXT10           30      /* 3.0 czujnika (w dziesiatych czesciach) */
#define BRANCH_EXT10        20      /* pas wystaje >= 2 czujniki w jedna strone = odgalezienie */
#define BRANCH_GAP          2       /* drugi pas najwyzej 2 czujniki obok = odgalezienie */
#define BRANCH_MEM_MS       250U    /* linia zniknie tyle po odgalezieniu = ostry zakret */
#define BAR_CONFIRM         2       /* tyle okresow z rzedu = poprzeczka pewna */
#define BAR_CLEAR           2       /* tyle okresow bez poprzeczki = minieta */
#define BAR_MAX_MS          400U    /* dluzej = duze czarne pole, wracaj do PID */
#define DECIDE_MS           10U     /* tyle bez linii prosto = zakret */
#define STRAIGHT_MS         12U     /* tyle z linia prosto = skrzyzowanie */
#define STRAIGHT_TOL        3000    /* linia za poprzeczka max tyle od pozycji sprzed niej */
#define PIVOT_DONE_POS      3000    /* obrot konczy sie gdy linia blizej srodka niz to */
#define PIVOT_MAX_MS        2000U
#define STRAIGHT_MEM_MS     120U    /* linia zniknie tyle po "prosto" = to byl ostry zakret */
#define BAR_GUARD_MS        60U     /* tyle po obrocie poprzeczka sie nie liczy (linia skosnie) */
#define GAP_GUARD_MS        250U    /* tyle po obrocie zgubienie linii to nie przerwa - szukaj */
#define TURN_MISS_MS        4U      /* po poprzeczce pusta listwa tyle = zakret */
#define BRAKE_PWM           999     /* hamowanie przed zakretem: pelny wsteczny */
#define BRAKE_MARGIN        20.0f   /* nad poprzeczka hamuj, gdy szybciej niz turn_pwm() o tyle */
/* Bezwladnosc robota (ms) - robot uczy sie jej sam na kazdym zakrecie 90:
 * cofnal sie na linie = hamowal za dlugo -> mniej; nie cofnal sie -> troche
 * wiecej. Z niej licza sie czas hamowania i predkosc na zakrecie. */
#define INERTIA_DEF         70.0f
#define INERTIA_MIN         30.0f
#define INERTIA_MAX         90.0f
#define LEARN_FAST          1.08f   /* do pierwszego cofniecia */
#define LEARN_SLOW          1.005f  /* potem */
#define LEARN_BACK          0.80f   /* cofnal sie na linie */
#define TURN_PWM_DEF        250.0f  /* predkosc na 90 przy INERTIA_DEF */
#define TURN_PWM_MIN        180.0f
#define TURN_PWM_MAX        400.0f
#define ROLL_MS             50U     /* linia tak szybko po hamowaniu = cofnal sie na nia */
#define ROLL_MAX_MS         200U    /* najdluzszy podjazd do przodu po cofnieciu */
/* --- autokalibracja --- */
#define AC_PRE_MS           60U     /* pomiar na stojaco */
#define AC_SPEED            170     /* poczatkowa predkosc obrotu */
#define AC_SPEED_MAX        420
#define AC_STALL_MS         200U    /* linia stoi w miejscu tyle = robot sie nie kreci, dodaj gazu */
#define AC_BLIND_MS         500U    /* linii nie widac tyle = tez dodaj gazu */
#define AC_BOOST            40
#define AC_SWEEPS           3       /* w prawo, w lewo, w prawo */
#define AC_SWEEP_MAX_MS     1500U
#define AC_EXIT_MS          8U      /* linii nie widac tyle po krawedzi = zeszla z listwy */
#define AC_OVERSHOOT_MS     30U     /* potem jeszcze chwila obrotu i nawrot */
#define AC_CENTER_MS        2500U   /* ustawianie na srodku linii - najdluzej */
#define AC_COARSE_POS       1500    /* zgrubny obrot konczy sie tak blisko srodka */
#define AC_CENTER_POS       600     /* wystarczajaco na srodku */
#define AC_CENTER_OK        2500    /* dalej = ostrzezenie NOT_CENTER */
#define AC_NUDGE_MS         16U     /* impuls dosuwajacy */
#define AC_SETTLE_MS        80U     /* pauza (hamowanie) po ruchu */
#define AC_DET_MIN          350     /* min. odchylka od mediany [ADC] = linia */
#define AC_LOW_CONTRAST     800U

/* --- jazda reczna --- */
#define MAN_TIMEOUT_MS      300U
#define MAN_TEST_MS         600U
#define MAN_TEST_SPEED      200

/* --- czyszczenie opon --- */
#define CLEAN_MAX_MS        60000U  /* najdluzej tyle, potem sam staje */
#define CLEAN_SLEW          1       /* PWM na okres (2 ms): 0 -> 150 w ~0,3 s */

static LfParams P;
static LfState  lf_state;
static LfEvent  lf_event;

/* kalibracja */
static uint16_t cal_min[LF_SENSOR_COUNT];
static uint16_t cal_max[LF_SENSOR_COUNT];
static uint16_t eff_min[LF_SENSOR_COUNT];
static uint16_t eff_max[LF_SENSOR_COUNT];
static uint8_t  cal_good;
static uint8_t  line_high = 1;       /* 1 = linia daje wyzszy odczyt niz tlo */
static uint32_t cal_sum[LF_SENSOR_COUNT];
static uint32_t cal_n;
static uint16_t cal_prev[LF_SENSOR_COUNT];
static uint16_t bak_min[LF_SENSOR_COUNT];
static uint16_t bak_max[LF_SENSOR_COUNT];
static uint8_t  bak_line_high;
static int32_t  bak_limit;
static LfCalInfo cal_info;

static uint16_t raw[LF_SENSOR_COUNT];
static uint16_t norm[LF_SENSOR_COUNT];

static int16_t  position;
static int16_t  last_position;
static int32_t  line_w = LINE_W_INIT;  /* zmierzona szerokosc linii (jednostki pozycji) */
static uint8_t  holding;               /* obca linia dolaczyla - pozycja od zapamietanej krawedzi */
static uint8_t  hold_blocked;
static int32_t  hold_pos;
static uint32_t hold_ticks;
static uint32_t hold_clean;
#ifdef LF_SIM
int32_t lf_dbg[8];   /* tylko symulacja na PC */
#endif
static uint16_t strength;
static int16_t  out_left;
static int16_t  out_right;

static float    integral;
static float    prev_err;
static float    d_filt;
static uint8_t  first_sample;
static uint32_t run_ticks;
static uint32_t lost_ticks;
static uint32_t lf_ticks;            /* licznik okresow petli (zawsze rosnie) */
static int8_t   search_dir;          /* kierunek szukania zamrozony w chwili zgubienia */
static uint8_t  gap_allowed;

/* odgalezienie widziane tuz przed zgubieniem linii */
static int8_t   branch_side;         /* -1 lewo, +1 prawo, 0 brak */
static uint32_t branch_tick;
static uint32_t branch_cross_tick;   /* kiedy ostatnio obca linia przeszla na druga strone */

/* maszyna stanow zakretow 90 / skrzyzowan */
static LfTurnState tr_state;
static LfManeuver  last_maneuver;
static uint32_t tr_ticks;
static int16_t  bar_ref;             /* pozycja linii tuz przed poprzeczka */
static uint8_t  bar_seen_l;
static uint8_t  bar_seen_r;
static int8_t   bar_first;           /* strona, ktora pojawila sie pierwsza */
static uint8_t  bar_confirm;
static uint8_t  bar_clear;
static uint32_t dec_seen;           /* DECIDE: ile okresow z rzedu widac linie prosto */
static uint32_t dec_miss;           /* ... i ile jej nie widac */
static int8_t   pivot_dir;
static int16_t  turn_ref;            /* gdzie byla linia tuz przed zakretem */
static uint8_t  rolled_back;         /* hamowal za dlugo - cofnal sie na linie */
static uint8_t  learning;            /* ten zakret poprawi INERTIA */
static float    learn_step = LEARN_FAST;
static float    v_est;               /* szacowana predkosc robota (PWM) - ile hamowac */
static int8_t   straight_side;       /* "prosto" przez jednostronna poprzeczke: jej strona */
static uint32_t straight_tick;
static uint32_t pivot_end_tick;      /* kiedy skonczyl sie ostatni obrot */

/* autokalibracja */
typedef enum { AC_PRE, AC_SWEEP, AC_OVER, AC_CENTER, AC_NUDGE, AC_SETTLE } AcPhase;
static AcPhase  ac_phase;
static uint32_t ac_ticks;
static uint8_t  ac_sweep;
static int8_t   ac_dir;              /* +1 obrot w prawo: linia ucieka w lewo (do czujnika 1) */
static int16_t  ac_speed;
static int8_t   ac_pol;              /* +1 linia wyzej niz tlo, -1 nizej, 0 jeszcze nie wiadomo */
static int16_t  ac_contrast;
static int8_t   ac_last_idx;
static uint32_t ac_stall;
static uint8_t  ac_seen_edge;
static uint32_t ac_absent;
static uint8_t  ac_found_any;
static uint32_t ac_center_ticks;
static int8_t   ac_prev_sign;
static int8_t   ac_nudge_dir;

/* jazda reczna */
static int16_t  man_left_target;
static int16_t  man_right_target;
static uint32_t man_ticks;
static uint32_t man_timeout_ms = MAN_TIMEOUT_MS;

/* czyszczenie opon */
static int16_t  clean_pwm = LF_CLEAN_PWM_DEF;
static uint32_t clean_ticks;

/* wynik analizy czujnikow w jednym okresie */
typedef struct {
    uint8_t found;     /* jest linia (najblizszy czarny pas) */
    int16_t pos;       /* jej pozycja -6500..6500 */
    uint8_t width;     /* szerokosc pasa w czujnikach */
    uint8_t bar_l;     /* poprzeczka w lewo */
    uint8_t bar_r;     /* poprzeczka w prawo */
} LfScan;

static inline int iabs(int v) { return (v < 0) ? -v : v; }

/* ======================================================================== */
/*  Silniki i czujniki                                                      */
/* ======================================================================== */

/* left/right sa "logiczne" (lewe/prawe kolo, + = do przodu). Tu dopiero
 * uwzgledniamy jak silniki sa fizycznie podlaczone (INVL/INVR/SWAP).
 * PWM 0 = DRV8245 w trybie PH/EN zwiera uzwojenie (hamowanie), wartosc
 * ujemna = ciag do tylu (hamowanie przeciwpradem). */
static void set_motors(int left, int right)
{
    int phys_left, phys_right;

    left = constrain(left, -999, 999);
    right = constrain(right, -999, 999);
    out_left = (int16_t)left;
    out_right = (int16_t)right;

    phys_left = P.swap ? right : left;
    phys_right = P.swap ? left : right;
    if (P.invl) phys_left = -phys_left;
    if (P.invr) phys_right = -phys_right;
    drive(phys_left, phys_right);
}

static void read_ordered(const volatile uint16_t adc1_data[11],
                         const volatile uint16_t adc2_data[3])
{
    raw[0]  = adc1_data[3];   /* SENSOR1  PA3  ADC1 rank 4 */
    raw[1]  = adc1_data[2];   /* SENSOR2  PA2  ADC1 rank 3 */
    raw[2]  = adc1_data[1];   /* SENSOR3  PA1  ADC1 rank 2 */
    raw[3]  = adc1_data[0];   /* SENSOR4  PA0  ADC1 rank 1 */
    raw[4]  = adc1_data[8];   /* SENSOR5  PC3  ADC1 rank 9 */
    raw[5]  = adc1_data[7];   /* SENSOR6  PC2  ADC1 rank 8 */
    raw[6]  = adc1_data[6];   /* SENSOR7  PC1  ADC1 rank 7 */
    raw[7]  = adc1_data[5];   /* SENSOR8  PC0  ADC1 rank 6 */
    raw[8]  = adc2_data[2];   /* SENSOR9  PF1  ADC2 rank 3 */
    raw[9]  = adc1_data[9];   /* SENSOR10 PF0  ADC1 rank 10 */
    raw[10] = adc2_data[0];   /* SENSOR11 PA6  ADC2 rank 1 */
    raw[11] = adc2_data[1];   /* SENSOR12 PA7  ADC2 rank 2 */
    raw[12] = adc1_data[4];   /* SENSOR13 PB14 ADC1 rank 5 */
    raw[13] = adc1_data[10];  /* SENSOR14 PB12 ADC1 rank 11 */
}

/* ======================================================================== */
/*  Kalibracja - dane                                                       */
/* ======================================================================== */

static void cal_reset(void)
{
    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        cal_min[i] = LF_ADC_MAX;
        cal_max[i] = 0;
        cal_sum[i] = 0;
    }
    cal_n = 0;
}

static void cal_backup(void)
{
    memcpy(bak_min, cal_min, sizeof(bak_min));
    memcpy(bak_max, cal_max, sizeof(bak_max));
    bak_line_high = line_high;
    bak_limit = P.limit;
}

static uint8_t cal_sensor_ok(uint8_t i)
{
    return (cal_max[i] > cal_min[i])
        && ((uint32_t)(cal_max[i] - cal_min[i]) >= CAL_MIN_RANGE);
}

/* Probka do kalibracji: srednia z dwoch kolejnych odczytow, zeby pojedynczy
 * szpilkowy odczyt ADC nie rozciagnal zakresu czujnika. */
static void cal_sample(void)
{
    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        uint16_t v = (cal_n == 0U) ? raw[i] : (uint16_t)((raw[i] + cal_prev[i] + 1U) / 2U);
        cal_prev[i] = raw[i];
        if (v < cal_min[i]) cal_min[i] = v;
        if (v > cal_max[i]) cal_max[i] = v;
        if (cal_n < 500000UL) cal_sum[i] += v;
    }
    if (cal_n < 500000UL) cal_n++;
}

/* Czujniki ze zbyt malym zakresem (np. stojace caly czas na bialym) NIE sa
 * normalizowane wlasnym zakresem - to wzmacnialo szum do pelnej skali.
 * Dostaja srednia z dobrze skalibrowanych czujnikow. */
static void cal_recompute(void)
{
    uint32_t sum_min = 0, sum_max = 0;
    uint8_t good = 0;

    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        if (cal_sensor_ok(i)) {
            sum_min += cal_min[i];
            sum_max += cal_max[i];
            good++;
        }
    }

    uint16_t fb_min = good ? (uint16_t)(sum_min / good) : DEFAULT_WHITE;
    uint16_t fb_max = good ? (uint16_t)(sum_max / good) : DEFAULT_BLACK;

    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        if (cal_sensor_ok(i)) {
            eff_min[i] = cal_min[i];
            eff_max[i] = cal_max[i];
        } else {
            eff_min[i] = fb_min;
            eff_max[i] = fb_max;
        }
    }
    cal_good = good;
}

/* Jeden limit dla wszystkich czujnikow z ostatniej kalibracji: tam, gdzie
 * srednio wypada 30% drogi od tla do linii, ale zawsze powyzej najgorszego
 * tla i ponizej najslabszej linii. 0 = czujniki za bardzo sie roznia, zeby
 * jeden limit zadzialal - wtedy kazdy ma wlasny (30% swojego zakresu). */
static int32_t cal_limit(void)
{
    int32_t bg = 0, ln = LF_ADC_MAX, sum = 0, n = 0;

    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        if (!cal_sensor_ok(i)) continue;
        /* linia niska: licz na odwroconej skali */
        int32_t b = line_high ? cal_min[i] : (int32_t)LF_ADC_MAX - cal_max[i];
        int32_t l = line_high ? cal_max[i] : (int32_t)LF_ADC_MAX - cal_min[i];
        if (b > bg) bg = b;
        if (l < ln) ln = l;
        sum += b + (l - b) * SENS_BLACK / LF_NORM_MAX;
        n++;
    }
    if (n == 0 || ln - bg < LIMIT_MIN_SEP) return 0;
    int32_t lim = constrain((int)(sum / n), (int)(bg + (ln - bg) / 4), (int)(bg + (ln - bg) * 3 / 5));
    return line_high ? lim : (int32_t)LF_ADC_MAX - lim;
}

static void cal_restore(void)
{
    memcpy(cal_min, bak_min, sizeof(cal_min));
    memcpy(cal_max, bak_max, sizeof(cal_max));
    line_high = bak_line_high;
    P.limit = bak_limit;
    cal_recompute();
}

/* Czy linia jest ciemniejsza czy jasniejsza od tla? Linia jest waska, wiec
 * kazdy czujnik przez wiekszosc czasu widzi tlo: jesli jego srednia lezy
 * blizej minimum, to tlo jest niskie, a linia wysoka. Glosuja wszystkie
 * dobre czujniki - odporne na rozne przesuniecia poszczegolnych czujnikow. */
static uint8_t cal_vote_line_high(uint8_t fallback, uint8_t *unsure)
{
    uint8_t hi = 0, lo = 0;

    if (cal_n > 0U) {
        for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
            if (!cal_sensor_ok(i)) continue;
            uint32_t mean = cal_sum[i] / cal_n;
            if ((mean - cal_min[i]) < (cal_max[i] - mean)) hi++;
            else lo++;
        }
    }
    if (hi >= 3U && hi >= 2U * lo) return 1;
    if (lo >= 3U && lo >= 2U * hi) return 0;
    *unsure = 1;
    return fallback;
}

/* koniec zbierania danych: polaryzacja, zakresy, ocena */
static void cal_evaluate(int8_t pol_hint)
{
    uint8_t unsure = 0;
    uint8_t fallback = (pol_hint > 0) ? 1U : ((pol_hint < 0) ? 0U : bak_line_high);
    uint32_t range_sum = 0;

    line_high = cal_vote_line_high(fallback, &unsure);
    if (unsure) cal_info.diag |= LF_CAL_POL_UNSURE;
    cal_recompute();
    P.limit = cal_limit();

    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        if (cal_sensor_ok(i)) range_sum += (uint32_t)(cal_max[i] - cal_min[i]);
    }
    if (cal_good > 0U && (range_sum / cal_good) < AC_LOW_CONTRAST) {
        cal_info.diag |= LF_CAL_LOW_CONTRAST;
    }
    if (cal_good < CAL_MIN_GOOD) {
        cal_info.diag |= LF_CAL_FEW;
    }
    cal_info.good = cal_good;
}

static void cal_finish(uint8_t accept)
{
    if (!accept) {
        cal_restore();   /* nieudana - robot jezdzi dalej na poprzedniej */
    }
    cal_info.ok = accept;
    cal_info.line_high = line_high;
    set_motors(0, 0);
    lf_state = LF_STATE_IDLE;
    lf_event = LF_EVENT_CAL_DONE;
}

/* Odczyt -> 0 (tlo) .. 1000 (linia). LIMIT (jeden dla wszystkich) wypada
 * zawsze na SENS_BLACK, wiec "czujnik widzi linie" = odczyt za limitem;
 * zakres z kalibracji sluzy tylko do dokladnej pozycji miedzy czujnikami. */
static uint16_t normalize(uint8_t i)
{
    int32_t v = raw[i], lo = eff_min[i], hi = eff_max[i], lim = P.limit;

    if (!line_high) {
        /* linia niska: odwroc skale */
        int32_t t = lo;
        v = (int32_t)LF_ADC_MAX - v;
        lo = (int32_t)LF_ADC_MAX - hi;
        hi = (int32_t)LF_ADC_MAX - t;
        lim = (int32_t)LF_ADC_MAX - lim;
    }
    if (P.limit <= 0) lim = lo + (hi - lo) * SENS_BLACK / LF_NORM_MAX;
    if (lo > lim - LIMIT_SPAN) lo = lim - LIMIT_SPAN;
    if (hi < lim + LIMIT_SPAN) hi = lim + LIMIT_SPAN;

    if (v <= lo) return 0;
    if (v >= hi) return LF_NORM_MAX;
    if (v < lim) return (uint16_t)((v - lo) * SENS_BLACK / (lim - lo));
    return (uint16_t)(SENS_BLACK + (v - lim) * (LF_NORM_MAX - SENS_BLACK) / (hi - lim));
}

static inline int32_t sensor_weight(int32_t i)
{
    return i * 1000 - LF_HALF_SPAN;
}

/* Krawedzie pasa [l..r]: miejsce, gdzie odczyt przechodzi przez 50%
 * (interpolacja miedzy czujnikami), w jednostkach pozycji.
 * Zwraca 0, gdy krawedz jest za koncem listwy. */
static uint8_t edge_left(int8_t l, int8_t r, int32_t *e)
{
    for (int8_t j = l; j <= r; j++) {
        if (norm[j] >= SENS_EDGE) {
            if (j == 0) return 0;
            int32_t a = norm[j - 1], b = norm[j];
            *e = sensor_weight(j - 1) + ((SENS_EDGE - a) * 1000) / (b - a);
            return 1;
        }
    }
    return 0;
}

static uint8_t edge_right(int8_t l, int8_t r, int32_t *e)
{
    for (int8_t j = r; j >= l; j--) {
        if (norm[j] >= SENS_EDGE) {
            if (j == LF_SENSOR_COUNT - 1) return 0;
            int32_t a = norm[j + 1], b = norm[j];
            *e = sensor_weight(j) + ((b - SENS_EDGE) * 1000) / (b - a);
            return 1;
        }
    }
    return 0;
}

/* ======================================================================== */
/*  Analiza czujnikow                                                       */
/* ======================================================================== */

/* Czy poszerzenie wyglada na dolaczenie obcej linii z JEDNEJ strony:
 * jedna krawedz pasa zostala tam, gdzie byla krawedz naszej linii, druga
 * odskoczyla. Linia widziana skosnie (robot ustawiony pod katem, np. zaraz
 * po obrocie) poszerza sie w obie strony - wtedy NIE zamrazaj pozycji,
 * bo robot przestalby reagowac na linie. Krawedz za koncem listwy (k=0)
 * liczy sie jako "odskoczyla". */
static uint8_t hold_edge_ok(uint8_t kl, uint8_t kr, int32_t el, int32_t er, int32_t ref)
{
    int32_t half = line_w / 2;
    uint8_t ml = kl && (iabs((int)(el - (ref - half))) <= EDGE_TOL);
    uint8_t mr = kr && (iabs((int)(er - (ref + half))) <= EDGE_TOL);
    return (uint8_t)(ml != mr);
}

/* Dzieli listwe na ciagle czarne pasy, wybiera pas najblizszy pozycji ref
 * (odporne na znaczniki boczne i druga linie), liczy pozycje i sprawdza,
 * czy ten pas jest poprzeczka / odgalezieniem. */
static LfScan scan_line(int16_t ref, uint8_t allow_hold)
{
    LfScan s = {0};
    uint16_t peak = 0;
    int8_t run_l[MAX_RUNS], run_r[MAX_RUNS];
    uint8_t runs = 0;

    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        norm[i] = normalize(i);
        if (norm[i] > peak) peak = norm[i];
    }
    strength = peak;
    if (peak < SENS_BLACK) {
        holding = 0;
        return s;
    }

    /* ciagle pasy; pojedynczy szarszy czujnik w srodku pasa nie dzieli go */
    for (int8_t i = 0; i < LF_SENSOR_COUNT && runs < MAX_RUNS; ) {
        if (norm[i] < SENS_BLACK) { i++; continue; }
        int8_t l = i, r = i;
        while (r + 1 < LF_SENSOR_COUNT) {
            if (norm[r + 1] >= SENS_BLACK) {
                r++;
            } else if ((r + 2 < LF_SENSOR_COUNT) && (norm[r + 2] >= SENS_BLACK)
                       && (norm[r + 1] >= SENS_BLACK / 2)) {
                r += 2;
            } else {
                break;
            }
        }
        run_l[runs] = l;
        run_r[runs] = r;
        runs++;
        i = (int8_t)(r + 1);
    }
    if (runs == 0) return s;

    /* najblizszy pas do ref (w dziesiatych czesciach czujnika) */
    int32_t ref10 = ((int32_t)ref + LF_HALF_SPAN) / 100;
    uint8_t best = 0;
    int32_t best_d = 0x7FFFFFFF;
    for (uint8_t k = 0; k < runs; k++) {
        int32_t d = 0;
        if (ref10 < run_l[k] * 10) d = run_l[k] * 10 - ref10;
        else if (ref10 > run_r[k] * 10) d = ref10 - run_r[k] * 10;
        if (d < best_d) {
            best_d = d;
            best = k;
        }
    }
    int8_t l = run_l[best];
    int8_t r = run_r[best];
    int32_t c10 = ref10;
    if (c10 < l * 10) c10 = l * 10;
    if (c10 > r * 10) c10 = r * 10;
    s.width = (uint8_t)(r - l + 1);

    /* pozycja: srodek ciezkosci pasa (+1 czujnik z boku dla precyzji) */
    int32_t wsum = 0, sum = 0;
    for (int8_t j = (int8_t)(l - 1); j <= r + 1; j++) {
        if (j < 0 || j >= LF_SENSOR_COUNT) continue;
        int32_t v = (int32_t)norm[j] - SENS_BG;
        if (v <= 0) continue;
        wsum += v * sensor_weight(j);
        sum += v;
    }
    if (sum <= 0) return s;
    int32_t pos = wsum / sum;

    /* Pas szerszy niz linia: z boku dochodzi druga linia (skrzyzowanie
     * skosne, petla, odgalezienie). Srodek pasa "pojechalby" za nia, wiec
     * pozycja liczona jest od tej krawedzi, ktora zostala tam, gdzie byla
     * nasza linia. Gdy obca linia zakrywa nasza w calosci - trzymaj pozycje. */
    int32_t el = 0, er = 0;
    uint8_t kl = edge_left(l, r, &el);
    uint8_t kr = edge_right(l, r, &er);
    uint8_t wide = (kl && kr) ? (uint8_t)((er - el) > line_w + LINE_WIDER)
                              : (uint8_t)(s.width >= LINE_WIDE);
    /* Nagle poszerzenie z jednej strony = dolaczyla obca linia.
     * (Linia widziana skosnie na luku poszerza sie symetrycznie.) */
    if (!allow_hold) {
        holding = 0;
    } else if (wide && !holding && !hold_blocked && iabs((int)(pos - ref)) > MERGE_SHIFT
               && hold_edge_ok(kl, kr, el, er, ref)) {
        holding = 1;
        hold_pos = ref;
        hold_ticks = 0;
        hold_clean = 0;
    }
    if (holding) {
        int32_t half = line_w / 2;
        uint8_t ml = kl && (iabs((int)(el - (hold_pos - half))) <= EDGE_TOL);
        uint8_t mr = kr && (iabs((int)(er - (hold_pos + half))) <= EDGE_TOL);
        if (!wide && ml && mr) {
            /* obca linia odeszla (albo pokrywa sie z nasza) - zwolnij dopiero,
             * gdy linia jest czysta przez dluzsza chwile */
            pos = hold_pos;
            if (++hold_clean >= LF_TICKS(HOLD_CLEAN_MS)) holding = 0;
        } else if (!wide && !ml && !mr) {
            holding = 0;               /* zwykla linia, tylko gdzie indziej (robot skrecal) */
        } else {
            hold_clean = 0;
            if (ml != mr) {
                /* jedna krawedz zostala na miejscu - to nasza linia; zapamietana
                 * pozycja podaza za nia powoli (krawedz obcej linii, ktora sie
                 * przesuwa, szybko wyjdzie poza tolerancje) */
                pos = ml ? (el + half) : (er - half);
                hold_pos += (pos - hold_pos) / 16;
            } else {
                pos = hold_pos;        /* nasza linia zakryta - trzymaj kurs */
            }
            if (++hold_ticks > LF_TICKS(HOLD_MAX_MS)) {
                holding = 0;
                hold_blocked = 1;
            }
        }
    }
    if (!wide && !holding) {
        hold_blocked = 0;
        if (kl && kr && runs == 1) {
            int32_t w = er - el;
            if (w >= LINE_W_MIN && w <= LINE_W_MAX) line_w += (w - line_w) / 32;
        }
    }

#ifdef LF_SIM
    lf_dbg[0] = l; lf_dbg[1] = r; lf_dbg[2] = kl ? el : 99999; lf_dbg[3] = kr ? er : 99999;
    lf_dbg[4] = wide | (holding << 1); lf_dbg[5] = ref; lf_dbg[6] = line_w; lf_dbg[7] = runs;
#endif
    s.found = 1;
    s.pos = (int16_t)constrain((int)pos, -LF_HALF_SPAN, LF_HALF_SPAN);

    if (s.width >= BAR_MIN_WIDTH) {
        s.bar_l = ((ref10 - l * 10) >= BAR_EXT10) ? 1U : 0U;
        s.bar_r = ((r * 10 - ref10) >= BAR_EXT10) ? 1U : 0U;
    }

    /* odgalezienie: z ktorej strony cos dochodzi do linii */
    int8_t side = 0;
    if (s.bar_l != s.bar_r) {
        side = s.bar_l ? -1 : 1;
    } else if (!s.bar_l && s.width >= LINE_WIDE) {
        int32_t xl = c10 - l * 10, xr = r * 10 - c10;
        if (xl >= BRANCH_EXT10 && xr <= 10) side = -1;
        else if (xr >= BRANCH_EXT10 && xl <= 10) side = 1;
    }
    if (side == 0 && runs > 1) {
        uint8_t near_l = 0, near_r = 0;
        for (uint8_t k = 0; k < runs; k++) {
            if (k == best) continue;
            if (run_r[k] < l && (l - run_r[k]) <= BRANCH_GAP + 1) near_l = 1;
            if (run_l[k] > r && (run_l[k] - r) <= BRANCH_GAP + 1) near_r = 1;
        }
        if (near_l != near_r) side = near_l ? -1 : 1;
    }
    if (side != 0) {
        if (branch_side == -side && LF_MS(lf_ticks - branch_tick) <= BRANCH_MEM_MS) {
            /* obca linia przeszla na druga strone - to skrzyzowanie, nie zakret */
            branch_side = 0;
            branch_cross_tick = lf_ticks;
        } else if (LF_MS(lf_ticks - branch_cross_tick) > BRANCH_MEM_MS) {
            branch_side = side;
            branch_tick = lf_ticks;
        }
    }
    return s;
}

/* analiza + aktualizacja pozycji (bezczynnosc, kalibracja, jazda reczna) */
static uint8_t scan_and_track(void)
{
    LfScan s = scan_line(last_position, 0);
    if (s.found) {
        position = s.pos;
        last_position = s.pos;
    }
    return s.found;
}

/* ======================================================================== */
/*  Jazda po linii                                                          */
/* ======================================================================== */

static int base_speed(void)
{
    int b = (P.base < P.maxspd) ? (int)P.base : (int)P.maxspd;
    uint32_t ms = LF_MS(run_ticks);
    return (ms < RAMP_MS) ? (int)((uint32_t)b * ms / RAMP_MS) : b;
}

/* Predkosc wjazdu w zakret 90, obrotu i szukania linii. Droga hamowania
 * rosnie jak predkosc^2 * bezwladnosc, wiec dla stalej drogi predkosc
 * maleje z pierwiastkiem bezwladnosci. */
static int turn_pwm(void)
{
    float p = TURN_PWM_DEF * sqrtf(INERTIA_DEF / P.inertia);
    if (p < TURN_PWM_MIN) p = TURN_PWM_MIN;
    if (p > TURN_PWM_MAX) p = TURN_PWM_MAX;
    return (p < (float)P.maxspd) ? (int)p : (int)P.maxspd;
}

/* wynik hamowania przed zakretem 90 */
static void brake_learn(uint8_t too_long)
{
    if (!learning) return;
    learning = 0;
    if (too_long) learn_step = LEARN_SLOW;
    P.inertia *= too_long ? LEARN_BACK : learn_step;
    if (P.inertia < INERTIA_MIN) P.inertia = INERTIA_MIN;
    if (P.inertia > INERTIA_MAX) P.inertia = INERTIA_MAX;
}

/* Po zakrecie listwa jest pusta, a nowa linia wchodzi od strony obrotu.
 * Linia tam, gdzie byla przed zakretem = robot cofnal sie na nia. */
static uint8_t line_back(void)
{
    int8_t c = (int8_t)((turn_ref + LF_HALF_SPAN + 500) / 1000);
    for (int8_t i = (int8_t)(c - 1); i <= c + 1; i++) {
        if (i >= 0 && i < LF_SENSOR_COUNT && norm[i] >= SENS_BLACK) return 1;
    }
    return 0;
}

static void drive_straight(void)
{
    int b = base_speed();
    set_motors(b, b);
}

/* nad poprzeczka. Dochodzi z JEDNEJ strony = prawie na pewno zakret 90:
 * wsteczny od razu, az zostanie turn_pwm(). Skrzyzowanie (obie strony): pelna
 * predkosc. */
static void drive_bar(void)
{
    int b = base_speed();
    if (bar_seen_l != bar_seen_r) {
        int tp = turn_pwm();
        if (b > tp) b = tp;
        if (v_est > (float)tp + BRAKE_MARGIN) b = -BRAKE_PWM;
    }
    set_motors(b, b);
}

static void pid_drive(int16_t pos)
{
    float err = (float)pos;
    int m = (int)P.maxspd;

    position = pos;
    last_position = pos;
    lost_ticks = 0;

    if (first_sample) {
        prev_err = err;
        d_filt = 0.0f;
        first_sample = 0;
    }

    float d_raw = (err - prev_err) / LF_DT_RATIO;
    prev_err = err;
    d_filt = D_FILT * d_filt + (1.0f - D_FILT) * d_raw;

    if (P.ki > 0.0f) {
        float lim = (float)m / P.ki;
        integral += err * LF_DT_RATIO;
        if (integral > lim) integral = lim;
        if (integral < -lim) integral = -lim;
    } else {
        integral = 0.0f;
    }

    float c = P.kp * err + P.ki * integral + P.kd * d_filt;
    if (c > 2000.0f) c = 2000.0f;
    if (c < -2000.0f) c = -2000.0f;

    /* Priorytet skretu: MAX ogranicza tylko jazde do PRZODU. Gdy kolo
     * zewnetrzne go przekroczy, oba sa przesuwane w dol, a kolo wewnetrzne
     * kreci sie do tylu bez ograniczen (az do -999) - tym robot hamuje. */
    int left = base_speed() + (int)c;
    int right = base_speed() - (int)c;
    if (left > m) { right -= left - m; left = m; }
    if (right > m) { left -= right - m; right = m; }
    set_motors(left, right);
}

/* linia zniknela bez wykrytej poprzeczki (np. ostry luk, przerwa) */
static void lost_drive(void)
{
    uint32_t lost_ms;

    lost_ticks++;
    lost_ms = LF_MS(lost_ticks);
    integral = 0.0f;
    first_sample = 1;   /* po odzyskaniu linii brak "kopniecia" czlonu D */

    if (lost_ms >= LOST_STOP_MS) {
        line_follower_stop();
        lf_event = LF_EVENT_LOST_STOP;
        return;
    }

    if (lost_ticks == 1) {
        /* decyzja zapada RAZ, w chwili zgubienia linii */
        search_dir = (last_position >= 0) ? 1 : -1;
        /* zaraz po obrocie zgubienie linii przy srodku to nie przerwa w linii,
         * tylko robot przekrecil sie przez nia - szukaj od razu */
        gap_allowed = (iabs(last_position) < SIDE_EXIT
                       && LF_MS(lf_ticks - pivot_end_tick) >= GAP_GUARD_MS) ? 1U : 0U;
    }

    if (gap_allowed && (lost_ms < GAP_MS)) {
        drive_straight();   /* przerwa w linii przy srodku - jedz prosto */
        return;
    }

    /* szukanie: kolo zewnetrzne do przodu, wewnetrzne do tylu */
    int outer = turn_pwm();
    int inner = -outer / 2;
    if (search_dir > 0) {
        set_motors(outer, inner);
    } else {
        set_motors(inner, outer);
    }
}

static void tr_enter(LfTurnState st)
{
    tr_state = st;
    tr_ticks = 0;
}

static void pivot_step(void)
{
    int p = turn_pwm();
    set_motors(pivot_dir * p, -pivot_dir * p);
}

/* dir: -1 lewo, +1 prawo. Pelny wsteczny na oba kola, az robot (wg v_est)
 * stanie, potem obrot w miejscu, az linia wejdzie pod listwe.
 * learn: zwykly zakret 90 - z niego robot uczy sie hamowania. */
static void start_pivot(int8_t dir, uint8_t learn)
{
    pivot_dir = dir;
    last_maneuver = (dir < 0) ? LF_MANEUVER_LEFT : LF_MANEUVER_RIGHT;
    turn_ref = (tr_state == LF_TR_NONE) ? last_position : bar_ref;
    /* linia, ktorej szukamy, wejdzie od strony obrotu */
    last_position = (int16_t)(dir * LF_HALF_SPAN);
    integral = 0.0f;
    first_sample = 1;
    branch_side = 0;
    straight_side = 0;
    bar_confirm = 0;
    rolled_back = 0;
    learning = learn;
    if (v_est > 0.0f) {
        tr_enter(LF_TR_BRAKE);
        set_motors(-BRAKE_PWM, -BRAKE_PWM);
    } else {
        tr_enter((dir < 0) ? LF_TR_PIVOT_L : LF_TR_PIVOT_R);
        pivot_step();
    }
}

static uint8_t branch_recent(void)
{
    return (branch_side != 0) && (LF_MS(lf_ticks - branch_tick) <= BRANCH_MEM_MS);
}

/* strona zakretu po poprzeczce */
static int8_t bar_turn_dir(void)
{
    if (bar_seen_l && !bar_seen_r) return -1;
    if (bar_seen_r && !bar_seen_l) return 1;
    if (bar_first != 0) return bar_first;
    return (bar_ref >= 0) ? 1 : -1;
}

/*
 * ZAKRET 90 / SKRZYZOWANIE / PETLA
 *  1. NONE:   zwykly PID. Gdy przez 2 okresy widac poprzeczke -> BAR.
 *             Linia znika zaraz po odgalezieniu (ostry zakret bez pelnej
 *             poprzeczki) -> od razu hamowanie i obrot w strone odgalezienia.
 *  2. BAR:    jedz prosto, zbieraj po ktorej stronie byla poprzeczka. Tylko
 *             z jednej strony = pewnie zakret: wsteczny, az zostanie turn_pwm().
 *             Listwa pusta -> zakret. Poprzeczka zniknela, a linia jest -> DECIDE.
 *  3. DECIDE: jest linia blisko pozycji sprzed poprzeczki -> skrzyzowanie
 *             (takze skosne, w petli): prosto. Brak linii -> zakret.
 *  4. BRAKE:  pelny wsteczny, az robot stanie. Cofnal sie na linie -
 *             podjezdza do przodu.
 *  5. PIVOT:  obrot w miejscu, az linia wejdzie pod srodek listwy.
 */
static void run_control(void)
{
    LfScan s;

    run_ticks++;
    tr_ticks++;
    /* szacowana predkosc robota: silnik o bezwladnosci INERTIA ms */
    v_est += (0.5f * (float)(out_left + out_right) - v_est) * (float)LF_PERIOD_MS / P.inertia;

    int16_t ref = (tr_state == LF_TR_BAR || tr_state == LF_TR_DECIDE) ? bar_ref : last_position;
    s = scan_line(ref, (uint8_t)(tr_state <= LF_TR_DECIDE));
    uint8_t bar = s.bar_l || s.bar_r;

    switch (tr_state) {
    case LF_TR_NONE:
    default:
        if (bar && LF_MS(lf_ticks - pivot_end_tick) < BAR_GUARD_MS) {
            /* zaraz po obrocie robot jest jeszcze skosnie do linii i linia
             * wyglada na szersza - to nie poprzeczka, jedz dalej PID */
            bar = 0;
        }
        if (bar) {
            if (++bar_confirm >= BAR_CONFIRM) {
                bar_ref = last_position;
                bar_seen_l = s.bar_l;
                bar_seen_r = s.bar_r;
                bar_first = (s.bar_l && !s.bar_r) ? -1 : ((s.bar_r && !s.bar_l) ? 1 : 0);
                bar_clear = 0;
                dec_miss = 0;
                tr_enter(LF_TR_BAR);
            }
            /* nad poprzeczka pozycja jest bez sensu - trzymaj kurs */
            drive_straight();
            return;
        }
        bar_confirm = 0;
        if (s.found) {
            pid_drive(s.pos);
            return;
        }
        if (lost_ticks == 0 && iabs(last_position) < EDGE_EXIT) {
            if (branch_recent()) {
                /* linia zniknela tuz po odgalezieniu - ostry zakret, nie przerwa */
                start_pivot(branch_side, 0U);
                return;
            }
            if (straight_side != 0 && LF_MS(lf_ticks - straight_tick) <= STRAIGHT_MEM_MS) {
                /* "prosto" przez jednostronna poprzeczke, a linia zaraz sie
                 * konczy: to byl wierzcholek ostrego zakretu (zbiegajace sie
                 * linie), skrecaj od razu w strone poprzeczki */
                start_pivot(straight_side, 0U);
                return;
            }
        }
        lost_drive();
        return;

    case LF_TR_BAR:
        bar_seen_l |= s.bar_l;
        bar_seen_r |= s.bar_r;
        if (bar_first == 0) {
            if (s.bar_l && !s.bar_r) bar_first = -1;
            else if (s.bar_r && !s.bar_l) bar_first = 1;
        }
        if (!s.found) {
            /* poprzeczka minela, a na calej listwie pusto - to zakret */
            if (++dec_miss >= LF_TICKS(TURN_MISS_MS)) {
                start_pivot(bar_turn_dir(), s.found ? 0U : 1U);
                return;
            }
        } else if (!bar) {
            dec_miss = 0;
            if (++bar_clear >= BAR_CLEAR) {
                dec_seen = 0;
                tr_enter(LF_TR_DECIDE);
            }
        } else {
            dec_miss = 0;
            bar_clear = 0;
        }
        if (tr_state == LF_TR_BAR && LF_MS(tr_ticks) > BAR_MAX_MS) {
            /* bardzo dlugie czarne pole lub dlugie skosne skrzyzowanie - zwykla jazda */
            bar_confirm = 0;
            first_sample = 1;
            tr_enter(LF_TR_NONE);
        }
        drive_bar();
        return;

    case LF_TR_DECIDE:
        if (bar) {
            /* znowu poprzeczka (skosne skrzyzowanie przechodzi powoli) */
            bar_seen_l |= s.bar_l;
            bar_seen_r |= s.bar_r;
            bar_clear = 0;
            dec_miss = 0;
            tr_enter(LF_TR_BAR);
            drive_bar();
            return;
        }
        if (s.found && iabs((int)s.pos - bar_ref) <= STRAIGHT_TOL) {
            /* Linia za poprzeczka. Przy ostrym zakrecie (> 90) odgalezienie
             * dochodzi do linii PRZED narozem i przez chwile widac jeszcze
             * koncowke - prosto dopiero, gdy linia ciagnie sie dalej. */
            dec_miss = 0;
            if (++dec_seen >= LF_TICKS(STRAIGHT_MS)) {
                /* skrzyzowanie / odgalezienie: prosto */
                last_maneuver = LF_MANEUVER_STRAIGHT;
                straight_side = (bar_seen_l && !bar_seen_r) ? -1 : ((bar_seen_r && !bar_seen_l) ? 1 : 0);
                straight_tick = lf_ticks;
                bar_confirm = 0;
                first_sample = 1;
                last_position = bar_ref;
                tr_enter(LF_TR_NONE);
                pid_drive(s.pos);
                return;
            }
            drive_bar();
            return;
        }
        dec_seen = 0;
        if (++dec_miss < LF_TICKS(s.found ? DECIDE_MS : TURN_MISS_MS)) {
            drive_bar();
            return;
        }
        start_pivot(bar_turn_dir(), s.found ? 0U : 1U);
        return;

    case LF_TR_BRAKE:
        if (!s.found && !rolled_back && v_est > 0.0f) {
            set_motors(-BRAKE_PWM, -BRAKE_PWM);
            return;
        }
        if (s.found && LF_MS(tr_ticks) < ROLL_MAX_MS) {
            /* znowu widac linie = za dlugo hamowal i cofnal sie na nia:
             * podjedz z powrotem, dopiero potem obrot */
            rolled_back = 1;
            brake_learn(1U);
            set_motors(turn_pwm(), turn_pwm());
            return;
        }
        tr_enter((pivot_dir < 0) ? LF_TR_PIVOT_L : LF_TR_PIVOT_R);
        pivot_step();
        return;

    case LF_TR_PIVOT_L:
    case LF_TR_PIVOT_R:
        if (s.found && !rolled_back && LF_MS(tr_ticks) < ROLL_MS) {
            /* linia od razu na poczatku obrotu = cofnal sie na nia */
            rolled_back = 1;
            if (line_back()) brake_learn(1U);
            learning = 0;   /* sam brzeg listwy moze byc juz nowa linia */
            tr_enter(LF_TR_BRAKE);
            set_motors(turn_pwm(), turn_pwm());
            return;
        }
        if (!rolled_back && LF_MS(tr_ticks) >= ROLL_MS) brake_learn(0U);
        if (s.found && !bar && s.width < BAR_MIN_WIDTH && iabs(s.pos) < PIVOT_DONE_POS) {
            /* linia pod srodkiem - dalej zwykly PID */
            first_sample = 1;
            pivot_end_tick = lf_ticks;
            tr_enter(LF_TR_NONE);
            pid_drive(s.pos);
            return;
        }
        if (LF_MS(tr_ticks) > PIVOT_MAX_MS) {
            /* nie znalazl - oddaj zwyklemu szukaniu (w te sama strone) */
            lost_ticks = 0;
            tr_enter(LF_TR_NONE);
            lost_drive();
            return;
        }
        pivot_step();
        return;
    }
}

/* ======================================================================== */
/*  Autokalibracja                                                          */
/* ======================================================================== */

/* Gdzie jest linia BEZ kalibracji. Zwraca indeks czujnika albo -1.
 *  - na stojaco (i dopoki nie wiadomo, czy linia jest ciemna czy jasna):
 *    mediana 14 czujnikow to tlo (linia zaslania najwyzej kilka), linia =
 *    czujnik najbardziej odstajacy od mediany;
 *  - w trakcie obrotu: odchylka kazdego czujnika od JEGO WLASNEGO tla
 *    (min albo max zebrany do tej pory) - czujniki moga miec bardzo rozne
 *    tlo, zwlaszcza przy jasnej linii na ciemnym podlozu. */
static int8_t ac_detect(void)
{
    int32_t best = 0, th, med = 0;
    int8_t idx = -1;
    uint8_t own_bg = (ac_phase != AC_PRE) && (ac_pol != 0) && (cal_n > 0U);

    if (!own_bg) {
        uint16_t s[LF_SENSOR_COUNT];
        memcpy(s, raw, sizeof(s));
        for (uint8_t i = 1; i < LF_SENSOR_COUNT; i++) {
            uint16_t v = s[i];
            int8_t j = (int8_t)(i - 1);
            while (j >= 0 && s[j] > v) {
                s[j + 1] = s[j];
                j--;
            }
            s[j + 1] = v;
        }
        med = ((int32_t)s[LF_SENSOR_COUNT / 2 - 1] + s[LF_SENSOR_COUNT / 2]) / 2;
    }

    for (uint8_t i = 0; i < LF_SENSOR_COUNT; i++) {
        int32_t d;
        if (own_bg) {
            int32_t bg = (ac_pol > 0) ? (int32_t)cal_min[i] : (int32_t)cal_max[i];
            d = ac_pol * ((int32_t)raw[i] - bg);
        } else {
            d = (int32_t)raw[i] - med;
            if (ac_pol < 0 || (ac_pol == 0 && d < 0)) d = -d;
        }
        if (d > best) {
            best = d;
            idx = (int8_t)i;
        }
    }
    if (best > ac_contrast) ac_contrast = (int16_t)((best > 4095) ? 4095 : best);
    th = ac_contrast / 3;
    if (th < AC_DET_MIN) th = AC_DET_MIN;
    if (best < th) return -1;
    if (ac_pol == 0) {
        ac_pol = ((int32_t)raw[idx] > med) ? 1 : -1;
    }
    return idx;
}

static void ac_begin_sweep(int8_t dir)
{
    ac_phase = AC_SWEEP;
    ac_ticks = 0;
    ac_dir = dir;
    ac_seen_edge = 0;
    ac_absent = 0;
    ac_stall = 0;
}

static void ac_end_sweeps(void)
{
    if (!ac_found_any) {
        cal_info.diag |= LF_CAL_NO_LINE;
    }
    cal_evaluate(ac_pol);
    if (!ac_found_any || cal_good < 4U) {
        cal_finish(0);
        return;
    }
    /* linia zeszla za krawedz, w ktora uciekala */
    last_position = (int16_t)((ac_dir > 0) ? -LF_HALF_SPAN : LF_HALF_SPAN);
    ac_phase = AC_CENTER;
    ac_ticks = 0;
    ac_center_ticks = 0;
    ac_prev_sign = 0;
}

static void ac_complete(void)
{
    uint8_t accept = (cal_info.diag & (LF_CAL_NO_LINE | LF_CAL_FEW | LF_CAL_ABORT)) ? 0U : 1U;
    cal_finish(accept);
}

/*
 * AUTOKALIBRACJA (w petli zamknietej, nie na czas):
 *  PRE:    60 ms na stojaco - gdzie jest linia, czy jest ciemna czy jasna.
 *  SWEEP:  obrot w miejscu, az linia przejdzie przez cala listwe i zejdzie
 *          z krawedzi; potem nawrot. 3 przejazdy: prawo, lewo, prawo.
 *          Gdy robot sie nie kreci (slaba bateria, ciezki robot) - wiecej gazu.
 *  CENTER: obrot z powrotem, az linia bedzie pod srodkiem listwy.
 *  Na koniec ocena; nieudana kalibracja przywraca poprzednia.
 */
static void cal_auto_step(void)
{
    int8_t idx;

    ac_ticks++;

    if (ac_phase >= AC_CENTER) {
        /* ustawienie na srodku linii - juz na nowej kalibracji */
        uint8_t found = scan_and_track();
        int ap = iabs(position);
        int8_t sign = (position < 0) ? -1 : 1;
        int dir = (last_position < 0) ? -1 : 1;   /* linia z lewej -> obrot w lewo */

        ac_center_ticks++;
        switch (ac_phase) {
        case AC_CENTER:
        default:
            /* zgrubnie: obrot do linii, stop gdy blisko srodka albo gdy przeskoczyla */
            if ((found && (ap <= AC_COARSE_POS || (ac_prev_sign != 0 && sign != ac_prev_sign)))
                || LF_MS(ac_center_ticks) >= AC_CENTER_MS) {
                set_motors(0, 0);
                ac_phase = AC_SETTLE;
                ac_ticks = 0;
                return;
            }
            if (found) ac_prev_sign = sign;
            set_motors(dir * ac_speed, -dir * ac_speed);
            return;

        case AC_NUDGE:
            /* krotki impuls pelna predkoscia obrotu (wolniej robot moze stac w miejscu) */
            if (LF_MS(ac_ticks) >= AC_NUDGE_MS) {
                set_motors(0, 0);
                ac_phase = AC_SETTLE;
                ac_ticks = 0;
                return;
            }
            set_motors(ac_nudge_dir * ac_speed, -ac_nudge_dir * ac_speed);
            return;

        case AC_SETTLE:
            set_motors(0, 0);   /* hamowanie */
            if (LF_MS(ac_ticks) < AC_SETTLE_MS) return;
            if (found && ap <= AC_CENTER_POS) {
                ac_complete();
                return;
            }
            if (!found || LF_MS(ac_center_ticks) >= AC_CENTER_MS) {
                if (!found || ap > AC_CENTER_OK) cal_info.diag |= LF_CAL_NOT_CENTER;
                ac_complete();
                return;
            }
            ac_nudge_dir = (int8_t)dir;
            ac_phase = AC_NUDGE;
            ac_ticks = 0;
            return;
        }
    }

    idx = ac_detect();
    cal_sample();
    scan_and_track();   /* podglad czujnikow w aplikacji (stara kalibracja) */

    if (idx >= 0) {
        ac_found_any = 1;
    }
#ifdef LF_SIM
    lf_dbg[0] = ac_phase; lf_dbg[1] = ac_sweep; lf_dbg[2] = ac_dir; lf_dbg[3] = ac_speed;
    lf_dbg[4] = idx; lf_dbg[5] = (int32_t)ac_absent; lf_dbg[6] = ac_seen_edge; lf_dbg[7] = ac_pol * 10000 + ac_contrast;
#endif

    if (ac_phase == AC_PRE) {
        set_motors(0, 0);
        if (LF_MS(ac_ticks) >= AC_PRE_MS) {
            ac_begin_sweep(+1);
        }
        return;
    }

    /* SWEEP / OVER */
    if (idx >= 0) {
        if ((ac_dir > 0 && idx <= 1) || (ac_dir < 0 && idx >= LF_SENSOR_COUNT - 2)) {
            ac_seen_edge = 1;
        }
        ac_absent = 0;
    } else {
        ac_absent++;
    }

    /* robot sie nie kreci? linia stoi w miejscu albo dlugo jej nie widac */
    if (idx != ac_last_idx) {
        ac_last_idx = idx;
        ac_stall = 0;
    } else if (++ac_stall >= LF_TICKS((idx >= 0) ? AC_STALL_MS : AC_BLIND_MS)) {
        ac_stall = 0;
        if (ac_speed < AC_SPEED_MAX) ac_speed += AC_BOOST;
    }

    if (ac_phase == AC_SWEEP) {
        if (ac_seen_edge && LF_MS(ac_absent) >= AC_EXIT_MS) {
            ac_phase = AC_OVER;
            ac_ticks = 0;
        } else if (LF_MS(ac_ticks) >= AC_SWEEP_MAX_MS) {
            if (ac_found_any) cal_info.diag |= LF_CAL_TIMEOUT;
            ac_end_sweeps();
            return;
        }
    } else if (LF_MS(ac_ticks) >= AC_OVERSHOOT_MS) {
        if (++ac_sweep >= AC_SWEEPS) {
            ac_end_sweeps();
            return;
        }
        ac_begin_sweep((int8_t)-ac_dir);
    }
    set_motors(ac_dir * ac_speed, -ac_dir * ac_speed);
}

/* ======================================================================== */
/*  Jazda reczna                                                            */
/* ======================================================================== */

static void manual_step(void)
{
    man_ticks++;
    scan_and_track();   /* podglad czujnikow dalej dziala */

    if (LF_MS(man_ticks) > man_timeout_ms) {
        /* brak komend z telefonu - stop (hamowanie) */
        set_motors(0, 0);
        lf_state = LF_STATE_IDLE;
        return;
    }
    set_motors(man_left_target, man_right_target);
}

uint8_t line_follower_manual_drive(int32_t x, int32_t y)
{
    int32_t l, r, m;

    if (lf_state != LF_STATE_IDLE && lf_state != LF_STATE_MANUAL) {
        return 0;
    }
    x = constrain(x, -100, 100);
    y = constrain(y, -100, 100);

    l = y + x;
    r = y - x;
    m = (l < 0 ? -l : l);
    if ((r < 0 ? -r : r) > m) m = (r < 0 ? -r : r);
    if (m > 100) {
        l = l * 100 / m;
        r = r * 100 / m;
    }

    man_left_target = (int16_t)(l * P.manspd / 100);
    man_right_target = (int16_t)(r * P.manspd / 100);
    man_ticks = 0;
    man_timeout_ms = MAN_TIMEOUT_MS;
    lf_state = LF_STATE_MANUAL;
    return 1;
}

uint8_t line_follower_motor_test(uint8_t side)
{
    if (lf_state != LF_STATE_IDLE && lf_state != LF_STATE_MANUAL) {
        return 0;
    }
    man_left_target = (side == 0U) ? MAN_TEST_SPEED : 0;
    man_right_target = (side == 0U) ? 0 : MAN_TEST_SPEED;
    man_ticks = 0;
    man_timeout_ms = MAN_TEST_MS;
    lf_state = LF_STATE_MANUAL;
    return 1;
}

/* ======================================================================== */
/*  Czyszczenie opon                                                        */
/* ======================================================================== */

/* lagodne dojscie do zadanej predkosci (zmiana kierunku przez zero) */
static int clean_ramp(int cur, int tgt)
{
    if (cur < tgt) return (cur + CLEAN_SLEW < tgt) ? cur + CLEAN_SLEW : tgt;
    if (cur > tgt) return (cur - CLEAN_SLEW * 4 > tgt) ? cur - CLEAN_SLEW * 4 : tgt;
    return tgt;
}

static void clean_step(void)
{
    clean_ticks++;
    scan_and_track();   /* podglad czujnikow dalej dziala */

    if (LF_MS(clean_ticks) > CLEAN_MAX_MS) {
        set_motors(0, 0);
        lf_state = LF_STATE_IDLE;
        lf_event = LF_EVENT_CLEAN_DONE;
        return;
    }
    set_motors(clean_ramp(out_left, clean_pwm), clean_ramp(out_right, clean_pwm));
}

uint8_t line_follower_clean_start(int32_t pwm)
{
    if (lf_state != LF_STATE_IDLE && lf_state != LF_STATE_MANUAL && lf_state != LF_STATE_CLEAN) {
        return 0;
    }
    clean_pwm = (int16_t)constrain(pwm, LF_CLEAN_PWM_MIN, LF_CLEAN_PWM_MAX);
    clean_ticks = 0;
    tr_state = LF_TR_NONE;
    lf_state = LF_STATE_CLEAN;
    return 1;
}

int32_t line_follower_clean_pwm(void)
{
    return clean_pwm;
}

/* ======================================================================== */
/*  API                                                                     */
/* ======================================================================== */

void line_follower_set_defaults(void)
{
    P.kp = 0.087f;
    P.ki = 0.0f;
    P.kd = 0.30f;
    P.base = 275;
    P.maxspd = 500;
    P.limit = 0;
    P.inertia = INERTIA_DEF;
    P.manspd = 400;
    P.invl = 0;
    P.invr = 0;
    P.swap = 0;
}

void line_follower_sanitize(void)
{
    if (!(P.kp >= 0.0f && P.kp <= 10.0f)) P.kp = 0.0f;
    if (!(P.ki >= 0.0f && P.ki <= 10.0f)) P.ki = 0.0f;
    if (!(P.kd >= 0.0f && P.kd <= 100.0f)) P.kd = 0.0f;
    P.maxspd  = constrain(P.maxspd, 50, 999);
    P.base    = constrain(P.base, 0, 999);
    P.limit   = constrain(P.limit, 0, (int)LF_ADC_MAX);
    if (!(P.inertia >= INERTIA_MIN && P.inertia <= INERTIA_MAX)) P.inertia = INERTIA_DEF;
    P.manspd  = constrain(P.manspd, 0, 999);
    P.invl    = P.invl ? 1 : 0;
    P.invr    = P.invr ? 1 : 0;
    P.swap    = P.swap ? 1 : 0;
}

void line_follower_init(void)
{
    line_follower_set_defaults();
    line_high = 1;
    cal_reset();
    cal_recompute();
    cal_backup();
    memset(&cal_info, 0, sizeof(cal_info));
    cal_info.line_high = line_high;
    lf_state = LF_STATE_IDLE;
    lf_event = LF_EVENT_NONE;
    tr_state = LF_TR_NONE;
    learn_step = LEARN_FAST;
    last_maneuver = LF_MANEUVER_NONE;
    position = 0;
    last_position = 0;
    line_w = LINE_W_INIT;
    holding = 0;
    hold_blocked = 0;
    hold_ticks = 0;
    strength = 0;
    integral = 0.0f;
    first_sample = 1;
    set_motors(0, 0);
}

LfParams *line_follower_params(void)
{
    return &P;
}

void line_follower_update(const volatile uint16_t adc1_data[11],
                          const volatile uint16_t adc2_data[3])
{
    read_ordered(adc1_data, adc2_data);
    lf_ticks++;

    switch (lf_state) {
    case LF_STATE_RUN:
        run_control();
        break;
    case LF_STATE_CAL_AUTO:
        cal_auto_step();
        break;
    case LF_STATE_MANUAL:
        manual_step();
        break;
    case LF_STATE_CLEAN:
        clean_step();
        break;
    case LF_STATE_CAL_MANUAL:
        cal_sample();
        scan_and_track();
        set_motors(0, 0);
        break;
    case LF_STATE_IDLE:
    default:
        scan_and_track();   /* podglad czujnikow w aplikacji */
        set_motors(0, 0);
        break;
    }
}

static void manual_cal_finish(void)
{
    cal_evaluate(0);
    /* recznie wystarczy kilka czujnikow; < 4 = na pewno nie przejechal nad linia */
    cal_finish((cal_info.good >= 4U) ? 1U : 0U);
}

/* START/STOP/CAL w trakcie kalibracji: reczna sie konczy, auto przerywa */
static void end_calibration_if_active(void)
{
    if (lf_state == LF_STATE_CAL_MANUAL) {
        manual_cal_finish();
    } else if (lf_state == LF_STATE_CAL_AUTO) {
        cal_info.diag |= LF_CAL_ABORT;
        cal_finish(0);
    }
}

void line_follower_start(void)
{
    end_calibration_if_active();
    integral = 0.0f;
    d_filt = 0.0f;
    first_sample = 1;
    run_ticks = 0;
    lost_ticks = 0;
    search_dir = 0;
    gap_allowed = 0;
    branch_side = 0;
    straight_side = 0;
    pivot_end_tick = lf_ticks - LF_TICKS(1000U);
    v_est = 0.0f;
    branch_cross_tick = lf_ticks - LF_TICKS(BRANCH_MEM_MS) - 1U;
    bar_confirm = 0;
    holding = 0;
    hold_blocked = 0;
    tr_state = LF_TR_NONE;
    last_maneuver = LF_MANEUVER_NONE;
    lf_state = LF_STATE_RUN;
}

void line_follower_stop(void)
{
    end_calibration_if_active();
    lf_state = LF_STATE_IDLE;
    tr_state = LF_TR_NONE;
    integral = 0.0f;
    set_motors(0, 0);
}

static void cal_begin(LfState st)
{
    if (lf_state == LF_STATE_CAL_AUTO || lf_state == LF_STATE_CAL_MANUAL) {
        cal_restore();   /* kopia zapasowa juz jest - wroc do niej */
    } else {
        cal_backup();
    }
    cal_reset();
    memset(&cal_info, 0, sizeof(cal_info));
    tr_state = LF_TR_NONE;
    set_motors(0, 0);
    lf_state = st;
}

void line_follower_cal_auto(void)
{
    cal_begin(LF_STATE_CAL_AUTO);
    ac_phase = AC_PRE;
    ac_ticks = 0;
    ac_sweep = 0;
    ac_dir = 1;
    ac_speed = AC_SPEED;
    ac_pol = 0;
    ac_contrast = 0;
    ac_last_idx = -2;
    ac_stall = 0;
    ac_found_any = 0;
}

void line_follower_cal_manual_begin(void)
{
    cal_begin(LF_STATE_CAL_MANUAL);
}

void line_follower_cal_manual_end(void)
{
    if (lf_state == LF_STATE_CAL_MANUAL) {
        manual_cal_finish();
    }
}

void line_follower_get_cal(uint16_t min[LF_SENSOR_COUNT], uint16_t max[LF_SENSOR_COUNT])
{
    memcpy(min, cal_min, sizeof(cal_min));
    memcpy(max, cal_max, sizeof(cal_max));
}

void line_follower_auto_limit(void)
{
    if (P.limit <= 0) P.limit = cal_limit();
}

void line_follower_set_cal(const uint16_t min[LF_SENSOR_COUNT], const uint16_t max[LF_SENSOR_COUNT],
                           uint8_t high)
{
    memcpy(cal_min, min, sizeof(cal_min));
    memcpy(cal_max, max, sizeof(cal_max));
    line_high = high ? 1U : 0U;
    cal_recompute();
    line_follower_auto_limit();
    cal_backup();
    memset(&cal_info, 0, sizeof(cal_info));
    cal_info.ok = (cal_good >= 4U) ? 1U : 0U;
    cal_info.good = cal_good;
    cal_info.line_high = line_high;
}

void line_follower_get_cal_info(LfCalInfo *info)
{
    *info = cal_info;
}

uint8_t     line_follower_cal_good_count(void)    { return cal_good; }
uint8_t     line_follower_get_line_high(void)     { return line_high; }
LfState     line_follower_get_state(void)         { return lf_state; }
int16_t     line_follower_get_position(void)      { return position; }
uint16_t    line_follower_get_line_strength(void) { return strength; }
int16_t     line_follower_get_left(void)          { return out_left; }
int16_t     line_follower_get_right(void)         { return out_right; }
uint32_t    line_follower_get_run_ms(void)        { return LF_MS(run_ticks); }
LfTurnState line_follower_get_turn_state(void)
{
    return (lf_state == LF_STATE_RUN) ? tr_state : LF_TR_NONE;
}
LfManeuver  line_follower_get_last_maneuver(void) { return last_maneuver; }

LfEvent line_follower_take_event(void)
{
    LfEvent e = lf_event;
    lf_event = LF_EVENT_NONE;
    return e;
}

void line_follower_get_sensors(uint16_t out[LF_SENSOR_COUNT])
{
    memcpy(out, norm, sizeof(norm));
}

void line_follower_get_raw(uint16_t out[LF_SENSOR_COUNT])
{
    memcpy(out, raw, sizeof(raw));
}
