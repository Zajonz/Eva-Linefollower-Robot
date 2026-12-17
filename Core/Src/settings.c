#include "settings.h"

#include "line_follower.h"

#include <stddef.h>
#include <string.h>

#define SETTINGS_MAGIC    0x4C465331UL   /* "LFS1" */
#define SETTINGS_VERSION  8UL   /* 8: LIMIT i INERTIA w miejscu TURNSPD i BRAKE (reszta jak w 6 i 7) */

typedef struct {
    uint32_t magic;
    uint32_t version;
    LfParams params;
    uint16_t cal_min[LF_SENSOR_COUNT];
    uint16_t cal_max[LF_SENSOR_COUNT];
    uint32_t line_high;
    uint32_t crc;
} SettingsData;

/* poprzednia wersja (5) - zeby po wgraniu nowego programu nie stracic
 * PID-a, predkosci, podlaczenia silnikow i kalibracji */
typedef struct {
    float   kp, ki, kd;
    int32_t base, corr, maxspd, minspd, turnmin, turnerr, search, th, lost, ramp,
            dfilt, gap, loststop, calspd, manspd, invl, invr, swap, turnmem, turnspd, turnbrk;
} LfParamsV5;

typedef struct {
    uint32_t   magic;
    uint32_t   version;
    LfParamsV5 params;
    uint16_t   cal_min[LF_SENSOR_COUNT];
    uint16_t   cal_max[LF_SENSOR_COUNT];
    uint32_t   crc;
} SettingsDataV5;

/* rozmiar zaokraglony do 8 bajtow (programowanie double-word) */
#define SETTINGS_WORDS   ((sizeof(SettingsData) + 7U) / 8U)
typedef union {
    SettingsData d;
    uint64_t     dw[SETTINGS_WORDS];
} SettingsBlob;

/* STM32G474RE, 512 KB:
 *  - dual bank (DBANK=1, domyslnie): strona 2 KB, ostatnia = bank 2 strona 127 @ 0x0807F800
 *  - single bank (DBANK=0):          strona 4 KB, ostatnia = strona 127      @ 0x0807F000 */
static uint8_t flash_dual_bank(void)
{
    return (FLASH->OPTR & FLASH_OPTR_DBANK) ? 1U : 0U;
}

static uint32_t settings_addr(void)
{
    return flash_dual_bank() ? 0x0807F800UL : 0x0807F000UL;
}

static uint32_t fnv1a(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t h = 2166136261UL;
    for (uint32_t i = 0; i < len; i++) {
        h ^= p[i];
        h *= 16777619UL;
    }
    return h;
}

static uint8_t load_v5(const SettingsDataV5 *o)
{
    if (o->crc != fnv1a(o, offsetof(SettingsDataV5, crc))) {
        return 0;
    }
    LfParams *p = line_follower_params();
    line_follower_set_defaults();
    p->kp = o->params.kp;
    p->ki = o->params.ki;
    p->kd = o->params.kd;
    p->base = o->params.base;
    p->maxspd = o->params.maxspd;
    p->manspd = o->params.manspd;
    p->invl = o->params.invl;
    p->invr = o->params.invr;
    p->swap = o->params.swap;
    line_follower_sanitize();
    line_follower_set_cal(o->cal_min, o->cal_max, 1U);   /* stara wersja: linia zawsze "wysoka" */
    return 1;
}

uint8_t settings_load(void)
{
    SettingsBlob blob;
    const uint32_t addr = settings_addr();

    memcpy(&blob, (const void *)addr, sizeof(blob));
    if (blob.d.magic != SETTINGS_MAGIC) {
        return 0;
    }
    if (blob.d.version == 5UL) {
        SettingsDataV5 old;
        memcpy(&old, (const void *)addr, sizeof(old));
        return load_v5(&old);
    }
    if (blob.d.version != SETTINGS_VERSION && blob.d.version != 7UL && blob.d.version != 6UL) {
        return 0;
    }
    if (blob.d.crc != fnv1a(&blob.d, offsetof(SettingsData, crc))) {
        return 0;
    }

    LfParams old = *line_follower_params();
    *line_follower_params() = blob.d.params;
    if (blob.d.version != SETTINGS_VERSION) {
        /* w tych polach byly TURNSPD i BRAKE */
        line_follower_params()->limit = 0;   /* policzy sie z zapisanej kalibracji */
        line_follower_params()->inertia = old.inertia;
    }
    line_follower_sanitize();
    line_follower_set_cal(blob.d.cal_min, blob.d.cal_max, (uint8_t)(blob.d.line_high ? 1U : 0U));
    return 1;
}

uint8_t settings_save(void)
{
    SettingsBlob blob;
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0;
    uint32_t addr = settings_addr();
    uint8_t ok = 1;

    memset(&blob, 0xFF, sizeof(blob));
    blob.d.magic = SETTINGS_MAGIC;
    blob.d.version = SETTINGS_VERSION;
    blob.d.params = *line_follower_params();
    line_follower_get_cal(blob.d.cal_min, blob.d.cal_max);
    blob.d.line_high = line_follower_get_line_high();
    blob.d.crc = fnv1a(&blob.d, offsetof(SettingsData, crc));

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.NbPages = 1;
    erase.Page = 127;
    erase.Banks = flash_dual_bank() ? FLASH_BANK_2 : FLASH_BANK_1;

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        ok = 0;
    }

    for (uint32_t i = 0; ok && i < SETTINGS_WORDS; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i * 8U, blob.dw[i]) != HAL_OK) {
            ok = 0;
        }
    }

    HAL_FLASH_Lock();

    if (ok) {
        ok = (memcmp((const void *)addr, &blob, sizeof(blob)) == 0) ? 1U : 0U;
    }
    return ok;
}
