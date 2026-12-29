#include "tusb.h"
#include "pico/time.h"
#include "hardware/adc.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <ctype.h>
#include <math.h>
#include "hardware/flash.h"

extern char usb_serial_str[17];
void led_set(bool on);
bool led_get(void);
void settings_load(void);
void settings_save(void);

#define NO_DATA_TIMEOUT_MS 300
#define MAX_POINTS 10000 // максимум точек в :MEAS? N
#define MAX_CYCLES 1000  // максимум периодов
#define TX_BUF_SZ 2048   // порция передачи (потоковая генерация)
#define AMP_MAX 5.0f
#define PI_F 3.14159265358979f
#define ERQ_DEPTH 8                                                  // глубина очереди ошибок SCPI
#define TEMP_REFRESH_MS 500                                          // минимальный интервал свежих замеров :SYST:TEMP?
#define SET_MAGIC 0x53435049u                                        // "SCPI" — маркер валидного блока
#define SET_VERSION 1u                                               // инкрементировать при смене полей
#define SET_FLASH_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE) // последний сектор

typedef enum
{
    WAVE_SIN,
    WAVE_RAMP,
    WAVE_SQU,
    WAVE_PWM
} wave_t;

static const char *wave_name[] = {"SIN", "RAMP", "SQU", "PWM"};

static wave_t wave = WAVE_SIN;
static float wave_offset = 0.0f;
static float pwm_duty = 50.0f; // скважность PWM; применяется только при SHAP PWM
static float amp = 1.0f;
static uint32_t wave_cycles = 1; // по умолчанию 1 период

// ---------------- Сохранение настроек во flash ----------------

typedef struct
{
    uint32_t magic;
    uint16_t version;
    int32_t wave;
    float amp;
    float offset;
    float duty;
    uint32_t cycles;
    uint32_t checksum;
} settings_t;

// FNV-1a по всем байтам, кроме самого поля checksum
static uint32_t set_checksum(const settings_t *s)
{
    const uint8_t *p = (const uint8_t *)s;
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < offsetof(settings_t, checksum); i++)
    {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

static bool set_valid(const settings_t *s)
{
    if (s->magic != SET_MAGIC || s->version != SET_VERSION)
        return false;
    if (s->checksum != set_checksum(s))
        return false;
    // Санитарная проверка полей: защита от полусбитого flash
    if (s->wave < WAVE_SIN || s->wave > WAVE_PWM)
        return false;
    if (!(s->amp >= 0.0f && s->amp <= AMP_MAX))
        return false;
    if (!(s->offset >= -AMP_MAX && s->offset <= AMP_MAX))
        return false;
    if (!(s->duty >= 0.0f && s->duty <= 100.0f))
        return false;
    if (s->cycles < 1 || s->cycles > MAX_CYCLES)
        return false;
    return true;
}

void settings_load(void)
{
    const settings_t *s = (const settings_t *)(XIP_BASE + SET_FLASH_OFFSET);
    if (!set_valid(s))
        return; // пустой или битый блок — остаются значения по умолчанию
    wave = (wave_t)s->wave;
    amp = s->amp;
    wave_offset = s->offset;
    pwm_duty = s->duty;
    wave_cycles = s->cycles;
}

void settings_save(void)
{
    settings_t s;
    s.magic = SET_MAGIC;
    s.version = SET_VERSION;
    s.wave = (int32_t)wave;
    s.amp = amp;
    s.offset = wave_offset;
    s.duty = pwm_duty;
    s.cycles = wave_cycles;
    s.checksum = set_checksum(&s);

    uint8_t buf[256] = {0}; // запись выравнивается на страницу 256 байт
    memcpy(buf, &s, sizeof(s));
    flash_range_erase(SET_FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(SET_FLASH_OFFSET, buf, sizeof(buf));
}

// ---------------- Очередь ошибок SCPI (:SYST:ERR?) ----------------

typedef struct
{
    int16_t code;
    const char *msg;
} scpi_err_t;

static scpi_err_t err_q[ERQ_DEPTH];
static uint8_t err_head, err_count;
static bool err_overflow; // флаг переполнения очереди (-350)

static void push_err(int16_t code, const char *msg)
{
    if (err_count == ERQ_DEPTH)
    {
        err_overflow = true; // очередь полна — отдаст -350 при опустошении
        return;
    }
    err_q[(err_head + err_count) % ERQ_DEPTH] = (scpi_err_t){code, msg};
    err_count++;
}

static scpi_err_t pop_err(void)
{
    if (err_overflow)
    {
        err_overflow = false;
        return (scpi_err_t){-350, "Queue overflow"};
    }
    if (err_count == 0)
        return (scpi_err_t){0, "No error"};
    scpi_err_t e = err_q[err_head];
    err_head = (err_head + 1) % ERQ_DEPTH;
    err_count--;
    return e;
}

// ---------------- Текущий ответ: короткий текст или поток точек ----------------

typedef enum
{
    RESP_NONE,
    RESP_TEXT,
    RESP_WAVE
} resp_kind_t;

static resp_kind_t resp_kind = RESP_NONE;

static char text_buf[128];
static size_t text_len, text_sent;
static char tx_buf[TX_BUF_SZ];
static size_t wave_total, wave_sent;
static float wave_step; // cycles / N

static char cmd_buf[128];
static size_t cmd_len;
static bool rd_pending;
static uint32_t rd_deadline, rd_max_len;

static usbtmc_response_capabilities_t const capabilities = {
    .USBTMC_status = USBTMC_STATUS_SUCCESS,
    .bcdUSBTMC = USBTMC_VERSION,
    .bmIntfcCapabilities = {.listenOnly = 0, .talkOnly = 0, .supportsIndicatorPulse = 0},
    .bmDevCapabilities = {.canEndBulkInOnTermChar = 0},
};

usbtmc_response_capabilities_t const *tud_usbtmc_get_capabilities_cb(void)
{
    return &capabilities;
}

static uint32_t now_ms(void) { return to_ms_since_boot(get_absolute_time()); }
// ---------------- Внутренний датчик температуры RP2040 ----------------

static float temp_cache;
static uint32_t temp_last_ms;
static bool temp_valid; // кэш пуст до первого запроса

// Усреднение 16 отсчётов подавляет шум ADC (~1-2 LSB при шаге ~3.4 LSB/°C)
static float mcu_temp_c(void)
{
    adc_init();
    adc_set_temp_sensor_enabled(true);
    adc_select_input(4); // вход 4 = встроенный датчик температуры

    uint32_t acc = 0;
    for (int i = 0; i < 16; i++)
        acc += adc_read();

    float v = (float)acc / 16.0f * 3.3f / 4096.0f; // средний код -> вольты
    return 27.0f - (v - 0.706f) / 0.001721f;
}
// Троттлинг: свежий замер не чаще TEMP_REFRESH_MS, между ними — кэш
static float mcu_temp_throttled(void)
{
    uint32_t now = now_ms();
    if (!temp_valid || (int32_t)(now - temp_last_ms) >= TEMP_REFRESH_MS)
    {
        temp_cache = mcu_temp_c();
        temp_last_ms = now;
        temp_valid = true;
    }
    return temp_cache;
}

static void set_text(const char *s)
{
    text_len = strlen(s);
    if (text_len > sizeof(text_buf))
        text_len = sizeof(text_buf);
    memcpy(text_buf, s, text_len);
    text_sent = 0;
    resp_kind = RESP_TEXT;
}

// Форматирование значения в милливольтах: разделитель ',' между точками потока
static int fmt_val(char *dst, size_t cap, float v, bool comma)
{
    int mv = (int)lroundf(v * 1000.0f);
    bool neg = (mv < 0);
    if (neg)
        mv = -mv;
    return snprintf(dst, cap, "%s%s%d.%03d",
                    comma ? "," : "", neg ? "-" : "", mv / 1000, mv % 1000);
}

// SCPI-ответ: со знаком и тремя знаками после точки
static const char *fmt_scpi(float v)
{
    static char buf[16];
    int mv = (int)lroundf(v * 1000.0f);
    const char *sign = (mv < 0) ? "-" : "+";
    if (mv < 0)
        mv = -mv;
    snprintf(buf, sizeof(buf), "%s%d.%03d", sign, mv / 1000, mv % 1000);
    return buf;
}

static float wave_value(size_t i)
{
    float x = (float)i * wave_step;
    float t = x - floorf(x);
    float v;
    switch (wave)
    {
    case WAVE_RAMP:
        v = amp * (2.0f * t - 1.0f);
        break;
    case WAVE_SQU:
        v = (t < 0.5f) ? amp : -amp;
        break;
    case WAVE_PWM:
        v = (t < pwm_duty / 100.0f) ? amp : -amp;
        break;
    default:
        v = amp * sinf(2.0f * PI_F * t);
        break;
    }
    return v + wave_offset;
}

// Сформировать и отдать очередную порцию ответа
static bool send_chunk(void)
{
    if (rd_max_len == 0 || resp_kind == RESP_NONE)
        return false;

    size_t cap = rd_max_len;
    if (cap > sizeof(tx_buf))
        cap = sizeof(tx_buf);
    cap -= 1; // резерв 1 байт под завершающий '\n'

    size_t len = 0;
    bool eom = false;

    if (resp_kind == RESP_TEXT)
    {
        if (text_sent >= text_len)
            return false;
        len = text_len - text_sent;
        if (len > cap)
            len = cap;
        memcpy(tx_buf, &text_buf[text_sent], len);
        text_sent += len;
        eom = (text_sent >= text_len);
    }
    else
    { // RESP_WAVE — генерируем на лету
        if (wave_sent >= wave_total)
            return false;
        while (wave_sent < wave_total)
        {
            int k = fmt_val(&tx_buf[len], cap - len, wave_value(wave_sent), wave_sent != 0);
            if (k < 0 || (size_t)k >= cap - len)
                break; // не влезло — уйдёт в след. порции
            len += (size_t)k;
            wave_sent++;
        }
        if (len == 0)
            return false;
        if (wave_sent >= wave_total)
        {
            tx_buf[len++] = '\n';
            eom = true;
        }
    }

    return tud_usbtmc_transmit_dev_msg_data(tx_buf, len, eom, false);
}

// ---------------- Числовой парсер ----------------

// SCPI-число: только '.' как десятичный разделитель (запятая — ошибка синтаксиса)
static float parse_float(const char *s, const char **end)
{
    const char *p = s;
    while (*p == ' ' || *p == '\t')
        p++;
    float sign = 1.0f;
    if (*p == '-')
    {
        sign = -1.0f;
        p++;
    }
    else if (*p == '+')
        p++;
    float value = 0.0f;
    bool has_digits = false;
    while (*p >= '0' && *p <= '9')
    {
        value = value * 10.0f + (*p - '0');
        has_digits = true;
        p++;
    }
    if (*p == '.')
    {
        p++;
        float frac = 0.0f, div = 10.0f;
        while (*p >= '0' && *p <= '9')
        {
            frac += (*p - '0') / div;
            div *= 10.0f;
            has_digits = true;
            p++;
        }
        value += frac;
    }
    if (end)
        *end = has_digits ? p : s;
    return sign * value;
}

static long parse_int(const char *s, const char **end)
{
    const char *p = s;
    while (*p == ' ' || *p == '\t')
        p++;
    long sign = 1;
    if (*p == '-')
    {
        sign = -1;
        p++;
    }
    else if (*p == '+')
        p++;
    long value = 0;
    bool has_digits = false;
    while (*p >= '0' && *p <= '9')
    {
        value = value * 10 + (*p - '0');
        has_digits = true;
        p++;
    }
    if (end)
        *end = has_digits ? p : s;
    return sign * value;
}

// ---------------- SCPI-лексер ----------------

// Краткая форма по SCPI: первые 4 символа; если 4-й — гласная, то первые 3.
static size_t mnem_short_len(const char *full)
{
    size_t n = strlen(full);
    if (n > 4)
    {
        char c4 = full[3];
        if (c4 == 'A' || c4 == 'E' || c4 == 'I' || c4 == 'O' || c4 == 'U')
            return 3;
        return 4;
    }
    return n;
}

// Совпадение мнемоники: краткая форма, полная форма или любая промежуточная.
// Строка уже приведена к верхнему регистру.
static bool match_mnem(const char **p, const char *full)
{
    size_t s = mnem_short_len(full);
    size_t n = strlen(full);
    const char *q = *p;
    size_t len = 0;
    while (isalpha((unsigned char)q[len]))
        len++;
    if (len < s || len > n)
        return false;
    if (strncmp(q, full, len) != 0)
        return false;
    *p = q + len;
    return true;
}

static void skip_sp(const char **p)
{
    while (**p == ' ' || **p == '\t')
        (*p)++;
}

static bool end_of_cmd(const char *p)
{
    skip_sp(&p);
    return *p == '\0';
}

// Необязательное ключевое слово-параметр (MIN/MAX/ON/OFF)
static bool try_word(const char **p, const char *w)
{
    const char *s = *p;
    skip_sp(&s);
    size_t n = strlen(w);
    if (strncmp(s, w, n) == 0 && !isalnum((unsigned char)s[n]))
    {
        *p = s + n;
        return true;
    }
    return false;
}

typedef enum
{
    PV_NONE, // параметра нет
    PV_NUM,
    PV_MIN,
    PV_MAX
} pv_kind_t;

// Числовой параметр или MIN/MAX (значение в *out не подставляется — резолвим ниже)
static pv_kind_t parse_val(const char **p, float *out)
{
    if (try_word(p, "MIN"))
        return PV_MIN;
    if (try_word(p, "MAX"))
        return PV_MAX;
    const char *end;
    float v = parse_float(*p, &end);
    if (end == *p)
        return PV_NONE;
    *out = v;
    *p = end;
    return PV_NUM;
}

// Установка значения с проверкой диапазона и резолвом MIN/MAX
static bool scpi_set(const char **p, float lo, float hi, float *dst)
{
    float v;
    pv_kind_t k = parse_val(p, &v);
    if (k == PV_NONE)
    {
        push_err(-109, "Missing parameter");
        return false;
    }
    if (!end_of_cmd(*p))
    {
        push_err(-108, "Parameter not allowed");
        return false;
    }
    if (k == PV_MIN)
        v = lo;
    else if (k == PV_MAX)
        v = hi;
    if (v < lo || v > hi)
    {
        push_err(-222, "Data out of range");
        return false;
    }
    *dst = v;
    return true;
}

// Ответ на запрос: текущее значение или MIN/MAX
static bool scpi_get(const char **p, float cur, float lo, float hi)
{
    float v = cur;
    if (try_word(p, "MIN"))
        v = lo;
    else if (try_word(p, "MAX"))
        v = hi;
    if (!end_of_cmd(*p))
    {
        push_err(-108, "Parameter not allowed");
        return false;
    }
    char s[20];
    (void)snprintf(s, sizeof(s), "%s\n", fmt_scpi(v));
    set_text(s);
    return true;
}

// ---------------- SCPI-диспетчер ----------------

static void scpi_exec(const char *cmd)
{
    const char *p = cmd;
    if (*p == ':') // ведущее двоеточие необязательно
        p++;

    if (match_mnem(&p, "SYSTEM"))
    {
        if (*p != ':')
        {
            push_err(-113, "Undefined header");
            return;
        }
        p++;

        if (match_mnem(&p, "ERROR"))
        {
            if (*p++ != '?')
            {
                push_err(-108, "Parameter not allowed");
                return;
            }
            if (!end_of_cmd(p))
            {
                push_err(-108, "Parameter not allowed");
                return;
            }
            scpi_err_t e = pop_err();
            char s[64];
            snprintf(s, sizeof(s), "%d,\"%s\"\n", e.code, e.msg);
            set_text(s);
            return;
        }

        if (match_mnem(&p, "TEMP"))
        {
            if (*p++ != '?')
            {
                push_err(-108, "Parameter not allowed");
                return;
            }
            if (!end_of_cmd(p))
            {
                push_err(-108, "Parameter not allowed");
                return;
            }
            float t = mcu_temp_throttled();

            char s[16];
            snprintf(s, sizeof(s), "%.1f\n", t);
            set_text(s);
            return;
        }

        if (match_mnem(&p, "LED"))
        {
            if (*p == '?')
            {
                p++;
                if (!end_of_cmd(p))
                {
                    push_err(-108, "Parameter not allowed");
                    return;
                }
                set_text(led_get() ? "1\n" : "0\n");
                return;
            }
            if (try_word(&p, "ON") || try_word(&p, "1"))
            {
                if (!end_of_cmd(p))
                {
                    push_err(-108, "Parameter not allowed");
                    return;
                }
                led_set(true);
                return;
            }
            if (try_word(&p, "OFF") || try_word(&p, "0"))
            {
                if (!end_of_cmd(p))
                {
                    push_err(-108, "Parameter not allowed");
                    return;
                }
                led_set(false);
                return;
            }
            push_err(-102, "Syntax error");
            return;
        }
        push_err(-113, "Undefined header");
        return;
    } // SYST

    if (match_mnem(&p, "SOURCE"))
    {
        if (*p == '1') // необязательный суффикс канала (:SOUR1 / :SOURCE1)
            p++;
        if (*p != ':')
        {
            push_err(-113, "Undefined header");
            return;
        }
        p++;

        if (match_mnem(&p, "FUNCTION"))
        {
            if (*p != ':')
            {
                push_err(-113, "Undefined header");
                return;
            }
            p++;

            if (match_mnem(&p, "SHAPE"))
            {
                if (*p == '?')
                {
                    p++;
                    if (!end_of_cmd(p))
                    {
                        push_err(-108, "Parameter not allowed");
                        return;
                    }
                    char s[8];
                    snprintf(s, sizeof(s), "%s\n", wave_name[wave]);
                    set_text(s);
                    return;
                }
                if (try_word(&p, "SIN"))
                    wave = WAVE_SIN;
                else if (try_word(&p, "RAMP"))
                    wave = WAVE_RAMP;
                else if (try_word(&p, "SQU"))
                    wave = WAVE_SQU;
                else if (try_word(&p, "PWM"))
                    wave = WAVE_PWM;
                else
                {
                    push_err(-102, "Syntax error");
                    return;
                }
                if (!end_of_cmd(p))
                {
                    push_err(-108, "Parameter not allowed");
                    return;
                }
                return;
            }
            if (match_mnem(&p, "DCYCLE"))
            {
                if (*p == '?')
                {
                    p++;
                    scpi_get(&p, pwm_duty, 0.0f, 100.0f);
                    return;
                }
                scpi_set(&p, 0.0f, 100.0f, &pwm_duty);
                // Скважность хранится всегда, применяется только при SHAP PWM
                return;
            }
            push_err(-113, "Undefined header");
            return;
        }

        if (match_mnem(&p, "VOLTAGE"))
        {
            if (*p != ':')
            {
                push_err(-113, "Undefined header");
                return;
            }
            p++;
            (void)match_mnem(&p, "LEVEL"); // необязательный узел LEVEL
            if (*p == ':')                 // у LEVEL свой разделитель
                p++;

            if (match_mnem(&p, "AMPLITUDE"))
            {
                if (*p == '?')
                {
                    p++;
                    scpi_get(&p, amp, 0.0f, AMP_MAX);
                    return;
                }
                scpi_set(&p, 0.0f, AMP_MAX, &amp);
                return;
            }
            if (match_mnem(&p, "OFFSET"))
            {
                if (*p == '?')
                {
                    p++;
                    scpi_get(&p, wave_offset, -AMP_MAX, AMP_MAX);
                    return;
                }
                scpi_set(&p, -AMP_MAX, AMP_MAX, &wave_offset);
                return;
            }
            push_err(-113, "Undefined header");
            return;
        }

        if (match_mnem(&p, "PERIOD"))
        {
            if (*p == '?')
            {
                p++;
                long v = (long)wave_cycles;
                if (try_word(&p, "MIN"))
                    v = 1;
                else if (try_word(&p, "MAX"))
                    v = MAX_CYCLES;
                if (!end_of_cmd(p))
                {
                    push_err(-108, "Parameter not allowed");
                    return;
                }
                char s[16];
                snprintf(s, sizeof(s), "%ld\n", v);
                set_text(s);
                return;
            }
            float f;
            pv_kind_t k = parse_val(&p, &f);
            if (k == PV_NONE)
            {
                push_err(-109, "Missing parameter");
                return;
            }
            if (!end_of_cmd(p))
            {
                push_err(-108, "Parameter not allowed");
                return;
            }
            long v = (k == PV_MIN) ? 1 : (k == PV_MAX) ? MAX_CYCLES
                                                       : (long)f;
            if ((float)v != f || v < 1 || v > MAX_CYCLES)
            {
                push_err(-222, "Data out of range");
                return;
            }
            wave_cycles = (uint32_t)v;
            return;
        }

        push_err(-113, "Undefined header");
        return;
    } // SOUR

    if (match_mnem(&p, "MEASURE"))
    {
        if (*p++ != '?')
        {
            push_err(-108, "Parameter not allowed");
            return;
        }
        long n = (long)MAX_POINTS; // по умолчанию — максимум точек
        const char *save = p;
        float f;
        pv_kind_t k = parse_val(&p, &f);
        if (k == PV_MIN)
            n = 1;
        else if (k == PV_MAX)
            n = MAX_POINTS;
        else if (k == PV_NUM)
        {
            if ((float)(long)f != f)
            {
                push_err(-102, "Syntax error");
                return;
            }
            n = (long)f;
        }
        else
            p = save; // параметра нет — дефолт
        if (!end_of_cmd(p))
        {
            push_err(-108, "Parameter not allowed");
            return;
        }
        if (n < 1 || n > MAX_POINTS)
        {
            push_err(-222, "Data out of range");
            return;
        }
        if ((uint32_t)n < wave_cycles) // точек не может быть меньше периодов
        {
            push_err(-222, "Data out of range");
            return;
        }
        wave_total = (size_t)n;
        wave_sent = 0;
        wave_step = (float)wave_cycles / (float)n;
        resp_kind = RESP_WAVE;
        return;
    } // MEAS

    push_err(-113, "Undefined header");
}

// ---------------- Разбор команды ----------------

static void handle_command(char *cmd)
{
    // IEEE 488.2
    if (strcmp(cmd, "*IDN?") == 0)
    {
        char s[96];
        snprintf(s, sizeof(s), "RaspberryPi,Pico-USBTMC,%s,1.0.0\n", usb_serial_str);
        set_text(s);
        return;
    }
    if (strcmp(cmd, "*RST") == 0)
    {
        led_set(false);
        wave = WAVE_SIN;
        amp = 1.0f;
        wave_cycles = 1;
        wave_offset = 0.0f;
        pwm_duty = 50.0f;
        temp_valid = false;
        return;
    }
    if (strcmp(cmd, "*CLS") == 0)
    {
        err_count = 0;
        err_head = 0;
        err_overflow = false;
        return;
    }
    if (strcmp(cmd, "*SAV") == 0)
    {
        settings_save();
        return;
    }
    if (strcmp(cmd, "*RCL") == 0)
    {
        settings_load();
        return;
    }

    // Только SCPI
    scpi_exec(cmd);
}

// ---------------- Callback'и класса ----------------

void tud_usbtmc_open_cb(uint8_t interface_id)
{
    (void)interface_id;
    tud_usbtmc_start_bus_read();
}

bool tud_usbtmc_msgBulkOut_start_cb(usbtmc_msg_request_dev_dep_out const *msg)
{
    cmd_len = 0;
    resp_kind = RESP_NONE; // новая команда сбрасывает недочитанный ответ
    rd_pending = false;
    return msg->TransferSize <= sizeof(cmd_buf);
}

bool tud_usbtmc_msg_data_cb(void *data, size_t len, bool transfer_complete)
{
    if (cmd_len + len >= sizeof(cmd_buf))
    {
        cmd_len = 0;
        push_err(-102, "Syntax error"); // переполнение буфера команды
        return false;
    }
    memcpy(&cmd_buf[cmd_len], data, len);
    cmd_len += len;

    if (transfer_complete)
    {
        cmd_buf[cmd_len] = '\0';
        for (size_t i = 0; i < cmd_len; i++)
            if (cmd_buf[i] >= 'a' && cmd_buf[i] <= 'z')
                cmd_buf[i] -= 'a' - 'A';
        while (cmd_len && (cmd_buf[cmd_len - 1] == '\r' || cmd_buf[cmd_len - 1] == '\n' ||
                           cmd_buf[cmd_len - 1] == ' ' || cmd_buf[cmd_len - 1] == '\t'))
            cmd_buf[--cmd_len] = '\0';
        char *cmd = cmd_buf;
        while (*cmd == ' ' || *cmd == '\t')
            cmd++;
        handle_command(cmd);
        cmd_len = 0;
    }
    tud_usbtmc_start_bus_read();
    return true;
}

bool tud_usbtmc_msgBulkIn_request_cb(usbtmc_msg_request_dev_dep_in const *request)
{
    rd_max_len = request->TransferSize;
    if (send_chunk())
    {
        rd_pending = false;
    }
    else
    {
        rd_pending = true;
        rd_deadline = now_ms() + NO_DATA_TIMEOUT_MS;
    }
    return true;
}

bool tud_usbtmc_msgBulkIn_complete_cb(void)
{
    if ((resp_kind == RESP_TEXT && text_sent >= text_len) ||
        (resp_kind == RESP_WAVE && wave_sent >= wave_total))
        resp_kind = RESP_NONE;
    rd_pending = false;
    tud_usbtmc_start_bus_read();
    return true;
}

void usbtmc_app_task(void)
{
    if (!rd_pending)
        return;
    if (send_chunk())
    {
        rd_pending = false;
        return;
    }
    if ((int32_t)(now_ms() - rd_deadline) >= 0)
    {
        (void)tud_usbtmc_transmit_dev_msg_data("\n", 1, true, false);
        rd_pending = false;
    }
}

// ---------------- Сервисные callback'и ----------------

bool tud_usbtmc_initiate_clear_cb(uint8_t *tmcResult)
{
    *tmcResult = USBTMC_STATUS_SUCCESS;
    cmd_len = 0;
    resp_kind = RESP_NONE;
    rd_pending = false;
    temp_valid = false;
    return true;
}

bool tud_usbtmc_check_clear_cb(usbtmc_get_clear_status_rsp_t *rsp)
{
    cmd_len = 0;
    resp_kind = RESP_NONE;
    rd_pending = false;
    rsp->USBTMC_status = USBTMC_STATUS_SUCCESS;
    rsp->bmClear.BulkInFifoBytes = 0;
    temp_valid = false;
    return true;
}

bool tud_usbtmc_initiate_abort_bulk_in_cb(uint8_t *tmcResult)
{
    resp_kind = RESP_NONE;
    rd_pending = false;
    *tmcResult = USBTMC_STATUS_SUCCESS;
    return true;
}

bool tud_usbtmc_check_abort_bulk_in_cb(usbtmc_check_abort_bulk_rsp_t *rsp)
{
    (void)rsp;
    tud_usbtmc_start_bus_read();
    return true;
}

bool tud_usbtmc_initiate_abort_bulk_out_cb(uint8_t *tmcResult)
{
    cmd_len = 0;
    *tmcResult = USBTMC_STATUS_SUCCESS;
    return true;
}

bool tud_usbtmc_check_abort_bulk_out_cb(usbtmc_check_abort_bulk_rsp_t *rsp)
{
    (void)rsp;
    tud_usbtmc_start_bus_read();
    return true;
}

void tud_usbtmc_bulkIn_clearFeature_cb(void)
{
    resp_kind = RESP_NONE;
    rd_pending = false;
}

void tud_usbtmc_bulkOut_clearFeature_cb(void)
{
    cmd_len = 0;
    tud_usbtmc_start_bus_read();
}
