#include "tusb.h"
#include "pico/time.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>

extern char usb_serial_str[17];
void led_set(bool on);
bool led_get(void);

#define NO_DATA_TIMEOUT_MS 300
#define MAX_POINTS 10000 // максимум точек в :MEAS:N?
#define MAX_CYCLES 1000  // максимум периодов
#define TX_BUF_SZ 2048   // порция передачи (потоковая генерация)
#define AMP_MAX 5.0f
#define PI_F 3.14159265358979f

typedef enum
{
    WAVE_SIN,
    WAVE_SAW,
    WAVE_SQR,
    WAVE_PWM
} wave_t;

static const char *wave_name[] = {"SIN", "SAW", "SQR", "PWM"};

static wave_t wave = WAVE_SIN;
static float wave_offset = 0.0f;
static float pwm_duty = 50.0f; // <-- скважность PWM по умолчанию 50%
static float amp = 1.0f;
static uint32_t wave_cycles = 1; // по умолчанию 1 период

// Текущий ответ: либо короткий текст, либо поток точек
typedef enum
{
    RESP_NONE,
    RESP_TEXT,
    RESP_WAVE
} resp_kind_t;

static resp_kind_t resp_kind = RESP_NONE;

static char text_buf[128];
static size_t text_len, text_sent;
static char tx_buf[TX_BUF_SZ]; // staging-буфер передачи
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

static void set_text(const char *s)
{
    text_len = strlen(s);
    if (text_len > sizeof(text_buf))
        text_len = sizeof(text_buf);
    memcpy(text_buf, s, text_len);
    text_sent = 0;
    resp_kind = RESP_TEXT;
}

// Форматирование через целые милливольты — быстро и без float-printf
static int fmt_val(char *dst, size_t cap, float v, bool comma)
{
    int mv = (int)lroundf(v * 1000.0f);
    bool neg = (mv < 0);
    if (neg)
        mv = -mv;
    return snprintf(dst, cap, "%s%s%d.%03d",
                    comma ? "," : "", neg ? "-" : "", mv / 1000, mv % 1000);
}

static float wave_value(size_t i)
{
    float x = (float)i * wave_step;
    float t = x - floorf(x);
    float v;
    switch (wave)
    {
    case WAVE_SAW:
        v = amp * (2.0f * t - 1.0f);
        break;
    case WAVE_SQR:
        v = (t < 0.5f) ? amp : -amp;
        break;
    case WAVE_PWM:
        v = (t < pwm_duty / 100.0f) ? amp : -amp;
        break;
    default:
        v = amp * sinf(2.0f * PI_F * t);
        break;
    }
    return v + wave_offset; // <-- добавили DC-смещение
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

// Парсит число с поддержкой и '.', и ',' как десятичного разделителя
static float parse_float(const char *s, const char **end)
{
    const char *p = s;

    // Пропускаем пробелы
    while (*p == ' ' || *p == '\t')
        p++;

    // Знак
    float sign = 1.0f;
    if (*p == '-')
    {
        sign = -1.0f;
        p++;
    }
    else if (*p == '+')
    {
        p++;
    }

    // Целая часть
    float value = 0.0f;
    bool has_digits = false;
    while (*p >= '0' && *p <= '9')
    {
        value = value * 10.0f + (*p - '0');
        has_digits = true;
        p++;
    }

    // Дробная часть (точка или запятая)
    if (*p == '.' || *p == ',')
    {
        p++;
        float frac = 0.0f;
        float div = 10.0f;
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
        *end = has_digits ? p : s; // если цифр не было, end не двигается
    return sign * value;
}

// Парсит целое число (для периодов и количества точек)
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
    {
        p++;
    }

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

static void handle_command(char *cmd)
{
    if (strcmp(cmd, "*IDN?") == 0)
    {
        char s[96];
        snprintf(s, sizeof(s), "RaspberryPi,Pico-USBTMC,%s,1.0.0\n", usb_serial_str);
        set_text(s);
    }
    else if (strcmp(cmd, "*RST") == 0)
    {
        led_set(false);
        wave = WAVE_SIN;
        amp = 1.0f;
        wave_cycles = 1;
        wave_offset = 0.0f;
        pwm_duty = 50.0f;
    }
    else if (strcmp(cmd, "SWITCH LED ON") == 0 || strcmp(cmd, "SWITCH LED 1") == 0)
        led_set(true);
    else if (strcmp(cmd, "SWITCH LED OFF") == 0 || strcmp(cmd, "SWITCH LED 0") == 0)
        led_set(false);
    else if (strcmp(cmd, "SWITCH LED?") == 0)
    {
        set_text(led_get() ? "1\n" : "0\n");
    }
    else if (strcmp(cmd, ":MODE?") == 0)
    {
        char s[64];
        size_t k = (size_t)snprintf(s, sizeof(s), "%s,", wave_name[wave]);
        k += (size_t)fmt_val(s + k, sizeof(s) - k, amp, false);
        k += (size_t)snprintf(s + k, sizeof(s) - k, ",%lu", (unsigned long)wave_cycles);
        if (wave == WAVE_PWM)
        { // <-- для PWM показываем скважность
            k += (size_t)snprintf(s + k, sizeof(s) - k, ",%.1f", pwm_duty);
        }
        s[k++] = '\n';
        s[k] = '\0';
        set_text(s);
    }
    else if (strncmp(cmd, ":MODE:", 6) == 0)
    {
        printf("MODE CMD: '%s'\n", cmd);
        const char *p = cmd + 6;
        const char *sep = strchr(p, ':');
        if (!sep || (sep - p) != 3)
            return;

        wave_t w;
        if (!strncmp(p, "SIN", 3))
            w = WAVE_SIN;
        else if (!strncmp(p, "SAW", 3))
            w = WAVE_SAW;
        else if (!strncmp(p, "SQR", 3))
            w = WAVE_SQR;
        else if (!strncmp(p, "PWM", 3))
            w = WAVE_PWM; // <-- новый тип
        else
            return;
        wave = w;

        const char *end;
        float a = parse_float(sep + 1, &end);
        if (end == sep + 1 || a < 0.0f || a > AMP_MAX)
            return;
        amp = a;

        unsigned long c = 1; // периоды (по умолчанию 1)
        if (*end == ':')
        {
            c = (unsigned long)parse_int(end + 1, &end);
            if (end == sep + 1 || c < 1 || c > MAX_CYCLES)
                return;
            wave_cycles = (uint32_t)c;
        }

        float duty = 50.0f;
        if (w == WAVE_PWM && *end == ':')
        {
            duty = parse_float(end + 1, &end);
            if (end == sep + 1 || duty < 0.0f || duty > 100.0f)
                return;
            pwm_duty = duty;
        }

        printf("MODE set: %s amp=%.3f cycles=%lu duty=%.1f%%\n",
               wave_name[wave], amp, (unsigned long)c, pwm_duty);
    }
    else if (strcmp(cmd, ":PWM?") == 0)
    {
        char s[32];
        size_t k = (size_t)snprintf(s, sizeof(s), "%.1f", pwm_duty);
        s[k++] = '\n';
        s[k] = '\0';
        set_text(s);
    }
    else if (strncmp(cmd, ":MEAS:", 6) == 0)
    {
        const char *p = cmd + 6;
        const char *end;
        long n = parse_int(p, &end);
        if (end == p || *end != '?' || n < 1 || n > MAX_POINTS)
            return;
        wave_total = (size_t)n;
        wave_sent = 0;
        wave_step = (float)wave_cycles / (float)n;
        resp_kind = RESP_WAVE;
    }
    else if (strcmp(cmd, ":OFFS?") == 0)
    {
        char s[32];
        size_t k = (size_t)fmt_val(s, sizeof(s), wave_offset, false);
        s[k++] = '\n';
        s[k] = '\0';
        set_text(s);
    }
    // :OFFS:1.5  или  :OFFS:-2,3
    else if (strncmp(cmd, ":OFFS:", 6) == 0)
    {
        const char *end;
        float offs = parse_float(cmd + 6, &end);
        if (end == cmd + 6 || offs < -AMP_MAX || offs > AMP_MAX)
            return; // некорректное значение — игнорируем
        wave_offset = offs;
    }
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
    return true;
}

bool tud_usbtmc_check_clear_cb(usbtmc_get_clear_status_rsp_t *rsp)
{
    cmd_len = 0;
    resp_kind = RESP_NONE;
    rd_pending = false;
    rsp->USBTMC_status = USBTMC_STATUS_SUCCESS;
    rsp->bmClear.BulkInFifoBytes = 0;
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