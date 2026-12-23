#include "tusb.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

// Реализовано в main.c:
extern char usb_serial_str[17];
void led_set(bool on);
bool led_get(void);

//---------------- Возможности (ответ на GET_CAPABILITIES) ----------------
static usbtmc_response_capabilities_t const capabilities = {
    .USBTMC_status = USBTMC_STATUS_SUCCESS,
    .bcdUSBTMC     = USBTMC_VERSION,              // 0x0100
    .bmIntfcCapabilities = {
        .listenOnly = 0, 
        .talkOnly = 0,
        .supportsIndicatorPulse = 0,              // мигание по команде хоста не поддерживаем
    },
    .bmDevCapabilities = {
        .canEndBulkInOnTermChar = 0,              // TermChar не используем
    },
};

usbtmc_response_capabilities_t const * tud_usbtmc_get_capabilities_cb(void) {
    return &capabilities;
}

//---------------- Буферы и состояние ----------------
static char   cmd_buf[128];          // накапливаемая команда
static size_t cmd_len;

static char   resp_buf[128];         // ответ (нельзя менять до complete_cb!)
static size_t resp_len, resp_sent;
static bool   resp_pending;

static void set_response(const char *s) 
{
    resp_len = strlen(s);
    if (resp_len > sizeof(resp_buf)) 
        resp_len = sizeof(resp_buf);
    memcpy(resp_buf, s, resp_len);
    resp_sent = 0;
    resp_pending = true;
}

//---------------- Разбор команд (SCPI-подобный) ----------------
static void handle_command(char *cmd) 
{
    if (strcmp(cmd, "*IDN?") == 0)
    {
        // Формат IEEE 488.2: производитель,модель,серийник,прошивка
        char idn[96];
        snprintf(idn, sizeof(idn), "RaspberryPi,Pico-USBTMC,%s,1.0.0\n", usb_serial_str);
        set_response(idn);
    }
    else if (strcmp(cmd, "SWITCH LED ON") == 0 || strcmp(cmd, "SWITCH LED 1") == 0) 
    {
        led_set(true);
    }
    else if (strcmp(cmd, "SWITCH LED OFF") == 0 || strcmp(cmd, "SWITCH LED 0") == 0) 
    {
        led_set(false);
    }
    else if (strcmp(cmd, "SWITCH LED?") == 0) 
    {
        set_response(led_get() ? "1\n" : "0\n");
    }
    else if (strcmp(cmd, "*RST") == 0) 
    {
        led_set(false);
    }
    // Неизвестные команды молча игнорируем (сюда можно добавить очередь ошибок SCPI)
}

//---------------- Callback'ы класса ----------------

// Интерфейс открыт — начинаем слушать bulk OUT
void tud_usbtmc_open_cb(uint8_t interface_id) 
{
    (void) interface_id;
    tud_usbtmc_start_bus_read();
}

// Пришёл заголовок DEV_DEP_MSG_OUT
bool tud_usbtmc_msgBulkOut_start_cb(usbtmc_msg_request_dev_dep_out const * msg) 
{
    cmd_len = 0;
    // Хост шлёт новую команду, не дочитав прошлый ответ — выбрасываем его
    resp_pending = false;
    resp_sent = 0;
    return msg->TransferSize <= sizeof(cmd_buf);   // false => STALL (слишком длинно)
}

// Пришли байты команды (может вызываться несколько раз)
bool tud_usbtmc_msg_data_cb(void *data, size_t len, bool transfer_complete) 
{
    if (cmd_len + len >= sizeof(cmd_buf)) 
    {
        cmd_len = 0;
        return false;                              // переполнение => STALL
    }
    memcpy(&cmd_buf[cmd_len], data, len);
    cmd_len += len;

    if (transfer_complete) 
    {
        cmd_buf[cmd_len] = '\0';
        // к верхнему регистру (команды нечувствительны к регистру)
        for (size_t i = 0; i < cmd_len; i++)
            if (cmd_buf[i] >= 'a' && cmd_buf[i] <= 'z') cmd_buf[i] -= 'a' - 'A';
        // обрезаем хвостовые \r \n пробелы/табы
        while (cmd_len && (cmd_buf[cmd_len-1] == '\r' || cmd_buf[cmd_len-1] == '\n' ||
                           cmd_buf[cmd_len-1] == ' '  || cmd_buf[cmd_len-1] == '\t'))
            cmd_buf[--cmd_len] = '\0';
        char *cmd = cmd_buf;
        while (*cmd == ' ' || *cmd == '\t') cmd++;

        handle_command(cmd);
        cmd_len = 0;
    }

    tud_usbtmc_start_bus_read();                   // ОБЯЗАТЕЛЬНО: снова слушаем шину
    return true;
}

// Хост просит ответ (DEV_DEP_MSG_IN request)
bool tud_usbtmc_msgBulkIn_request_cb(usbtmc_msg_request_dev_dep_in const * request) 
{
    if (resp_pending && resp_sent < resp_len && request->TransferSize > 0) 
    {
        size_t txlen = resp_len - resp_sent;
        if (txlen > request->TransferSize) txlen = request->TransferSize;
        bool eom = (resp_sent + txlen) == resp_len;   // End Of Message на последней части
        tud_usbtmc_transmit_dev_msg_data(&resp_buf[resp_sent], txlen, eom, false);
        resp_sent += txlen;
    }
    // Ответа нет? Просто возвращаем true без передачи — устройство NAK'ает
    // запрос, пока ответ не появится. STALL здесь запрещён спецификацией.
    return true;
}

// Ответ полностью ушёл
bool tud_usbtmc_msgBulkIn_complete_cb(void) 
{
    if (resp_sent >= resp_len) 
    {
        resp_pending = false;
        resp_sent = 0;
    }
    tud_usbtmc_start_bus_read();
    return true;
}

//---------------- Сервисные callback'и (abort / clear от хоста) ----------------

bool tud_usbtmc_initiate_clear_cb(uint8_t *tmcResult) 
{
    *tmcResult = USBTMC_STATUS_SUCCESS;
    cmd_len = 0; resp_pending = false; resp_sent = 0;
    return true;
}

bool tud_usbtmc_check_clear_cb(usbtmc_get_clear_status_rsp_t *rsp) 
{
    cmd_len = 0; resp_pending = false; resp_sent = 0;
    rsp->USBTMC_status = USBTMC_STATUS_SUCCESS;
    rsp->bmClear.BulkInFifoBytes = 0;
    return true;
}

bool tud_usbtmc_initiate_abort_bulk_in_cb(uint8_t *tmcResult) 
{
    resp_pending = false; resp_sent = 0;           // хост передумал читать ответ
    *tmcResult = USBTMC_STATUS_SUCCESS;
    return true;
}

bool tud_usbtmc_check_abort_bulk_in_cb(usbtmc_check_abort_bulk_rsp_t *rsp) 
{
    (void) rsp;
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
    (void) rsp;
    tud_usbtmc_start_bus_read();
    return true;
}

void tud_usbtmc_bulkIn_clearFeature_cb(void) 
{
    resp_pending = false; resp_sent = 0;
}

void tud_usbtmc_bulkOut_clearFeature_cb(void) 
{
    cmd_len = 0;
    tud_usbtmc_start_bus_read();
}