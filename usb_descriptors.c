#include "tusb.h"
#include <string.h>

// 0xCAFE — демонстрационный VID TinyUSB. Для реального устройства
// возьмите бесплатный PID на https://pid.codes (VID 0x1209).
#define USB_VID  0x1209
#define USB_PID  0x3502

static tusb_desc_device_t const desc_device = 
{
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,              // USBTMC требует >= 2.0
    .bDeviceClass       = 0x00,                // класс задаётся интерфейсом
    .bDeviceSubClass    = 0x00,
    .bDeviceProtocol    = 0x00,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,
    .iManufacturer      = 1,
    .iProduct           = 2,
    .iSerialNumber      = 3,                   // ОБЯЗАТЕЛЕН: без него VISA не откроет прибор
    .bNumConfigurations = 1,
};

uint8_t const * tud_descriptor_device_cb(void) 
{
    return (uint8_t const *) &desc_device;
}

enum { ITF_NUM_USBTMC = 0, ITF_NUM_TOTAL };

#define EPNUM_TMC_OUT  0x01
#define EPNUM_TMC_IN   0x81

#define CONFIG_TOTAL_LEN  (TUD_CONFIG_DESC_LEN + \
                           TUD_USBTMC_IF_DESCRIPTOR_LEN + TUD_USBTMC_BULK_DESCRIPTORS_LEN)

static uint8_t const desc_configuration[] = 
{
    // config#, кол-во интерфейсов, строка, длина, атрибуты, ток (мА)
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),

    // Интерфейс USBTMC: класс 0xFE, подкласс 0x03, протокол 0x00 (без USB488),
    // 2 эндпоинта, строка интерфейса — индекс 4
    TUD_USBTMC_IF_DESCRIPTOR(ITF_NUM_USBTMC, 2, 4, TUD_USBTMC_PROTOCOL_STD),
    TUD_USBTMC_BULK_DESCRIPTORS(EPNUM_TMC_OUT, EPNUM_TMC_IN, 64), // FS bulk = 64 байта
};

uint8_t const * tud_descriptor_configuration_cb(uint8_t index) 
{
    (void) index;
    return desc_configuration;
}

// Серийник заполняется в main() из уникального ID flash ДО tusb_init()
extern char usb_serial_str[17];

// Строки USBTMC: ASCII 0x20..0x7E, без символов " / : ? \ * и пробелов по краям
static char const *string_desc_arr[] =
{
    (const char[]) { 0x09, 0x04 },  // 0: LANGID = English (0x0409)
    "Raspberry Pi",                 // 1: производитель
    "Pico USBTMC Instrument",       // 2: продукт
    usb_serial_str,                 // 3: серийный номер
    "USBTMC",                       // 4: имя интерфейса
};

static uint16_t desc_str[32 + 1];

uint16_t const * tud_descriptor_string_cb(uint8_t index, uint16_t langid) 
{
    (void) langid;
    size_t chr_count;

    if (index == 0) 
    {
        memcpy(&desc_str[1], string_desc_arr[0], 2);
        chr_count = 1;
    } 
    else 
    {
        if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) return NULL;
        const char *str = string_desc_arr[index];
        chr_count = strlen(str);
        if (chr_count > 32) chr_count = 32;
        for (size_t i = 0; i < chr_count; i++) desc_str[1 + i] = str[i]; // ASCII -> UTF-16
    }
    desc_str[0] = (uint16_t) ((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return desc_str;
}