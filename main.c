#include "pico/stdlib.h"
#include "pico/cyw43_arch.h" // Pico W: LED за WiFi-чипом CYW43439
#include "pico/unique_id.h"
#include "tusb.h"
#include <stdio.h>
#include <stdbool.h>

// Серийный номер USB: 8 байт уникального ID flash -> 16 hex-символов
char usb_serial_str[17] = "0000000000000000";

static bool led_state;
extern void usbtmc_app_task(void);
extern void settings_load(void);

void led_set(bool on)
{
    led_state = on;
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on); // LED = WL_GPIO0, активен высоким
}

bool led_get(void) { return led_state; }

static void led_init(void)
{
    // Поднимаем WiFi-чип: он нужен даже если WiFi не используем — только LED
    if (cyw43_arch_init())
    {
        printf("cyw43_arch_init failed\n");
    }
    led_set(false);
}

int main(void)
{
    stdio_init_all(); // отладка: UART0 (GP0/GP1, 115200). USB-stdio выключен!
    led_init();       // ВАЖНО: до tusb_init(), занимает ~100 мс

    // Серийник из уникального ID flash (до tusb_init)
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    for (size_t i = 0; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES; i++)
        snprintf(&usb_serial_str[2 * i], 3, "%02X", id.id[i]);

    tusb_init();
    settings_load();

    while (true)
    {
        tud_task();
        usbtmc_app_task();
    }
}