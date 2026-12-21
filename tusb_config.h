#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

// CFG_TUSB_MCU (=OPT_MCU_RP2040) и CFG_TUSB_OS (=OPT_OS_PICO)
// pico-sdk задаёт сам через флаги компиляции — здесь их НЕ определяем.

#define CFG_TUSB_RHPORT0_MODE   OPT_MODE_DEVICE  // порт 0 в режиме устройства
#define CFG_TUD_ENABLED         1
#define CFG_TUD_ENDPOINT0_SIZE  64

// Остальные классы не нужны
#define CFG_TUD_CDC             0
#define CFG_TUD_MSC             0
#define CFG_TUD_HID             0
#define CFG_TUD_MIDI            0
#define CFG_TUD_VENDOR          0

// --- USBTMC ---
#define CFG_TUD_USBTMC              1
#define CFG_TUD_USBTMC_ENABLE_488   0   // ВАЖНО: по умолчанию 1! Явно выключаем USB488
// Interrupt-эндпоинт не нужен (он требуется только для SRQ в USB488)

#ifndef CFG_TUSB_DEBUG
#define CFG_TUSB_DEBUG          0       // 1..3 — отладочный лог TinyUSB
#endif

#endif