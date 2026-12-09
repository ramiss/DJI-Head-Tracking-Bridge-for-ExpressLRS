// Default pin map for HT-Bridge: Seeed XIAO ESP32-S3. Other boards
// (ESP32-S3 SuperMini, Adafruit QT Py ESP32-S3) override these with -D flags
// in their platformio.ini env.
//
// Verified against the Arduino-ESP32 3.3.7 variant
// variants/XIAO_ESP32S3/pins_arduino.h:
//   D1=GPIO2, D6=GPIO43, D7=GPIO44, D8=GPIO7, D9=GPIO8, LED_BUILTIN=GPIO21.
//
// All values are compile-time overridable with -D flags.
#pragma once

// --- ELRS receiver side (UART1) -------------------------------------------
#ifndef PIN_RX_CRSF_IN
#define PIN_RX_CRSF_IN 44   // D7: ELRS RX "TX" pad -> ESP (RC frames, link stats)
#endif
#ifndef PIN_RX_CRSF_OUT
#define PIN_RX_CRSF_OUT 43  // D6: ESP -> ELRS RX "RX" pad (telemetry)
#endif
#ifndef UART_NUM_RX_SIDE
#define UART_NUM_RX_SIDE 1
#endif

// --- Flight controller side (UART2) ----------------------------------------
#ifndef PIN_FC_CRSF_OUT
#define PIN_FC_CRSF_OUT 7   // D8: ESP -> FC serial-RX "RX" pad (RC frames)
#endif
#ifndef PIN_FC_CRSF_IN
#define PIN_FC_CRSF_IN 8    // D9: FC serial-RX "TX" pad -> ESP (telemetry)
#endif
#ifndef UART_NUM_FC_SIDE
#define UART_NUM_FC_SIDE 2
#endif

// --- SBUS from DJI O4 air unit (UART0, RX only, inverted in hardware) -------
#ifndef PIN_SBUS_IN
#define PIN_SBUS_IN 2       // D1: O4 yellow S.Bus wire
#endif
#ifndef UART_NUM_SBUS
#define UART_NUM_SBUS 0
#endif

// --- Misc -----------------------------------------------------------------
#ifndef PIN_LED
#define PIN_LED 21          // user LED, active low
#endif
// HTB_LED_RGB=1: PIN_LED drives an addressable RGB LED (WS2812) instead of a
// plain active-low LED. Optional PIN_LED_POWER is driven high at start.
#ifndef HTB_LED_RGB
#define HTB_LED_RGB 0
#endif
#ifndef HTB_LED_BRIGHTNESS
#define HTB_LED_BRIGHTNESS 40   // 0..255, RGB LED only
#endif
#ifndef PIN_BOOT_BUTTON
#define PIN_BOOT_BUTTON 0   // BOOT button, active low (strapping pin)
#endif
