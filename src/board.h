#pragma once

// Heltec Wireless Tracker V1.1 pin map, taken from Meshtastic's
// variants/esp32s3/heltec_wireless_tracker (proven on this board).

// Vext: powers the GNSS, its LNA and the display. HIGH = on.
constexpr int PIN_VEXT = 3;

// GNSS UC6580, NMEA at 115200 baud.
constexpr int PIN_GNSS_RX = 33;     // ESP32 receives here
constexpr int PIN_GNSS_TX = 34;
constexpr int PIN_GNSS_RESET = 35;  // active LOW
constexpr int PIN_GNSS_PPS = 36;
constexpr uint32_t GNSS_BAUD = 115200;

// ST7735S 160x80 TFT on SPI3.
constexpr int PIN_TFT_CS = 38;
constexpr int PIN_TFT_DC = 40;
constexpr int PIN_TFT_MOSI = 42;
constexpr int PIN_TFT_SCK = 41;
constexpr int PIN_TFT_RST = 39;
constexpr int PIN_TFT_BL = 21;

constexpr int PIN_BUTTON = 0;       // USER button, LOW when pressed
constexpr int PIN_LED = 18;

// Battery: divider enabled by PIN_BAT_CTRL HIGH, read on PIN_BAT_ADC.
constexpr int PIN_BAT_ADC = 1;
constexpr int PIN_BAT_CTRL = 2;
constexpr float BAT_MULTIPLIER = 4.9f * 1.045f;
