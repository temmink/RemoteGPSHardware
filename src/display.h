#pragma once
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include "board.h"

// ST7735S 0.96" 80x160 panel. The controller RAM is 132x162, so the visible
// window sits at an offset; Meshtastic uses x 26 for this board.
class Display : public lgfx::LGFX_Device {
    lgfx::Panel_ST7735S panel;
    lgfx::Bus_SPI bus;
    lgfx::Light_PWM light;

public:
    Display() {
        auto b = bus.config();
        b.spi_host = SPI3_HOST;
        b.spi_mode = 0;
        b.freq_write = 40000000;
        b.pin_sclk = PIN_TFT_SCK;
        b.pin_mosi = PIN_TFT_MOSI;
        b.pin_miso = -1;
        b.pin_dc = PIN_TFT_DC;
        bus.config(b);
        panel.setBus(&bus);

        auto p = panel.config();
        p.pin_cs = PIN_TFT_CS;
        p.pin_rst = PIN_TFT_RST;
        p.panel_width = 80;
        p.panel_height = 160;
        p.offset_x = 26;
        p.offset_y = 1;
        p.invert = true;
        p.rgb_order = false;
        panel.config(p);

        auto l = light.config();
        l.pin_bl = PIN_TFT_BL;
        l.freq = 12000;
        l.pwm_channel = 7;
        light.config(l);
        panel.setLight(&light);

        setPanel(&panel);
    }
};
