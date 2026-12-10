#pragma once

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

class SynthDisplay : public lgfx::LGFX_Device {
  lgfx::Panel_ST7735S panel_;
  lgfx::Bus_SPI bus_;

 public:
  SynthDisplay() {
    auto busConfig = bus_.config();
    busConfig.spi_host = SPI2_HOST;
    busConfig.spi_mode = 0;
    busConfig.freq_write = 27000000;
    busConfig.freq_read = 16000000;
    busConfig.spi_3wire = false;
    busConfig.use_lock = true;
    busConfig.dma_channel = SPI_DMA_CH_AUTO;
    busConfig.pin_sclk = 17;
    busConfig.pin_mosi = 21;
    busConfig.pin_miso = -1;
    busConfig.pin_dc = 36;
    bus_.config(busConfig);
    panel_.setBus(&bus_);

    auto panelConfig = panel_.config();
    panelConfig.pin_cs = 38;
    panelConfig.pin_rst = 34;
    panelConfig.pin_busy = -1;
    panelConfig.panel_width = 80;
    panelConfig.panel_height = 160;
    panelConfig.offset_x = 24;
    panelConfig.offset_y = 0;
    panelConfig.offset_rotation = 0;
    panelConfig.memory_width = 132;
    panelConfig.memory_height = 162;
    panelConfig.invert = false;
    panelConfig.rgb_order = true;
    panelConfig.readable = false;
    panelConfig.bus_shared = false;
    panel_.config(panelConfig);
    setPanel(&panel_);
  }
};
