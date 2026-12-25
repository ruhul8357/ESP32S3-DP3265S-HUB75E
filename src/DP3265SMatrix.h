#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stdbool.h>

// ============================================================================
// ESP32S3-DP3265S-HUB75E
// Hardware LCD_CAM (16-bit i8080) + Circular GDMA Driver for DP3265S /
// ICND1065SAP 1/32-scan 14-bit S-PWM HUB75E LED Matrix Panels.
//
// Features:
//   - Reliable slow (~500 kHz) GPIO bit-banged cold-boot 13-register init
//     before handing pins to high-speed LCD_CAM + GDMA.
//   - Continuous circular GDMA ring (4 x 8 KB internal SRAM, zero PSRAM stalls).
//   - Continuous interleaved OE / A-E row addressing (no blanking during upload).
//   - 14-bit gamma 2.2 S-PWM lookup table + double-buffered RGB888 framebuffer.
//   - Supports 1 panel (128x64) or 2 chained panels (256x64).
// ============================================================================

enum DP3265SInitMode : uint8_t {
  DP3265S_INIT_DP3265S  = 0,  // DP3265S 13-register init (default, safest cold boot)
  DP3265S_INIT_ICND1065 = 1,  // Chipone ICND1065SAP/L unlock-wrapped init
  DP3265S_INIT_BOTH     = 2   // ICND1065SAP (locked) followed by DP3265S init
};

struct DP3265SPins {
  int r1;
  int g1;
  int b1;
  int r2;
  int g2;
  int b2;
  int a;
  int b;
  int c;
  int d;
  int e;
  int clk;
  int lat;
  int oe;

  // Verified default pinout for Waveshare ESP32-S3-RGB-Matrix (N32R16)
  static DP3265SPins waveshareRGBMatrix() {
    DP3265SPins p;
    p.r1  = 4;  p.g1  = 5;  p.b1  = 6;
    p.r2  = 7;  p.g2  = 15; p.b2  = 16;
    p.a   = 18; p.b   = 8;  p.c   = 3;  p.d = 42; p.e = 9;
    p.clk = 41; p.lat = 40; p.oe  = 2;
    return p;
  }
};

struct DP3265SConfig {
  uint8_t         chain_count    = 2;     // 1 (128x64) or 2 (256x64)
  bool            chain_flip_x   = true;  // true: front-view data enters RIGHT, chains R->L
  bool            ch_reverse     = false; // false: OUT15->left..OUT0->right
  DP3265SInitMode init_mode      = DP3265S_INIT_DP3265S;
  uint8_t         gain           = 0x7F;  // DP3265S REG08 current gain (0x7F = 100% safe start)
  uint8_t         clk_div        = 24;    // 160MHz / clk_div (24 = 6.67MHz, 20 = 8MHz, 16 = 10MHz)
  bool            clk_invert     = false; // Invert LCD_PCLK edge if needed
  uint8_t         drive_cap      = 2;     // GPIO drive strength: 1..3 (2 = clean on jumper wires)
  uint32_t        reinit_ms      = 0;     // Periodic full re-init (0 = off; avoids 1 Hz flash)
  uint8_t         brightness     = 140;   // Master software RGB888 brightness (0..255)
  bool            slow_boot_init = true;  // Run ~500 kHz bit-bang 13-reg init before LCD_CAM
  DP3265SPins     pins           = DP3265SPins::waveshareRGBMatrix();
};

struct DP3265SStats {
  uint32_t frames;            // Total completed display frames
  uint32_t fps_x10;           // Frame rate * 10 (e.g. 254 = 25.4 fps)
  uint32_t dma_eof_count;     // Total GDMA EOF interrupts
  uint32_t underruns;         // Ring buffer underruns (target: 0)
  uint32_t max_fill_us;       // Worst-case DMA slot refill time (us)
  uint32_t dma_bytes_alloc;   // Internal DMA SRAM allocated
  uint32_t fb_bytes_alloc;    // Double-buffered RGB888 framebuffer bytes
};

class DP3265SMatrix {
public:
  static constexpr int PANEL_WIDTH  = 128;
  static constexpr int PANEL_HEIGHT = 64;
  static constexpr int MAX_CHAIN    = 2;
  static constexpr int MAX_WIDTH    = PANEL_WIDTH * MAX_CHAIN;

  bool begin(const DP3265SConfig& cfg = DP3265SConfig());
  void stop();

  // Active dimensions based on chain_count (128x64 or 256x64)
  int width() const;
  int height() const { return PANEL_HEIGHT; }

  // Direct RGB888 back-buffer access: offset = (y * width() + x) * 3
  uint8_t* getBackBuffer();
  bool isSwapDone() const;

  // Present the drawn back buffer cleanly at the next frame boundary (tear-free)
  void show();

  // Basic drawing primitives (RGB 0..255)
  void clear(uint8_t r = 0, uint8_t g = 0, uint8_t b = 0);
  void setPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b);
  void fillRect(int x, int y, int w, int h, uint8_t r, uint8_t g, uint8_t b);
  void drawRect(int x, int y, int w, int h, uint8_t r, uint8_t g, uint8_t b);
  void drawLine(int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b);
  void drawCircle(int cx, int cy, int radius, uint8_t r, uint8_t g, uint8_t b);

  // Built-in 5x7 ASCII text (no external font dependency required)
  void drawChar5x7(int x, int y, char c, uint8_t r, uint8_t g, uint8_t b, uint8_t scale = 1);
  void drawText5x7(int x, int y, const char* text, uint8_t r, uint8_t g, uint8_t b, uint8_t scale = 1);

  // Runtime controls (safe while DMA runs)
  void setBrightness(uint8_t brightness);
  void setPower(bool on);
  void setChainCount(uint8_t count);
  void setChainFlipX(bool flip);
  void setChReverse(bool rev);
  void setInitMode(DP3265SInitMode mode);
  void setGain(uint8_t gain);
  void setClockDiv(uint8_t div);       // Clamped to 4..40 (160MHz / div)
  void setClockInvert(bool invert);
  void setReinitIntervalMs(uint32_t ms);
  void requestReinit();                // Re-send register init on next frame boundary

  DP3265SConfig getConfig() const;
  DP3265SStats  getStats() const;
  static const char* initModeName(DP3265SInitMode mode);

private:
  uint8_t* drawBuf_ = nullptr;
  uint8_t  brightness_ = 140;
  bool     powered_ = true;
};
