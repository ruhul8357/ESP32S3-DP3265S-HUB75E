// ============================================================================
// 02_TextAndGraphics.ino
// Demonstrates RGB888 gradients, lines, rectangles, circles, and built-in
// 5x7 ASCII text across a seamless 256x64 DP3265S HUB75E LED matrix.
// ============================================================================

#include <Arduino.h>
#include <DP3265SMatrix.h>

DP3265SMatrix matrix;

void setup() {
  Serial.begin(115200);
  delay(500);

  DP3265SConfig cfg;
  cfg.chain_count = 2;              // 1 for 128x64, 2 for 256x64
  cfg.brightness  = 140;
  cfg.clk_div     = 24;             // 6.67 MHz DCLK (~25.4 FPS)
  cfg.pins        = DP3265SPins::waveshareRGBMatrix();

  if (!matrix.begin(cfg)) {
    Serial.println("[ERROR] DP3265SMatrix::begin() failed!");
    while (true) delay(1000);
  }
  Serial.println("[OK] 02_TextAndGraphics started.");
}

void loop() {
  static uint32_t frame = 0;
  const uint32_t t = millis() / 100;
  const int w = matrix.width();
  const int h = matrix.height();

  matrix.clear(0, 0, 0);

  // Subtle horizontal color bar at top & bottom
  for (int x = 0; x < w; ++x) {
    uint8_t r = (uint8_t)((x + t * 3) & 0xFF);
    uint8_t g = (uint8_t)((x * 2 + 85) & 0xFF);
    uint8_t b = (uint8_t)((255 - x + t * 2) & 0xFF);
    matrix.setPixel(x, 0, r, g, b);
    matrix.setPixel(x, h - 1, b, r, g);
  }

  // Title text
  matrix.drawText5x7(10, 6, "DP3265S LCD_CAM + GDMA", 0, 220, 255, 1);

  // Animated progress bar
  int barW = (int)((frame * 4) % (w - 20));
  matrix.drawRect(10, 20, w - 20, 8, 80, 120, 180);
  matrix.fillRect(11, 21, barW, 6, 40, 255, 120);

  // Moving circle across both panels
  int cx = 20 + (int)((frame * 3) % (w - 40));
  matrix.drawCircle(cx, 46, 10, 255, 180, 0);
  matrix.drawCircle(cx, 46, 5, 255, 60, 80);

  // Live uptime & FPS readout
  DP3265SStats st = matrix.getStats();
  char buf[48];
  snprintf(buf, sizeof(buf), "UP:%lus FPS:%lu.%lu",
           (unsigned long)(millis() / 1000),
           (unsigned long)(st.fps_x10 / 10),
           (unsigned long)(st.fps_x10 % 10));
  matrix.drawText5x7(10, 52, buf, 255, 255, 255, 1);

  matrix.show();
  ++frame;
  delay(40);
}
