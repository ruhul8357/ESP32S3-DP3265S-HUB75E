// ============================================================================
// 01_BasicColors.ino
// Cycles Solid Red, Green, Blue, White, Color Bars, and a Pixel Grid across
// single (128x64) or dual-chained (256x64) DP3265S 1/32-scan HUB75E panels.
//
// Great for verifying:
//   - Power & HUB75E pinout
//   - Inter-panel 16-pin ribbon cable (all R1/G1/B1/R2/G2/B2 channels)
//   - Left/right panel chaining order (chain_flip_x)
// ============================================================================

#include <Arduino.h>
#include <DP3265SMatrix.h>

DP3265SMatrix matrix;

static int stage = 0;
static uint32_t lastSwitchMs = 0;

static void drawColorBars() {
  const uint8_t bars[8][3] = {
    {255, 255, 255}, {255, 255, 0}, {0, 255, 255}, {0, 255, 0},
    {255, 0, 255},   {255, 0, 0},   {0, 0, 255},   {0, 0, 0}
  };
  const int barW = matrix.width() / 8;
  for (int i = 0; i < 8; ++i) {
    matrix.fillRect(i * barW, 0, barW, matrix.height(), bars[i][0], bars[i][1], bars[i][2]);
  }
}

static void drawGrid() {
  matrix.clear(0, 0, 0);
  for (int x = 0; x < matrix.width(); x += 16) {
    matrix.drawLine(x, 0, x, matrix.height() - 1, 0, 180, 255);
  }
  for (int y = 0; y < matrix.height(); y += 16) {
    matrix.drawLine(0, y, matrix.width() - 1, y, 0, 180, 255);
  }
  // Highlight center seam between panel 1 and panel 2 (if chained)
  if (matrix.width() == 256) {
    matrix.drawLine(127, 0, 127, 63, 255, 255, 0);
    matrix.drawLine(128, 0, 128, 63, 255, 0, 0);
  }
  matrix.drawRect(0, 0, matrix.width(), matrix.height(), 255, 255, 255);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  DP3265SConfig cfg;
  cfg.chain_count = 2;              // Change to 1 for a single 128x64 panel
  cfg.brightness  = 120;            // Safe starting brightness (0..255)
  cfg.clk_div     = 24;             // 6.67 MHz (clean over jumper wires)
  cfg.pins        = DP3265SPins::waveshareRGBMatrix();

  if (!matrix.begin(cfg)) {
    Serial.println("[ERROR] DP3265SMatrix::begin() failed!");
    while (true) delay(1000);
  }
  Serial.println("[OK] 01_BasicColors started.");
}

void loop() {
  const uint32_t now = millis();
  if (now - lastSwitchMs < 3000) {
    delay(20);
    return;
  }
  lastSwitchMs = now;

  switch (stage) {
    case 0: Serial.println("RED");        matrix.clear(255, 0, 0);     break;
    case 1: Serial.println("GREEN");      matrix.clear(0, 255, 0);     break;
    case 2: Serial.println("BLUE");       matrix.clear(0, 0, 255);     break;
    case 3: Serial.println("WHITE");      matrix.clear(255, 255, 255); break;
    case 4: Serial.println("COLOR BARS"); drawColorBars();             break;
    case 5: Serial.println("GRID");       drawGrid();                  break;
  }
  matrix.show();

  DP3265SStats st = matrix.getStats();
  Serial.printf("  fps=%lu.%lu underruns=%lu max_fill=%luus\n",
                (unsigned long)(st.fps_x10 / 10),
                (unsigned long)(st.fps_x10 % 10),
                (unsigned long)st.underruns,
                (unsigned long)st.max_fill_us);

  stage = (stage + 1) % 6;
}
