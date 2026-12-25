// ============================================================================
// 03_LiveSerialTuning.ino
// Interactive Serial CLI (115200 baud) for tuning panel chain order,
// clock divider, clock phase, IC init mode, gain, brightness, and patterns.
// ============================================================================

#include <Arduino.h>
#include <DP3265SMatrix.h>

DP3265SMatrix matrix;

static int currentPattern = 0; // 0=bars, 1=red, 2=green, 3=blue, 4=white, 5=grid
static char cmdBuf[96];
static size_t cmdLen = 0;

static void renderPattern(int pat) {
  const int w = matrix.width();
  const int h = matrix.height();
  switch (pat) {
    case 1: matrix.clear(255, 0, 0); break;
    case 2: matrix.clear(0, 255, 0); break;
    case 3: matrix.clear(0, 0, 255); break;
    case 4: matrix.clear(255, 255, 255); break;
    case 5:
      matrix.clear(0, 0, 0);
      for (int x = 0; x < w; x += 16) matrix.drawLine(x, 0, x, h - 1, 0, 180, 255);
      for (int y = 0; y < h; y += 16) matrix.drawLine(0, y, w - 1, y, 0, 180, 255);
      matrix.drawRect(0, 0, w, h, 255, 255, 255);
      break;
    default: {
      const uint8_t bars[8][3] = {
        {255,255,255},{255,255,0},{0,255,255},{0,255,0},
        {255,0,255},{255,0,0},{0,0,255},{0,0,0}
      };
      int bw = w / 8;
      for (int i = 0; i < 8; ++i) matrix.fillRect(i * bw, 0, bw, h, bars[i][0], bars[i][1], bars[i][2]);
      matrix.drawText5x7(6, 6, "TUNING OK", 0, 0, 0, 1);
      break;
    }
  }
  matrix.show();
}

static void printHelp() {
  Serial.println("\n=== DP3265S Live Tuning CLI ===");
  Serial.println("  help              - Show commands");
  Serial.println("  status            - Print config & DMA stats");
  Serial.println("  pat <0..5>        - 0=bars 1=red 2=green 3=blue 4=white 5=grid");
  Serial.println("  b <0..255>        - Brightness");
  Serial.println("  chain <1|2>       - Panel count (128x64 or 256x64)");
  Serial.println("  flip <0|1>        - Chain horizontal flip");
  Serial.println("  chrev <0|1>       - Intra-IC 16px channel reverse");
  Serial.println("  clk <4..40>       - Clock divider (160MHz/div; 24=6.67MHz, 16=10MHz)");
  Serial.println("  phase <0|1>       - Invert DCLK polarity");
  Serial.println("  gain <0..255>     - DP3265S REG08 current gain (default 127)");
  Serial.println("  init <dp|icn|both>- IC init mode & trigger re-init");
  Serial.println("  reinit            - Trigger register re-init now\n");
}

static void printStatus() {
  DP3265SConfig c = matrix.getConfig();
  DP3265SStats  s = matrix.getStats();
  uint32_t khz = 160000u / c.clk_div;
  Serial.printf("[cfg] chain=%u(%dx%d) flip=%d chrev=%d init=%s gain=0x%02X clk=%u(%lu.%luMHz) phase=%d bri=%u\n",
                c.chain_count, matrix.width(), matrix.height(),
                c.chain_flip_x ? 1 : 0, c.ch_reverse ? 1 : 0,
                DP3265SMatrix::initModeName(c.init_mode), c.gain,
                c.clk_div, (unsigned long)(khz / 1000), (unsigned long)((khz % 1000) / 100),
                c.clk_invert ? 1 : 0, c.brightness);
  Serial.printf("[dma] frames=%lu fps=%lu.%lu underruns=%lu max_fill=%luus eof=%lu\n",
                (unsigned long)s.frames,
                (unsigned long)(s.fps_x10 / 10), (unsigned long)(s.fps_x10 % 10),
                (unsigned long)s.underruns, (unsigned long)s.max_fill_us,
                (unsigned long)s.dma_eof_count);
}

static void handleCmd(char* line) {
  while (*line == ' ') ++line;
  if (!*line) return;
  char* arg = line;
  while (*arg && *arg != ' ') ++arg;
  if (*arg) { *arg++ = '\0'; while (*arg == ' ') ++arg; }

  if (strcmp(line, "help") == 0) printHelp();
  else if (strcmp(line, "status") == 0) printStatus();
  else if (strcmp(line, "pat") == 0) { currentPattern = constrain(atoi(arg), 0, 5); renderPattern(currentPattern); }
  else if (strcmp(line, "b") == 0) { matrix.setBrightness((uint8_t)constrain(atoi(arg), 0, 255)); renderPattern(currentPattern); }
  else if (strcmp(line, "chain") == 0) { matrix.setChainCount((uint8_t)constrain(atoi(arg), 1, 2)); renderPattern(currentPattern); }
  else if (strcmp(line, "flip") == 0) matrix.setChainFlipX(atoi(arg) != 0);
  else if (strcmp(line, "chrev") == 0) matrix.setChReverse(atoi(arg) != 0);
  else if (strcmp(line, "clk") == 0) matrix.setClockDiv((uint8_t)constrain(atoi(arg), 4, 40));
  else if (strcmp(line, "phase") == 0) matrix.setClockInvert(atoi(arg) != 0);
  else if (strcmp(line, "gain") == 0) matrix.setGain((uint8_t)constrain(atoi(arg), 0, 255));
  else if (strcmp(line, "reinit") == 0) matrix.requestReinit();
  else if (strcmp(line, "init") == 0) {
    if (strcmp(arg, "icn") == 0) matrix.setInitMode(DP3265S_INIT_ICND1065);
    else if (strcmp(arg, "both") == 0) matrix.setInitMode(DP3265S_INIT_BOTH);
    else matrix.setInitMode(DP3265S_INIT_DP3265S);
  } else {
    Serial.printf("Unknown command: %s (type 'help')\n", line);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  DP3265SConfig cfg;
  if (!matrix.begin(cfg)) {
    Serial.println("[ERROR] DP3265SMatrix::begin() failed!");
    while (true) delay(1000);
  }
  renderPattern(currentPattern);
  printHelp();
  printStatus();
}

void loop() {
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch == '\r' || ch == '\n') {
      if (cmdLen > 0) { cmdBuf[cmdLen] = '\0'; handleCmd(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1 && ch >= 0x20 && ch <= 0x7E) {
      cmdBuf[cmdLen++] = (char)ch;
    }
  }
  delay(5);
}
