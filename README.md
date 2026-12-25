# ESP32S3-DP3265S-HUB75E

Hardware **`LCD_CAM` (16-bit i8080) + circular GDMA** driver library for **DP3265S / ICND1065SAP 1/32-scan S-PWM HUB75E** LED matrix panels on **ESP32-S3** — verified on the **Waveshare ESP32-S3-RGB-Matrix (N32R16)** driving both single (`128×64`) and dual-chained (`256×64`) panels.

> **Why a dedicated driver?**
> Standard BCM libraries (such as `ESP32-HUB75-MatrixPanel-DMA`) do not send DP3265S LAT-width register initialization commands or continuous interleaved `OE`/`A-E` S-PWM frame pulses, so DP3265S panels remain blank or severely corrupted. This library implements the full DP3265S 14-bit S-PWM protocol directly in ESP32-S3 `LCD_CAM` + GDMA hardware with **zero external library dependencies**.

---

## Features

- **Reliable Cold-Boot Init:** Sends a slow `~500 kHz` GPIO bit-banged 13-register DP3265S initialization (with `50 µs` inter-register gaps and `2 ms` settle) *before* starting high-speed `LCD_CAM` DMA.
- **Zero-Flicker Hardware Streaming:** Continuous circular **GDMA** ring (`4 × 8 KB` internal DMA SRAM, zero PSRAM stalls, `underruns = 0`).
- **Continuous Interleaved `OE` + `A-E` Sync:** Every 128-DCLK row period embeds `A-E` address setup margin (`2` clocks) and `W12`/`W4` `OE` sync pulses inside the pixel stream.
- **True 14-Bit Color:** Gamma `2.2` lookup table (`0..16383`) with double-buffered **RGB888** framebuffer and tear-free frame-boundary swaps.
- **Single or Dual Chained Panels:** Works with `1` panel (`128×64`) or `2` chained panels (`256×64`).
- **Built-In Graphics & Font:** `setPixel`, `fillRect`, `drawRect`, `drawLine`, `drawCircle`, and built-in `5×7` ASCII text (no Adafruit GFX required).
- **Custom Pin Support:** Default `DP3265SPins::waveshareRGBMatrix()` preset plus custom pin struct for any ESP32-S3 board.
- **Optional `ICND1065SAP` Support:** Runtime-selectable `DP3265S_INIT_DP3265S`, `DP3265S_INIT_ICND1065`, or `DP3265S_INIT_BOTH`.

---

## Supported Hardware

- **MCU Boards:**
  - **Waveshare ESP32-S3-RGB-Matrix** (`ESP32-S3-WROOM-2-N32R16V`, 32 MB Octal Flash, 16 MB Octal PSRAM) — default pinout included.
  - Any **ESP32-S3** dev board with 14 free output GPIOs (HUB75E buffered to 5V via 74HC245 recommended).
- **LED Matrix Panels:**
  - `128×64`, `1/32` scan (`32S`), `HUB75E` connector using **DP3265S / DP3265** (and mixed **ICND1065SAP**) 16-channel S-PWM driver ICs.

---

## Default Wiring & Pinout (Waveshare ESP32-S3-RGB-Matrix)

| HUB75E Signal | ESP32-S3 GPIO | HUB75E Signal | ESP32-S3 GPIO |
| :--- | :---: | :--- | :---: |
| `R1` (Upper Red) | `4` | `A` (Row bit 0) | `18` |
| `G1` (Upper Green) | `5` | `B` (Row bit 1) | `8` |
| `B1` (Upper Blue) | `6` | `C` (Row bit 2) | `3` |
| `R2` (Lower Red) | `7` | `D` (Row bit 3) | `42` |
| `G2` (Lower Green) | `15` | `E` (Row bit 4) | `9` |
| `B2` (Lower Blue) | `16` | `CLK` (`DCLK`) | `41` |
| `OE` (Active HIGH) | `2` | `LAT` (`LE`/`STB`) | `40` |

> **Power & Ground:** Always tie **5V PSU `GND`** and **ESP32-S3 `GND`** together. Use a regulated **5V DC** supply rated for your panel count (recommended: **5V 10A+** for two `128×64` panels at higher brightness).

---

## Safe Power-On & Power-Off Procedure

Follow this sequence every time to prevent dark boots and protect driver ICs:

### Powering ON
1. Verify all 16-pin HUB75E ribbon cables are firmly seated with **notch / Pin 1 aligned** (and no bent pins).
2. Switch **ON the 5V DC panel power supply** first.
3. Wait **~1 second** for the panel power rails to stabilize.
4. Connect / power **ON the ESP32-S3 controller board**.
   - On boot, the library waits `50 ms`, executes the slow `~500 kHz` 13-register DP3265S init, waits `2 ms`, and starts continuous `LCD_CAM + GDMA` output automatically.

### Powering OFF
1. Disconnect / power **OFF the ESP32-S3 controller board** first (prevents driving logic signals into unpowered panels).
2. Switch **OFF the 5V DC panel power supply**.

> **Warning — Never Hot-Swap Cables:**
> Always power **both** the controller and 5V PSU **OFF** before plugging, unplugging, or reseating any 16-pin HUB75E ribbon cable.

> **Panel Power-Cycled While Controller Stayed On?**
> Because `reinit_ms = 0` disables periodic re-init (to avoid 1 Hz white flashes), if you cycle the panel's 5V PSU while the ESP32-S3 stays powered via USB, press the controller's **`RESET`** button or call `matrix.requestReinit()`.

---

## Installation

### PlatformIO
Copy this folder into your project's `lib/` directory (or add it via `lib_deps` Git URL):

```ini
[env:waveshare-esp32s3]
platform = espressif32
framework = arduino
board = esp32-s3-devkitc-1
board_build.arduino.memory_type = opi_opi
board_build.flash_mode = qio
board_upload.flash_size = 32MB
build_flags =
    -DBOARD_HAS_PSRAM
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1
lib_deps =
    https://github.com/ruhul8357/ESP32S3-DP3265S-HUB75E.git
```

### Arduino IDE
1. Download this repository as a `.ZIP`.
2. Go to **Sketch → Include Library → Add .ZIP Library...**
3. Select board **ESP32S3 Dev Module** (with Octal Flash/PSRAM `OPI` enabled for N32R16 boards).
4. Open an example from **File → Examples → ESP32S3-DP3265S-HUB75E**.

---

## Quick Start

```cpp
#include <Arduino.h>
#include <DP3265SMatrix.h>

DP3265SMatrix matrix;

void setup() {
  DP3265SConfig cfg;
  cfg.chain_count = 2;    // 1 = 128x64, 2 = 256x64
  cfg.brightness  = 140;  // 0..255
  cfg.clk_div     = 24;   // 160 MHz / 24 = 6.67 MHz (~25.4 FPS, clean over jumpers)
  cfg.pins        = DP3265SPins::waveshareRGBMatrix();

  matrix.begin(cfg);
}

void loop() {
  matrix.clear(0, 0, 0);
  matrix.drawRect(0, 0, matrix.width(), matrix.height(), 0, 180, 255);
  matrix.drawText5x7(12, 28, "HELLO DP3265S!", 255, 220, 0, 2);
  matrix.show();
  delay(100);
}
```

### Included Example Sketches
| Sketch | Purpose |
| :--- | :--- |
| [`01_BasicColors.ino`](examples/01_BasicColors/01_BasicColors.ino) | Cycles Red, Green, Blue, White, Color Bars, and Grid — best first test to verify wiring and ribbon cables. |
| [`02_TextAndGraphics.ino`](examples/02_TextAndGraphics/02_TextAndGraphics.ino) | RGB888 gradients, animated bar, circles, and live uptime/FPS readout. |
| [`03_LiveSerialTuning.ino`](examples/03_LiveSerialTuning/03_LiveSerialTuning.ino) | Interactive Serial CLI (`115200` baud) to tune `clk`, `phase`, `flip`, `chrev`, `gain`, `init`, `chain`, and patterns live. |

---

## API Reference

| Method | Description |
| :--- | :--- |
| `bool begin(const DP3265SConfig& cfg)` | Runs slow cold-boot init (optional), allocates DMA buffers, starts `LCD_CAM + GDMA`. |
| `void stop()` | Stops DMA task and releases allocated buffers. |
| `int width() const` / `int height() const` | Active resolution (`128×64` or `256×64`). |
| `uint8_t* getBackBuffer()` | Direct pointer to writable RGB888 buffer (`(y * width + x) * 3`). |
| `void show()` | Copies drawn buffer (with brightness scaling) and requests tear-free swap at frame boundary. |
| `void clear(r, g, b)` | Fills canvas with RGB color (`0..255`). |
| `void setPixel(x, y, r, g, b)` | Sets one RGB888 pixel. |
| `void fillRect(x, y, w, h, r, g, b)` | Draws filled rectangle. |
| `void drawRect(x, y, w, h, r, g, b)` | Draws rectangle outline. |
| `void drawLine(x0, y0, x1, y1, r, g, b)` | Draws Bresenham line. |
| `void drawCircle(cx, cy, r, cr, cg, cb)` | Draws circle outline. |
| `void drawText5x7(x, y, text, r, g, b, scale)` | Renders built-in uppercase 5×7 ASCII text. |
| `void setBrightness(uint8_t)` | Adjusts software RGB888 master brightness (`0..255`). |
| `void setPower(bool on)` | Blanks/restores output without losing register state. |
| `void setChainCount(1\|2)` | Switches between `128×64` and `256×64` (triggers re-init). |
| `void setChainFlipX(bool)` | Flips left/right panel chaining order. |
| `void setChReverse(bool)` | Reverses 16-pixel intra-IC channel order (`OUT0..15`). |
| `void setClockDiv(uint8_t)` | Sets `DCLK = 160 MHz / div` (`4..40`). |
| `void setClockInvert(bool)` | Inverts `LCD_PCLK` output edge. |
| `void setGain(uint8_t)` | Sets DP3265S `REG08` current gain (`0x7F` default). |
| `void setInitMode(DP3265SInitMode)` | Selects `DP3265S`, `ICND1065`, or `BOTH` init mode. |
| `void requestReinit()` | Queues a register re-init on the next frame boundary. |
| `DP3265SStats getStats() const` | Returns `frames`, `fps_x10`, `underruns`, `max_fill_us`, and memory stats. |

---

## Troubleshooting

| Symptom | Likely Cause & Fix |
| :--- | :--- |
| **Panel completely dark after power-on** | Ensure **5V PSU is ON before ESP32-S3 boots**. Keep `slow_boot_init = true` (default). Verify 5.0V DC at the panel's `VCC`/`GND` terminals. |
| **Horizontal shaking / scrambled columns** | Loose/long jumper wires at high clock. Keep `clk_div = 24` (`6.67 MHz`) and `drive_cap = 2`. Use a **short flat 16-pin IDC ribbon** if raising to `10 MHz` (`clk_div = 16`). |
| **One half of chained panel missing one color (e.g., top-half black in Solid Green/Blue)** | Check/replace the **inter-panel 16-pin ribbon cable** (`OUTPUT` → `INPUT`) with power OFF, and verify Pin 1 / notch orientation. |
| **Panels left/right swapped or mirrored 16 px columns** | Toggle `chain_flip_x` (`true`/`false`) or `ch_reverse` (`true`/`false`) via `03_LiveSerialTuning.ino`. |
| **Periodic 1 Hz white flash** | Ensure `reinit_ms = 0` (default). |
| **Should I set `PWM Groups (REG03)` to `128`?** | **No.** Keep `64` (`0x033F`). Doubling to `128` halves FPS and increases visible flicker without improving color accuracy. |

---

## Deep Technical Documentation

See [`docs/TECHNICAL_REFERENCE.md`](docs/TECHNICAL_REFERENCE.md) for:
- DP3265S S-PWM framing (`VSYNC`, `PRE_ACT`, `WR_CFG`, `DAT_LAT`, `W12`/`W4` `OE` sync)
- Complete 13-register initialization table & `ICND1065SAP` notes
- ESP32-S3 `LCD_CAM` + circular GDMA descriptor math and memory footprint
- Bit-transposition LUT (`dp3265s_gamma8_to_14`) and timing budgets

---

## Credits & Acknowledgements

- **[mrcodetastic/ESP32-HUB75-MatrixPanel-DMA](https://github.com/mrcodetastic/ESP32-HUB75-MatrixPanel-DMA)** — foundational ESP32-S3 HUB75E `LCD_CAM` + GDMA architecture and inspiration that made this library possible.
- `angyalr/rpi-rgb-led-matrix_pwm_DP3265S` and `nimakolahi/hub75-icn1065` — DP3265S / ICND1065SAP S-PWM register and timing references.

---

## License

Released under the [MIT License](LICENSE) by **ruhul8357**.
