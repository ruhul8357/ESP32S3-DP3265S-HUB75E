# Technical Reference — DP3265S / ICND1065SAP on ESP32-S3 `LCD_CAM` + GDMA

This document details the low-level protocol, register configuration, hardware peripheral setup, and timing math implemented in [`src/DP3265SMatrix.cpp`](../src/DP3265SMatrix.cpp).

---

## 1. Why Standard HUB75 BCM Drivers Fail on DP3265S

Conventional HUB75 LED panels use plain shift registers (e.g., `ICN2037`, `FM6126A`). The host manually shifts 1-bit planes and pulses `OE` LOW to modulate brightness (Binary Code Modulation, BCM).

**DP3265S** (and compatible **S-PWM** drivers like **ICND1065SAP**) are completely different:
1. They contain **internal frame SRAM** and an internal **14-bit S-PWM engine**.
2. **`LAT` (`LE`/`STB`) pulse width (in `DCLK` cycles)** encodes command opcodes — NOT just a single latch edge.
3. **`OE` (`ROW`/`RCLK`) is active HIGH** and acts as a **row-sync / GCLK frame trigger**, not a raw dimming enable.
4. They require a **13-register initialization sequence** after power-on before they output any light.
5. Pixel data is **14-bit grayscale** (shifted inside a 16-`DCLK` word), **MSB first**.

---

## 2. Command Encoding (LAT Pulse Width in `DCLK` Cycles)

| Command | `LAT` HIGH Cycles | Post-`LAT` Fill `DCLK`s | Purpose |
| :--- | :---: | :---: | :--- |
| **`DAT_LAT`** | `1` | `0` | Latch shifted 16-bit grayscale word for all chips on the current channel. |
| **`VSYNC`** | `3` | `16` | Frame start / reset internal SRAM write pointer & display group counter. |
| **`WR_CFG`** | `5` (last 5 bits of last chip) | `0` | Write 16-bit configuration register across all chained chips. |
| **`PRE_ACT`** | `14` | `0` | Unlock/enable next `WR_CFG` register write. |

---

## 3. DP3265S Rev2.3 13-Register Initialization Table (`1/32` Scan)

Each register write is preceded by **`VSYNC` (3 LAT + 16 DCLKs)** and **`PRE_ACT` (14 LAT)**.

| Index | Register Word | Field / Function |
| :---: | :---: | :--- |
| `0` | `0x1100` | `REG11`: Compatibility mode init |
| `1` | `0x021F` | `REG02`: `LINE_SET = 32` scan (`31 = 0x1F`) |
| `2` | `0x033F` | `REG03`: `GROUP_SET = 64` PWM groups per frame (`63 = 0x3F`) |
| `3` | `0x043F` | `REG04`: `PWM_WIDTH = 256` levels per row |
| `4` | `0x0504` | `REG05`: `DISSHD_TIME` (short dead-time) |
| `5` | `0x0642` | `REG06`: `PLL_DIV` (`div = 3`) |
| `6` | `0x0700` | `REG07`: Reserved / gamma mode |
| `7` | `0x087F` | `REG08`: `IGAIN` current gain (`0x0800 \| cfg.gain`; `0x7F` = safe 100%) |
| `8` | `0x0960` | `REG09`: Coupling / low-gray optimization |
| `9` | `0x0ABE` | `REG0A`: Coupling / ghosting elimination |
| `10` | `0x0B8B` | `REG0B`: Current / slew-rate optimization |
| `11` | `0x0C08` | `REG0C`: Miscellaneous control |
| `12` | `0x0D12` | `REG0D`: Timing optimization |

### Cold-Boot Timing Requirement
On a **cold 5V power-on**, sending all 13 register writes back-to-back at `6.67 MHz` inside GDMA can fail to latch inside the chips, leaving the panel completely dark.
Running `slow_bitbang_dp3265s_init()` first solves this completely:
- `50 ms` rail stabilization delay
- `~500 kHz` GPIO clock (`1 µs` high, `1 µs` low)
- `50 µs` gap between registers
- `2 ms` settle delay before attaching `LCD_CAM`

### Optional Mixed-IC (`ICND1065SAP`) Support
Some panels mix `ICND1065SAP` chips alongside `DP3265S`. `DP3265S_INIT_ICND1065` / `DP3265S_INIT_BOTH` wrap 22 per-channel (`R/G/B`) registers between unlock (`0x00AA`, `0x01AA`) and lock (`0x0055`, `0x0155`) words, with `0x021F` for `1/32` scan and `0x1C60 | (gain >> 3)` for gain.

> **Note:** On pure `DP3265S` panels, `DP3265S_INIT_DP3265S` (default) is safest for cold boot.

---

## 4. `OE` / `A-E` Interleaved S-PWM Row Timing

Inside every `128`-`DCLK` row display period (`kRowPeriodClks = 128`):

```text
DCLK:  0  1  2  3  4  5  6  7  8  9 10 11 12 13 14 ... 127
A-E : [---------- row address (0..31) settled -----------]
OE  :  0  0 [==== W4 (4 clk) ====]  0  0  0  0  0  ...   0   (normal rows)
OE  :  0  0 [============== W12 (12 clk) =========] ...   0   (group 0, row 0)
```

- **`kOeSetupClks = 2`:** Two-clock margin after `A-E` transitions before `OE` rises — eliminates row-bleed / ghosting.
- **`kOeW12Clks = 12`:** Sync pulse on `disp_row == 0` of group 0.
- **`kOeW4Clks = 4`:** Sync pulse on all remaining rows/groups.
- Pixel RGB data sits in `DCLK` positions `2..15` (`14` data bits, MSB `bit 13` → LSB `bit 0`), with `DAT_LAT` asserted on `DCLK 15` of the last chip in the chain.

---

## 5. `LCD_CAM` 16-Bit Parallel Word Layout

| Bit | Signal | Default Waveshare GPIO |
| :---: | :--- | :---: |
| `0..2` | `R1`, `G1`, `B1` | `4`, `5`, `6` |
| `3..5` | `R2`, `G2`, `B2` | `7`, `15`, `16` |
| `6..10` | `A`, `B`, `C`, `D`, `E` | `18`, `8`, `3`, `42`, `9` |
| `11` | `LAT` | `40` |
| `12` | `OE` (active HIGH) | `2` |
| `13..15` | Unused | `-1` |
| `PCLK` | `CLK` (`DCLK`) | `41` |

### `LCD_CAM` Clock Math
$$\text{DCLK} = \frac{160\,\text{MHz}}{\text{clk\_div}}$$

Each frame contains **`kGroupsPerFrame = 64`** slots × **`32`** rows × **`128`** `DCLK`s = **`262,144` `DCLK`s** (+ `64` `VSYNC` pad clocks):

| `clk_div` | `DCLK` | Approx. Frame Rate | Notes |
| :---: | :---: | :---: | :--- |
| `16` | `10.00 MHz` | `~38.1 FPS` | Best with short flat IDC ribbon cables |
| `20` | `8.00 MHz` | `~30.5 FPS` | Good balance for short wiring |
| **`24` (default)** | **`6.67 MHz`** | **`~25.4 FPS`** | Rock-solid over unshielded Dupont jumper wires |
| `32` | `5.00 MHz` | `~19.1 FPS` | Ultra-conservative fallback |

### Why `REG03 = 64` (Not `128`)
Setting `REG03` to `128` (`0x037F`) doubles the number of display-scan groups per frame:
- Cuts frame rate in **half** (e.g., `25.4 FPS` → `~12.7 FPS`), causing severe visible flicker.
- Increases PWM cycle latency with **zero** improvement in color accuracy or stability.

---

## 6. Circular GDMA Ring & Memory Footprint

| Buffer | Size | Memory Region | Purpose |
| :--- | :---: | :--- | :--- |
| `s_descs` (`16` × `lldesc_t`) | `192 B` | Internal DMA SRAM | Circular linked list (`4` slots × `4` descriptors × `2048 B`) |
| `s_slot_buf[0..3]` (`4 × 8 KB`) | `32 KB` | Internal DMA SRAM | Active ping-pong pixel/command DMA slots |
| `s_idle_w4_buf` | `8 KB` | Internal DMA SRAM | Precomputed zero-copy `W4` idle-scan slot |
| `s_fb[0..1]` (RGB888 double-buf) | `96 KB` | Internal SRAM (PSRAM fallback) | Tear-free display front/back buffers (`256×64×3` each) |
| `drawBuf_` (RGB888 canvas) | `48 KB` | Internal SRAM (PSRAM fallback) | User drawing canvas |

The DMA refill task runs pinned to **Core 1** at priority `configMAX_PRIORITIES - 2`, waking only on GDMA EOF interrupts. Typical worst-case slot refill time is **`~300–420 µs`** (well under the slot playback period of `~614 µs` at `6.67 MHz`, maintaining **`underruns = 0`**).

---

## 7. Gamma `2.2` Bit-Transposition LUT

`dp3265s_gamma8_to_14[256]` maps sRGB `0..255` to linear 14-bit `0..16383`:

$$g(v) = \operatorname{round}\!\left(\left(\frac{v}{255}\right)^{2.2} \cdot 16383\right)$$

At init, `init_oe_ae_tables()` expands `dp3265s_gamma8_to_14[v]` into `s_spread[4][256]` (4 KB LUT) for branchless 4-`DCLK`-at-a-time RGB bit transposition directly inside the `IRAM_ATTR` row encoder.

---

## 8. Credits & Protocol References

- **[mrcodetastic/ESP32-HUB75-MatrixPanel-DMA](https://github.com/mrcodetastic/ESP32-HUB75-MatrixPanel-DMA)** — core inspiration and ESP32-S3 `LCD_CAM` + GDMA parallel-output design reference.
- Protocol timing and register layout verified against the DP3265S Rev2.3 specification and open-source S-PWM community work (`angyalr/rpi-rgb-led-matrix_pwm_DP3265S` and `nimakolahi/hub75-icn1065`).
