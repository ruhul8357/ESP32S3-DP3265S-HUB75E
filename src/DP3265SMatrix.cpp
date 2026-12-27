#include "DP3265SMatrix.h"
#include "DP3265SColorLut.h"

#include <stdlib.h>
#include <string.h>

#include <driver/gpio.h>
#include <driver/periph_ctrl.h>
#include <esp_heap_caps.h>
#include <esp_private/gdma.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <hal/gpio_hal.h>
#include <soc/gpio_sig_map.h>
#include <soc/lcd_cam_reg.h>
#include <soc/lcd_cam_struct.h>
#include <soc/lldesc.h>

namespace {

// ============================================================================
// Signal Bit Allocation inside 16-bit LCD_CAM Parallel Word
// ============================================================================
enum LcdBusBit : uint16_t {
  BIT_R1  = (1u << 0),
  BIT_G1  = (1u << 1),
  BIT_B1  = (1u << 2),
  BIT_R2  = (1u << 3),
  BIT_G2  = (1u << 4),
  BIT_B2  = (1u << 5),
  BIT_A   = (1u << 6),
  BIT_B   = (1u << 7),
  BIT_C   = (1u << 8),
  BIT_D   = (1u << 9),
  BIT_E   = (1u << 10),
  BIT_LAT = (1u << 11),
  BIT_OE  = (1u << 12), // Active HIGH on DP3265S / ICND1065SAP
};

constexpr int kScanRows        = 32;
constexpr int kChipsPerPanel   = 8;
constexpr int kChannelsPerChip = 16;
constexpr int kGroupsPerFrame  = 64;   // REG03 = 0x033F
constexpr int kRowPeriodClks   = 128;  // DCLKs per display row
constexpr int kOeSetupClks     = 2;    // A-E setup margin before OE rising edge
constexpr int kOeW4Clks        = 4;    // Normal row sync pulse width
constexpr int kOeW12Clks       = 12;   // Group 0, Line 0 sync pulse width
constexpr int kWordsPerSlot    = kScanRows * kRowPeriodClks; // 4096 words = 8192 B
constexpr int kBytesPerSlot    = kWordsPerSlot * (int)sizeof(uint16_t);
constexpr int kNumSlots        = 8;    // 8 x 8 KB = 64 KB DMA ring (2x deeper vs SPI flash cache stalls)
constexpr int kDescPerSlot     = 4;    // 4 x 2048 B (<= DMA_MAX 4092)
constexpr int kBytesPerDesc    = kBytesPerSlot / kDescPerSlot; // 2048 B
constexpr int kTotalDescs      = kNumSlots * kDescPerSlot;
constexpr size_t kFbMaxBytes   = (size_t)DP3265SMatrix::MAX_WIDTH * DP3265SMatrix::PANEL_HEIGHT * 3u;

// DP3265S Rev2.3 13-Register Init Table (1/32 scan)
static const uint16_t kDp3265sBaseRegs[13] = {
  0x1100,  // REG11: DP3264-compat init
  0x021F,  // REG02: LINE_SET = 32 scan (31 = 0x1F)
  0x033F,  // REG03: GROUP_SET = 64 groups
  0x043F,  // REG04: PWM_WIDTH = 256 levels/row
  0x0504,  // REG05: DISSHD_TIME (short dead-time)
  0x0642,  // REG06: PLL_DIV (div=3)
  0x0700,  // REG07: Reserved / gamma mode
  0x087F,  // REG08: IGAIN (patched from cfg.gain; 0x7F = 100%)
  0x0960,  // REG09: Coupling / low-gray opt
  0x0ABE,  // REG0A: Coupling / ghost opt
  0x0B8B,  // REG0B: Current / slew opt
  0x0C08,  // REG0C: Misc
  0x0D12,  // REG0D: Misc / timing opt
};

// Optional Chipone ICND1065SAP/L Init Table (32-scan adjusted)
static const uint16_t kIcnd1065UnlockWords[2] = { 0x00AA, 0x01AA };
static const uint16_t kIcnd1065LockWords[2]   = { 0x0055, 0x0155 };

static const uint16_t kIcnd1065RegsR[22] = {
  0x0000, 0x021F, 0x0322, 0x0412, 0x0500, 0x0601, 0x0712, 0x0C10,
  0x0D02, 0x0E84, 0x0F01, 0x1040, 0x1127, 0x1800, 0x1926, 0x1C60,
  0x1D02, 0x1E71, 0x2040, 0x2101, 0x2380, 0x74A0
};
static const uint16_t kIcnd1065RegsG[22] = {
  0x0000, 0x021F, 0x0322, 0x0412, 0x0500, 0x0601, 0x0712, 0x0C10,
  0x0D04, 0x0E84, 0x0F01, 0x1040, 0x1127, 0x1800, 0x1908, 0x1C60,
  0x1D02, 0x1E92, 0x2060, 0x2101, 0x2305, 0x74A0
};
static const uint16_t kIcnd1065RegsB[22] = {
  0x0000, 0x021F, 0x0322, 0x0412, 0x0500, 0x0601, 0x0712, 0x0C10,
  0x0D03, 0x0E84, 0x0F11, 0x1040, 0x1127, 0x1800, 0x190A, 0x1C60,
  0x1D02, 0x1EB5, 0x2060, 0x2101, 0x2300, 0x74A0
};

enum FramePhase : uint8_t {
  PHASE_INIT_ICN_PART1 = 0,
  PHASE_INIT_ICN_PART2,
  PHASE_INIT_DP,
  PHASE_VSYNC_PREFIX,
  PHASE_DATA_UPLOAD,
  PHASE_IDLE_SCAN
};

static portMUX_TYPE s_cfg_mux = portMUX_INITIALIZER_UNLOCKED;
static DP3265SConfig s_cfg;
static DP3265SConfig s_frame_cfg;
static volatile bool s_reinit_requested = false;
static volatile bool s_running = false;

static gdma_channel_handle_t s_dma_chan = nullptr;
static lldesc_t* s_descs = nullptr;
static uint16_t* s_slot_buf[kNumSlots] = { nullptr };
static uint16_t* s_idle_w4_buf = nullptr;

static uint8_t* s_fb[2] = { nullptr, nullptr };
static volatile int s_front_idx = 0;
static volatile bool s_swap_pending = false;

static TaskHandle_t s_refill_task = nullptr;
static volatile uint32_t s_isr_seq = 0;
static uint32_t s_fill_seq = 0;

static uint16_t s_oe_w4[kRowPeriodClks];
static uint16_t s_oe_w12[kRowPeriodClks];
static uint16_t s_ae_mask[kScanRows];
static uint32_t s_spread[4][256];

static FramePhase s_phase = PHASE_VSYNC_PREFIX;
static int s_upload_row = 0;
static int s_idle_groups_left = 0;
static uint32_t s_last_reinit_ms = 0;
static uint32_t s_last_fps_ms = 0;
static uint32_t s_frames_in_window = 0;

static volatile uint32_t s_stat_frames = 0;
static volatile uint32_t s_stat_fps_x10 = 0;
static volatile uint32_t s_stat_eof_count = 0;
static volatile uint32_t s_stat_underruns = 0;
static volatile uint32_t s_stat_max_fill_us = 0;
static uint32_t s_stat_dma_bytes = 0;
static uint32_t s_stat_fb_bytes = 0;

static gpio_drive_cap_t to_drive_cap(uint8_t cap) {
  switch (cap) {
    case 0:  return GPIO_DRIVE_CAP_0;
    case 1:  return GPIO_DRIVE_CAP_1;
    case 3:  return GPIO_DRIVE_CAP_3;
    default: return GPIO_DRIVE_CAP_2;
  }
}

static void init_oe_ae_tables() {
  for (int i = 0; i < kRowPeriodClks; ++i) {
    s_oe_w4[i]  = (i >= kOeSetupClks && i < (kOeSetupClks + kOeW4Clks))  ? BIT_OE : 0;
    s_oe_w12[i] = (i >= kOeSetupClks && i < (kOeSetupClks + kOeW12Clks)) ? BIT_OE : 0;
  }
  for (int r = 0; r < kScanRows; ++r) {
    uint16_t m = 0;
    if (r & 0x01) m |= BIT_A;
    if (r & 0x02) m |= BIT_B;
    if (r & 0x04) m |= BIT_C;
    if (r & 0x08) m |= BIT_D;
    if (r & 0x10) m |= BIT_E;
    s_ae_mask[r] = m;
  }
  for (int v = 0; v < 256; ++v) {
    const uint16_t g = dp3265s_gamma8_to_14[v];
    s_spread[0][v] = (((uint32_t)(g >> 13) & 1u)      )
                   | (((uint32_t)(g >> 12) & 1u) <<  8)
                   | (((uint32_t)(g >> 11) & 1u) << 16)
                   | (((uint32_t)(g >> 10) & 1u) << 24);
    s_spread[1][v] = (((uint32_t)(g >>  9) & 1u)      )
                   | (((uint32_t)(g >>  8) & 1u) <<  8)
                   | (((uint32_t)(g >>  7) & 1u) << 16)
                   | (((uint32_t)(g >>  6) & 1u) << 24);
    s_spread[2][v] = (((uint32_t)(g >>  5) & 1u)      )
                   | (((uint32_t)(g >>  4) & 1u) <<  8)
                   | (((uint32_t)(g >>  3) & 1u) << 16)
                   | (((uint32_t)(g >>  2) & 1u) << 24);
    s_spread[3][v] = (((uint32_t)(g >>  1) & 1u)      )
                   | (((uint32_t)(g >>  0) & 1u) <<  8);
  }
}

static void build_idle_w4_buffer() {
  uint16_t* p = s_idle_w4_buf;
  for (int r = 0; r < kScanRows; ++r) {
    const uint16_t ae = s_ae_mask[r];
    for (int c = 0; c < kRowPeriodClks; ++c) {
      *p++ = (uint16_t)(ae | s_oe_w4[c]);
    }
  }
}

static void slow_bitbang_dp3265s_init(const DP3265SConfig& cfg) {
  const DP3265SPins& p = cfg.pins;
  const int initPins[14] = {
    p.r1, p.g1, p.b1, p.r2, p.g2, p.b2,
    p.a, p.b, p.c, p.d, p.e,
    p.clk, p.lat, p.oe
  };
  for (int pin : initPins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  delay(50);

  auto bbClk = [&]() {
    digitalWrite(p.clk, HIGH);
    delayMicroseconds(1);
    digitalWrite(p.clk, LOW);
    delayMicroseconds(1);
  };
  auto bbLatPulses = [&](int latClks, int fillClks) {
    digitalWrite(p.r1, LOW); digitalWrite(p.g1, LOW); digitalWrite(p.b1, LOW);
    digitalWrite(p.r2, LOW); digitalWrite(p.g2, LOW); digitalWrite(p.b2, LOW);
    digitalWrite(p.lat, HIGH);
    for (int i = 0; i < latClks; ++i) bbClk();
    digitalWrite(p.lat, LOW);
    for (int i = 0; i < fillClks; ++i) bbClk();
  };

  const int numChips = cfg.chain_count * kChipsPerPanel;
  for (int r = 0; r < 13; ++r) {
    uint16_t word = kDp3265sBaseRegs[r];
    if (r == 7) word = (uint16_t)(0x0800u | cfg.gain);
    bbLatPulses(3, 16);   // VSYNC + 16 fill DCLKs
    bbLatPulses(14, 0);   // PRE_ACT
    for (int chip = 0; chip < numChips; ++chip) {
      for (int bit = 15; bit >= 0; --bit) {
        const int lv = ((word >> bit) & 1u) ? HIGH : LOW;
        digitalWrite(p.r1, lv); digitalWrite(p.g1, lv); digitalWrite(p.b1, lv);
        digitalWrite(p.r2, lv); digitalWrite(p.g2, lv); digitalWrite(p.b2, lv);
        digitalWrite(p.lat, (chip == (numChips - 1) && bit < 5) ? HIGH : LOW);
        bbClk();
      }
    }
    digitalWrite(p.lat, LOW);
    digitalWrite(p.r1, LOW); digitalWrite(p.g1, LOW); digitalWrite(p.b1, LOW);
    digitalWrite(p.r2, LOW); digitalWrite(p.g2, LOW); digitalWrite(p.b2, LOW);
    delayMicroseconds(50);
  }
  delay(2);
}

static inline uint16_t* emit_lat_pulses(uint16_t* p, uint16_t* end, int lat_clks, int pad_clks) {
  for (int i = 0; i < lat_clks && p < end; ++i) *p++ = BIT_LAT;
  for (int i = 0; i < pad_clks && p < end; ++i) *p++ = 0;
  return p;
}

static inline uint16_t* emit_cfg_word_rgb(uint16_t* p, uint16_t* end,
                                          uint16_t word_r, uint16_t word_g, uint16_t word_b,
                                          int num_chips) {
  for (int chip = 0; chip < num_chips; ++chip) {
    for (int bit = 15; bit >= 0 && p < end; --bit) {
      uint16_t w = 0;
      if ((word_r >> bit) & 1u) w |= (BIT_R1 | BIT_R2);
      if ((word_g >> bit) & 1u) w |= (BIT_G1 | BIT_G2);
      if ((word_b >> bit) & 1u) w |= (BIT_B1 | BIT_B2);
      if (chip == (num_chips - 1) && bit < 5) w |= BIT_LAT;
      *p++ = w;
    }
  }
  return p;
}

static inline uint16_t* emit_cfg_word_all(uint16_t* p, uint16_t* end,
                                          uint16_t word, int num_chips) {
  return emit_cfg_word_rgb(p, end, word, word, word, num_chips);
}

static inline int align_up_words_32(int words) {
  const int rem = words & 31;
  return rem ? (words + (32 - rem)) : words;
}

static void IRAM_ATTR encode_single_row(uint16_t* dst, const uint8_t* fb, int active_w,
                                        int num_chips, int row, bool flip_x, bool ch_rev,
                                        bool first_w12, int disp_row_base) {
  const uint8_t* row_up = fb + (row * active_w * 3);
  const uint8_t* row_dn = fb + ((row + kScanRows) * active_w * 3);
  const int last_chip = num_chips - 1;

  uint16_t* out = dst;
  int word_idx = 0;

  for (int ch_idx = 0; ch_idx < kChannelsPerChip; ++ch_idx) {
    const int ch = ch_rev ? (kChannelsPerChip - 1 - ch_idx) : ch_idx;

    for (int chip = 0; chip < num_chips; ++chip) {
      const int chip_x_base = flip_x ? (chip * kChannelsPerChip)
                                     : ((last_chip - chip) * kChannelsPerChip);
      const int px_off = (chip_x_base + ch) * 3;

      const uint8_t r1 = row_up[px_off + 0];
      const uint8_t g1 = row_up[px_off + 1];
      const uint8_t b1 = row_up[px_off + 2];
      const uint8_t r2 = row_dn[px_off + 0];
      const uint8_t g2 = row_dn[px_off + 1];
      const uint8_t b2 = row_dn[px_off + 2];

      const uint32_t w0 = s_spread[0][r1] | (s_spread[0][g1] << 1) | (s_spread[0][b1] << 2)
                        | (s_spread[0][r2] << 3) | (s_spread[0][g2] << 4) | (s_spread[0][b2] << 5);
      const uint32_t w1 = s_spread[1][r1] | (s_spread[1][g1] << 1) | (s_spread[1][b1] << 2)
                        | (s_spread[1][r2] << 3) | (s_spread[1][g2] << 4) | (s_spread[1][b2] << 5);
      const uint32_t w2 = s_spread[2][r1] | (s_spread[2][g1] << 1) | (s_spread[2][b1] << 2)
                        | (s_spread[2][r2] << 3) | (s_spread[2][g2] << 4) | (s_spread[2][b2] << 5);
      const uint32_t w3 = s_spread[3][r1] | (s_spread[3][g1] << 1) | (s_spread[3][b1] << 2)
                        | (s_spread[3][r2] << 3) | (s_spread[3][g2] << 4) | (s_spread[3][b2] << 5);

      const int disp_row = disp_row_base + (word_idx >> 7);
      const uint16_t ae = s_ae_mask[disp_row & (kScanRows - 1)];
      const uint16_t lat_last = (chip == last_chip) ? BIT_LAT : 0;

      if ((word_idx & (kRowPeriodClks - 1)) == 0) {
        const uint16_t* oe_tbl = (first_w12 && disp_row == 0) ? s_oe_w12 : s_oe_w4;
        out[0]  = (uint16_t)(ae | oe_tbl[0]);
        out[1]  = (uint16_t)(ae | oe_tbl[1]);
        out[2]  = (uint16_t)(ae | oe_tbl[2]  | (w0 & 0x3Fu));
        out[3]  = (uint16_t)(ae | oe_tbl[3]  | ((w0 >>  8) & 0x3Fu));
        out[4]  = (uint16_t)(ae | oe_tbl[4]  | ((w0 >> 16) & 0x3Fu));
        out[5]  = (uint16_t)(ae | oe_tbl[5]  | ((w0 >> 24) & 0x3Fu));
        out[6]  = (uint16_t)(ae | oe_tbl[6]  | (w1 & 0x3Fu));
        out[7]  = (uint16_t)(ae | oe_tbl[7]  | ((w1 >>  8) & 0x3Fu));
        out[8]  = (uint16_t)(ae | oe_tbl[8]  | ((w1 >> 16) & 0x3Fu));
        out[9]  = (uint16_t)(ae | oe_tbl[9]  | ((w1 >> 24) & 0x3Fu));
        out[10] = (uint16_t)(ae | oe_tbl[10] | (w2 & 0x3Fu));
        out[11] = (uint16_t)(ae | oe_tbl[11] | ((w2 >>  8) & 0x3Fu));
        out[12] = (uint16_t)(ae | oe_tbl[12] | ((w2 >> 16) & 0x3Fu));
        out[13] = (uint16_t)(ae | oe_tbl[13] | ((w2 >> 24) & 0x3Fu));
        out[14] = (uint16_t)(ae | oe_tbl[14] | (w3 & 0x3Fu));
        out[15] = (uint16_t)(ae | oe_tbl[15] | ((w3 >>  8) & 0x3Fu) | lat_last);
      } else {
        out[0]  = ae;
        out[1]  = ae;
        out[2]  = (uint16_t)(ae | (w0 & 0x3Fu));
        out[3]  = (uint16_t)(ae | ((w0 >>  8) & 0x3Fu));
        out[4]  = (uint16_t)(ae | ((w0 >> 16) & 0x3Fu));
        out[5]  = (uint16_t)(ae | ((w0 >> 24) & 0x3Fu));
        out[6]  = (uint16_t)(ae | (w1 & 0x3Fu));
        out[7]  = (uint16_t)(ae | ((w1 >>  8) & 0x3Fu));
        out[8]  = (uint16_t)(ae | ((w1 >> 16) & 0x3Fu));
        out[9]  = (uint16_t)(ae | ((w1 >> 24) & 0x3Fu));
        out[10] = (uint16_t)(ae | (w2 & 0x3Fu));
        out[11] = (uint16_t)(ae | ((w2 >>  8) & 0x3Fu));
        out[12] = (uint16_t)(ae | ((w2 >> 16) & 0x3Fu));
        out[13] = (uint16_t)(ae | ((w2 >> 24) & 0x3Fu));
        out[14] = (uint16_t)(ae | (w3 & 0x3Fu));
        out[15] = (uint16_t)(ae | ((w3 >>  8) & 0x3Fu) | lat_last);
      }

      out += 16;
      word_idx += 16;
    }
  }
}

static void IRAM_ATTR setup_slot_descs(int slot, uint16_t* base_buf, int total_bytes) {
  const int next_slot = (slot + 1) % kNumSlots;
  lldesc_t* d = &s_descs[slot * kDescPerSlot];
  lldesc_t* next_first = &s_descs[next_slot * kDescPerSlot];

  int remaining = total_bytes;
  int offset = 0;

  for (int i = 0; i < kDescPerSlot; ++i) {
    int chunk = (remaining > kBytesPerDesc) ? kBytesPerDesc : remaining;
    d[i].size   = (uint32_t)chunk;
    d[i].length = (uint32_t)chunk;
    d[i].buf    = ((uint8_t*)base_buf) + offset;
    d[i].sosf   = 0;
    d[i].offset = 0;
    d[i].owner  = 1;

    remaining -= chunk;
    offset    += chunk;

    if (remaining <= 0) {
      d[i].eof = 1;
      d[i].qe.stqe_next = next_first;
      for (int j = i + 1; j < kDescPerSlot; ++j) {
        d[j].size = 0; d[j].length = 0; d[j].eof = 0; d[j].owner = 0;
        d[j].qe.stqe_next = next_first;
      }
      break;
    } else {
      d[i].eof = 0;
      d[i].qe.stqe_next = &d[i + 1];
    }
  }
}

static void IRAM_ATTR fill_slot(int slot) {
  uint16_t* buf = s_slot_buf[slot];
  uint16_t* end = buf + kWordsPerSlot;
  const int num_chips = s_frame_cfg.chain_count * kChipsPerPanel;
  const int active_w  = num_chips * kChannelsPerChip;
  const uint16_t icn_gain_word = (uint16_t)(0x1C60u | (s_frame_cfg.gain >> 3));

  switch (s_phase) {
    case PHASE_INIT_ICN_PART1: {
      uint16_t* p = buf;
      p = emit_lat_pulses(p, end, 3, 12);
      p = emit_lat_pulses(p, end, 11, 3);
      p = emit_lat_pulses(p, end, 14, 9);
      p = emit_cfg_word_all(p, end, kIcnd1065UnlockWords[0], num_chips);
      p = emit_cfg_word_all(p, end, kIcnd1065UnlockWords[1], num_chips);
      const int regs_per_chunk = (num_chips > 8) ? 11 : 22;
      for (int i = 0; i < regs_per_chunk; ++i) {
        const uint16_t r = (kIcnd1065RegsR[i] & 0xFF00u) == 0x1C00u ? icn_gain_word : kIcnd1065RegsR[i];
        const uint16_t g = (kIcnd1065RegsG[i] & 0xFF00u) == 0x1C00u ? icn_gain_word : kIcnd1065RegsG[i];
        const uint16_t b = (kIcnd1065RegsB[i] & 0xFF00u) == 0x1C00u ? icn_gain_word : kIcnd1065RegsB[i];
        p = emit_cfg_word_rgb(p, end, r, g, b, num_chips);
      }
      if (regs_per_chunk == 22) {
        p = emit_cfg_word_all(p, end, kIcnd1065LockWords[0], num_chips);
        p = emit_cfg_word_all(p, end, kIcnd1065LockWords[1], num_chips);
        s_phase = (s_frame_cfg.init_mode == DP3265S_INIT_BOTH) ? PHASE_INIT_DP : PHASE_VSYNC_PREFIX;
      } else {
        s_phase = PHASE_INIT_ICN_PART2;
      }
      int padded = align_up_words_32((int)(p - buf));
      if (padded > kWordsPerSlot) padded = kWordsPerSlot;
      while (p < buf + padded) *p++ = 0;
      setup_slot_descs(slot, buf, padded * 2);
      break;
    }

    case PHASE_INIT_ICN_PART2: {
      uint16_t* p = buf;
      for (int i = 11; i < 22; ++i) {
        const uint16_t r = (kIcnd1065RegsR[i] & 0xFF00u) == 0x1C00u ? icn_gain_word : kIcnd1065RegsR[i];
        const uint16_t g = (kIcnd1065RegsG[i] & 0xFF00u) == 0x1C00u ? icn_gain_word : kIcnd1065RegsG[i];
        const uint16_t b = (kIcnd1065RegsB[i] & 0xFF00u) == 0x1C00u ? icn_gain_word : kIcnd1065RegsB[i];
        p = emit_cfg_word_rgb(p, end, r, g, b, num_chips);
      }
      p = emit_cfg_word_all(p, end, kIcnd1065LockWords[0], num_chips);
      p = emit_cfg_word_all(p, end, kIcnd1065LockWords[1], num_chips);
      int padded = align_up_words_32((int)(p - buf));
      if (padded > kWordsPerSlot) padded = kWordsPerSlot;
      while (p < buf + padded) *p++ = 0;
      setup_slot_descs(slot, buf, padded * 2);
      s_phase = (s_frame_cfg.init_mode == DP3265S_INIT_BOTH) ? PHASE_INIT_DP : PHASE_VSYNC_PREFIX;
      break;
    }

    case PHASE_INIT_DP: {
      uint16_t* p = buf;
      for (int i = 0; i < 13; ++i) {
        uint16_t reg = kDp3265sBaseRegs[i];
        if (i == 7) reg = (uint16_t)(0x0800u | s_frame_cfg.gain);
        p = emit_lat_pulses(p, end, 3, 16);
        p = emit_lat_pulses(p, end, 14, 0);
        p = emit_cfg_word_all(p, end, reg, num_chips);
      }
      int padded = align_up_words_32((int)(p - buf));
      if (padded > kWordsPerSlot) padded = kWordsPerSlot;
      while (p < buf + padded) *p++ = 0;
      setup_slot_descs(slot, buf, padded * 2);
      s_phase = PHASE_VSYNC_PREFIX;
      break;
    }

    case PHASE_VSYNC_PREFIX: {
      uint16_t* p = buf;
      p = emit_lat_pulses(p, end, 3, 16);
      const int padded = 64;
      while (p < buf + padded) *p++ = 0;
      setup_slot_descs(slot, buf, padded * 2);
      s_upload_row = 0;
      s_phase = PHASE_DATA_UPLOAD;
      break;
    }

    case PHASE_DATA_UPLOAD: {
      const uint8_t* fb = s_fb[s_front_idx];
      if (num_chips == 16) {
        encode_single_row(buf, fb, active_w, num_chips,
                          s_upload_row, s_frame_cfg.chain_flip_x, s_frame_cfg.ch_reverse,
                          (s_upload_row == 0), 0);
        ++s_upload_row;
      } else {
        encode_single_row(buf, fb, active_w, num_chips,
                          s_upload_row, s_frame_cfg.chain_flip_x, s_frame_cfg.ch_reverse,
                          (s_upload_row == 0), 0);
        encode_single_row(buf + (kWordsPerSlot / 2), fb, active_w, num_chips,
                          s_upload_row + 1, s_frame_cfg.chain_flip_x, s_frame_cfg.ch_reverse,
                          false, 16);
        s_upload_row += 2;
      }
      setup_slot_descs(slot, buf, kBytesPerSlot);
      if (s_upload_row >= kScanRows) {
        const int upload_groups = (num_chips == 16) ? 32 : 16;
        s_idle_groups_left = kGroupsPerFrame - upload_groups;
        s_phase = PHASE_IDLE_SCAN;
      }
      break;
    }

    case PHASE_IDLE_SCAN:
    default: {
      setup_slot_descs(slot, s_idle_w4_buf, kBytesPerSlot);
      --s_idle_groups_left;
      if (s_idle_groups_left <= 0) {
        ++s_stat_frames;
        ++s_frames_in_window;
        const uint32_t now_ms = millis();
        if ((now_ms - s_last_fps_ms) >= 1000u) {
          const uint32_t dt = now_ms - s_last_fps_ms;
          if (dt > 0) s_stat_fps_x10 = (uint32_t)((s_frames_in_window * 10000u) / dt);
          s_frames_in_window = 0;
          s_last_fps_ms = now_ms;
        }
        if (s_swap_pending) {
          s_front_idx ^= 1;
          s_swap_pending = false;
        }
        portENTER_CRITICAL(&s_cfg_mux);
        s_frame_cfg = s_cfg;
        portEXIT_CRITICAL(&s_cfg_mux);

        const bool periodic_due =
          (s_frame_cfg.reinit_ms > 0) &&
          ((now_ms - s_last_reinit_ms) >= s_frame_cfg.reinit_ms);

        if (s_reinit_requested || periodic_due) {
          s_reinit_requested = false;
          s_last_reinit_ms = now_ms;
          s_phase = (s_frame_cfg.init_mode == DP3265S_INIT_DP3265S) ? PHASE_INIT_DP : PHASE_INIT_ICN_PART1;
        } else {
          s_phase = PHASE_VSYNC_PREFIX;
        }
      }
      break;
    }
  }
}

static bool IRAM_ATTR gdma_on_trans_eof_cb(gdma_channel_handle_t chan,
                                           gdma_event_data_t* event_data,
                                           void* user_data) {
  (void)chan; (void)event_data; (void)user_data;
  ++s_isr_seq;
  ++s_stat_eof_count;
  BaseType_t hpw = pdFALSE;
  if (s_refill_task != nullptr) {
    vTaskNotifyGiveFromISR(s_refill_task, &hpw);
  }
  return (hpw == pdTRUE);
}

static void IRAM_ATTR refill_task_fn(void* arg) {
  (void)arg;
  while (s_running) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    if (!s_running) break;
    while (true) {
      const uint32_t isr_seq = s_isr_seq;
      const int32_t in_flight = (int32_t)(s_fill_seq - isr_seq);
      if (in_flight >= kNumSlots) break;
      if (in_flight <= 0) ++s_stat_underruns;
      const int slot = (int)(s_fill_seq % kNumSlots);
      const uint32_t t0 = (uint32_t)esp_timer_get_time();
      fill_slot(slot);
      const uint32_t dt = (uint32_t)esp_timer_get_time() - t0;
      if (dt > s_stat_max_fill_us) s_stat_max_fill_us = dt;
      ++s_fill_seq;
    }
  }
  vTaskDelete(nullptr);
}

static void apply_clk_div_hw(uint8_t div) {
  if (div < 4) div = 4;
  if (div > 40) div = 40;
  LCD_CAM.lcd_clock.lcd_clkm_div_num = div;
  LCD_CAM.lcd_user.lcd_update = 1;
}

static void apply_clk_phase_hw(const DP3265SConfig& cfg) {
  const int clkPin = cfg.pins.clk;
  gpio_hal_iomux_func_sel(GPIO_PIN_MUX_REG[clkPin], PIN_FUNC_GPIO);
  esp_rom_gpio_connect_out_signal(clkPin, LCD_PCLK_IDX, cfg.clk_invert, false);
  gpio_set_drive_capability((gpio_num_t)clkPin, to_drive_cap(cfg.drive_cap));
}

static bool init_lcd_cam_and_gdma(const DP3265SConfig& cfg) {
  periph_module_enable(PERIPH_LCD_CAM_MODULE);
  periph_module_reset(PERIPH_LCD_CAM_MODULE);
  LCD_CAM.lcd_user.lcd_reset = 1;
  esp_rom_delay_us(1000);

  LCD_CAM.lcd_clock.clk_en             = 1;
  LCD_CAM.lcd_clock.lcd_clk_sel        = 3;  // PLL_F160M_CLK
  LCD_CAM.lcd_clock.lcd_ck_out_edge    = 0;
  LCD_CAM.lcd_clock.lcd_ck_idle_edge   = 0;
  LCD_CAM.lcd_clock.lcd_clkcnt_n       = 1;
  LCD_CAM.lcd_clock.lcd_clk_equ_sysclk = 1;
  LCD_CAM.lcd_clock.lcd_clkm_div_num   = cfg.clk_div;
  LCD_CAM.lcd_clock.lcd_clkm_div_a     = 1;
  LCD_CAM.lcd_clock.lcd_clkm_div_b     = 0;

  LCD_CAM.lcd_ctrl.lcd_rgb_mode_en     = 0;
  LCD_CAM.lcd_rgb_yuv.lcd_conv_bypass  = 0;
  LCD_CAM.lcd_misc.lcd_next_frame_en   = 0;
  LCD_CAM.lcd_misc.lcd_vfk_cyclelen    = 0;
  LCD_CAM.lcd_misc.lcd_vbk_cyclelen    = 0;
  LCD_CAM.lcd_misc.lcd_bk_en           = 0;

  LCD_CAM.lcd_data_dout_mode.val       = 0;
  LCD_CAM.lcd_user.lcd_always_out_en   = 1;
  LCD_CAM.lcd_user.lcd_8bits_order     = 0;
  LCD_CAM.lcd_user.lcd_bit_order       = 0;
  LCD_CAM.lcd_user.lcd_byte_order      = 0;
  LCD_CAM.lcd_user.lcd_2byte_en        = 1;
  LCD_CAM.lcd_user.lcd_dout            = 1;
  LCD_CAM.lcd_user.lcd_dummy           = 1;
  LCD_CAM.lcd_user.lcd_dummy_cyclelen  = 3;
  LCD_CAM.lcd_user.lcd_cmd             = 0;

  const DP3265SPins& p = cfg.pins;
  const int busGpios[16] = {
    p.r1, p.g1, p.b1, p.r2, p.g2, p.b2,
    p.a, p.b, p.c, p.d, p.e,
    p.lat, p.oe,
    -1, -1, -1
  };
  const gpio_drive_cap_t cap = to_drive_cap(cfg.drive_cap);
  for (int i = 0; i < 16; ++i) {
    if (busGpios[i] >= 0) {
      gpio_hal_iomux_func_sel(GPIO_PIN_MUX_REG[busGpios[i]], PIN_FUNC_GPIO);
      esp_rom_gpio_connect_out_signal(busGpios[i], LCD_DATA_OUT0_IDX + i, false, false);
      gpio_set_drive_capability((gpio_num_t)busGpios[i], cap);
    }
  }
  apply_clk_phase_hw(cfg);

  gdma_channel_alloc_config_t chan_cfg = {};
  chan_cfg.sibling_chan = nullptr;
  chan_cfg.direction = GDMA_CHANNEL_DIRECTION_TX;
  chan_cfg.flags.reserve_sibling = 0;
  if (gdma_new_channel(&chan_cfg, &s_dma_chan) != ESP_OK) return false;

  gdma_connect(s_dma_chan, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0));

  gdma_strategy_config_t strat = {};
  strat.owner_check = false;
  strat.auto_update_desc = false;
  gdma_apply_strategy(s_dma_chan, &strat);

  gdma_transfer_ability_t ability = {};
  ability.sram_trans_align = 32;
  ability.psram_trans_align = 64;
  gdma_set_transfer_ability(s_dma_chan, &ability);

  static gdma_tx_event_callbacks_t cbs = {};
  cbs.on_trans_eof = gdma_on_trans_eof_cb;
  gdma_register_tx_event_callbacks(s_dma_chan, &cbs, nullptr);

  gdma_reset(s_dma_chan);
  esp_rom_delay_us(1000);

  LCD_CAM.lcd_user.lcd_dout        = 1;
  LCD_CAM.lcd_user.lcd_update      = 1;
  LCD_CAM.lcd_misc.lcd_afifo_reset = 1;
  return true;
}

// Compact built-in 5x7 ASCII font (0x20..0x5F + lowercase mapped to uppercase)
static const uint8_t kFont5x7[64][5] = {
  {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
  {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},
  {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
  {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
  {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
  {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
  {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
  {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
  {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
  {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
  {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
  {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
  {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
  {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
  {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
  {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40}
};

} // namespace

bool DP3265SMatrix::begin(const DP3265SConfig& cfg) {
  if (s_running) return true;

  DP3265SConfig c = cfg;
  if (c.chain_count < 1) c.chain_count = 1;
  if (c.chain_count > MAX_CHAIN) c.chain_count = MAX_CHAIN;
  if (c.clk_div < 4) c.clk_div = 4;
  if (c.clk_div > 40) c.clk_div = 40;
  s_cfg = c;
  s_frame_cfg = c;
  brightness_ = c.brightness;
  powered_ = true;

  init_oe_ae_tables();

  s_stat_dma_bytes = 0;
  s_descs = (lldesc_t*)heap_caps_aligned_alloc(
    16, kTotalDescs * sizeof(lldesc_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!s_descs) return false;
  memset(s_descs, 0, kTotalDescs * sizeof(lldesc_t));
  s_stat_dma_bytes += kTotalDescs * sizeof(lldesc_t);

  for (int i = 0; i < kNumSlots; ++i) {
    s_slot_buf[i] = (uint16_t*)heap_caps_aligned_alloc(
      64, kBytesPerSlot, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_slot_buf[i]) { stop(); return false; }
    memset(s_slot_buf[i], 0, kBytesPerSlot);
    s_stat_dma_bytes += kBytesPerSlot;
  }

  s_idle_w4_buf = (uint16_t*)heap_caps_aligned_alloc(
    64, kBytesPerSlot, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
  if (!s_idle_w4_buf) { stop(); return false; }
  build_idle_w4_buffer();
  s_stat_dma_bytes += kBytesPerSlot;

  s_stat_fb_bytes = 0;
  for (int i = 0; i < 2; ++i) {
    s_fb[i] = (uint8_t*)heap_caps_malloc(kFbMaxBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_fb[i]) {
      s_fb[i] = (uint8_t*)heap_caps_malloc(kFbMaxBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (!s_fb[i]) { stop(); return false; }
    memset(s_fb[i], 0, kFbMaxBytes);
    s_stat_fb_bytes += kFbMaxBytes;
  }

  drawBuf_ = (uint8_t*)heap_caps_malloc(kFbMaxBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!drawBuf_) {
    drawBuf_ = (uint8_t*)heap_caps_malloc(kFbMaxBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!drawBuf_) { stop(); return false; }
  memset(drawBuf_, 0, kFbMaxBytes);

  s_front_idx = 0;
  s_swap_pending = false;
  s_isr_seq = 0;
  s_fill_seq = 0;
  s_stat_frames = 0;
  s_stat_fps_x10 = 0;
  s_stat_eof_count = 0;
  s_stat_underruns = 0;
  s_stat_max_fill_us = 0;
  s_reinit_requested = false;
  s_last_reinit_ms = millis();
  s_last_fps_ms = millis();
  s_frames_in_window = 0;

  if (s_frame_cfg.slow_boot_init) {
    slow_bitbang_dp3265s_init(s_frame_cfg);
    s_phase = (s_frame_cfg.init_mode == DP3265S_INIT_DP3265S) ? PHASE_VSYNC_PREFIX : PHASE_INIT_ICN_PART1;
  } else {
    s_phase = (s_frame_cfg.init_mode == DP3265S_INIT_DP3265S) ? PHASE_INIT_DP : PHASE_INIT_ICN_PART1;
  }

  for (int i = 0; i < kNumSlots; ++i) {
    fill_slot(i);
    ++s_fill_seq;
  }

  if (!init_lcd_cam_and_gdma(s_frame_cfg)) { stop(); return false; }

  s_running = true;
  BaseType_t ok = xTaskCreatePinnedToCore(
    refill_task_fn, "dp3265s_dma", 3072, nullptr,
    configMAX_PRIORITIES - 2, &s_refill_task, 1);
  if (ok != pdPASS) { stop(); return false; }

  gdma_start(s_dma_chan, (intptr_t)&s_descs[0]);
  esp_rom_delay_us(100);
  LCD_CAM.lcd_user.lcd_start = 1;
  return true;
}

void DP3265SMatrix::stop() {
  s_running = false;
  if (s_refill_task) {
    xTaskNotifyGive(s_refill_task);
    delay(30);
    s_refill_task = nullptr;
  }
  if (s_dma_chan) {
    LCD_CAM.lcd_user.lcd_reset = 1;
    LCD_CAM.lcd_user.lcd_update = 1;
    gdma_stop(s_dma_chan);
    gdma_disconnect(s_dma_chan);
    gdma_del_channel(s_dma_chan);
    s_dma_chan = nullptr;
  }
  for (int i = 0; i < kNumSlots; ++i) {
    if (s_slot_buf[i]) { heap_caps_free(s_slot_buf[i]); s_slot_buf[i] = nullptr; }
  }
  if (s_idle_w4_buf) { heap_caps_free(s_idle_w4_buf); s_idle_w4_buf = nullptr; }
  if (s_descs) { heap_caps_free(s_descs); s_descs = nullptr; }
  for (int i = 0; i < 2; ++i) {
    if (s_fb[i]) { heap_caps_free(s_fb[i]); s_fb[i] = nullptr; }
  }
  if (drawBuf_) { heap_caps_free(drawBuf_); drawBuf_ = nullptr; }
}

int DP3265SMatrix::width() const {
  return (int)getConfig().chain_count * PANEL_WIDTH;
}

uint8_t* DP3265SMatrix::getBackBuffer() {
  return drawBuf_;
}

bool DP3265SMatrix::isSwapDone() const {
  return !s_swap_pending;
}

void DP3265SMatrix::show() {
  if (!s_running || !drawBuf_) return;
  while (s_swap_pending) {
    delay(1);
  }
  uint8_t* dst = s_fb[s_front_idx ^ 1];
  const uint16_t bri = powered_ ? (uint16_t)brightness_ : 0;
  const size_t bytes = (size_t)width() * PANEL_HEIGHT * 3u;
  if (bri == 0) {
    memset(dst, 0, bytes);
  } else if (bri == 255) {
    memcpy(dst, drawBuf_, bytes);
  } else {
    for (size_t i = 0; i < bytes; ++i) {
      dst[i] = (uint8_t)(((uint16_t)drawBuf_[i] * bri) >> 8);
    }
  }
  s_swap_pending = true;
}

void DP3265SMatrix::clear(uint8_t r, uint8_t g, uint8_t b) {
  if (!drawBuf_) return;
  const size_t pixels = (size_t)width() * PANEL_HEIGHT;
  if (r == 0 && g == 0 && b == 0) {
    memset(drawBuf_, 0, pixels * 3u);
    return;
  }
  for (size_t i = 0; i < pixels; ++i) {
    drawBuf_[i * 3 + 0] = r;
    drawBuf_[i * 3 + 1] = g;
    drawBuf_[i * 3 + 2] = b;
  }
}

void DP3265SMatrix::setPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
  if (!drawBuf_) return;
  const int w = width();
  if (x < 0 || x >= w || y < 0 || y >= PANEL_HEIGHT) return;
  const size_t off = ((size_t)y * w + x) * 3u;
  drawBuf_[off + 0] = r;
  drawBuf_[off + 1] = g;
  drawBuf_[off + 2] = b;
}

void DP3265SMatrix::fillRect(int x, int y, int w, int h, uint8_t r, uint8_t g, uint8_t b) {
  for (int yy = y; yy < y + h; ++yy) {
    for (int xx = x; xx < x + w; ++xx) {
      setPixel(xx, yy, r, g, b);
    }
  }
}

void DP3265SMatrix::drawRect(int x, int y, int w, int h, uint8_t r, uint8_t g, uint8_t b) {
  drawLine(x, y, x + w - 1, y, r, g, b);
  drawLine(x, y + h - 1, x + w - 1, y + h - 1, r, g, b);
  drawLine(x, y, x, y + h - 1, r, g, b);
  drawLine(x + w - 1, y, x + w - 1, y + h - 1, r, g, b);
}

void DP3265SMatrix::drawLine(int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  while (true) {
    setPixel(x0, y0, r, g, b);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

void DP3265SMatrix::drawCircle(int cx, int cy, int radius, uint8_t r, uint8_t g, uint8_t b) {
  int x = radius, y = 0, err = 1 - radius;
  while (x >= y) {
    setPixel(cx + x, cy + y, r, g, b); setPixel(cx + y, cy + x, r, g, b);
    setPixel(cx - y, cy + x, r, g, b); setPixel(cx - x, cy + y, r, g, b);
    setPixel(cx - x, cy - y, r, g, b); setPixel(cx - y, cy - x, r, g, b);
    setPixel(cx + y, cy - x, r, g, b); setPixel(cx + x, cy - y, r, g, b);
    ++y;
    if (err < 0) err += 2 * y + 1;
    else { --x; err += 2 * (y - x + 1); }
  }
}

void DP3265SMatrix::drawChar5x7(int x, int y, char c, uint8_t r, uint8_t g, uint8_t b, uint8_t scale) {
  if (c >= 'a' && c <= 'z') c = (char)(c - 32);
  if (c < 0x20 || c > 0x5F) c = '?';
  const uint8_t* glyph = kFont5x7[c - 0x20];
  for (int col = 0; col < 5; ++col) {
    const uint8_t bits = glyph[col];
    for (int row = 0; row < 7; ++row) {
      if ((bits >> row) & 1u) {
        if (scale <= 1) setPixel(x + col, y + row, r, g, b);
        else fillRect(x + col * scale, y + row * scale, scale, scale, r, g, b);
      }
    }
  }
}

void DP3265SMatrix::drawText5x7(int x, int y, const char* text, uint8_t r, uint8_t g, uint8_t b, uint8_t scale) {
  if (!text) return;
  const int step = 6 * (scale < 1 ? 1 : scale);
  int cx = x;
  while (*text) {
    drawChar5x7(cx, y, *text++, r, g, b, scale);
    cx += step;
  }
}

void DP3265SMatrix::setBrightness(uint8_t brightness) {
  brightness_ = brightness;
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.brightness = brightness;
  portEXIT_CRITICAL(&s_cfg_mux);
}

void DP3265SMatrix::setPower(bool on) {
  powered_ = on;
  show();
}

void DP3265SMatrix::setChainCount(uint8_t count) {
  if (count < 1) count = 1;
  if (count > MAX_CHAIN) count = MAX_CHAIN;
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.chain_count = count;
  portEXIT_CRITICAL(&s_cfg_mux);
  s_reinit_requested = true;
}

void DP3265SMatrix::setChainFlipX(bool flip) {
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.chain_flip_x = flip;
  portEXIT_CRITICAL(&s_cfg_mux);
}

void DP3265SMatrix::setChReverse(bool rev) {
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.ch_reverse = rev;
  portEXIT_CRITICAL(&s_cfg_mux);
}

void DP3265SMatrix::setInitMode(DP3265SInitMode mode) {
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.init_mode = mode;
  portEXIT_CRITICAL(&s_cfg_mux);
  s_reinit_requested = true;
}

void DP3265SMatrix::setGain(uint8_t gain) {
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.gain = gain;
  portEXIT_CRITICAL(&s_cfg_mux);
  s_reinit_requested = true;
}

void DP3265SMatrix::setClockDiv(uint8_t div) {
  if (div < 4) div = 4;
  if (div > 40) div = 40;
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.clk_div = div;
  portEXIT_CRITICAL(&s_cfg_mux);
  if (s_running) apply_clk_div_hw(div);
}

void DP3265SMatrix::setClockInvert(bool invert) {
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.clk_invert = invert;
  portEXIT_CRITICAL(&s_cfg_mux);
  if (s_running) apply_clk_phase_hw(s_cfg);
}

void DP3265SMatrix::setReinitIntervalMs(uint32_t ms) {
  portENTER_CRITICAL(&s_cfg_mux);
  s_cfg.reinit_ms = ms;
  portEXIT_CRITICAL(&s_cfg_mux);
}

void DP3265SMatrix::requestReinit() {
  s_reinit_requested = true;
}

DP3265SConfig DP3265SMatrix::getConfig() const {
  DP3265SConfig c;
  portENTER_CRITICAL(&s_cfg_mux);
  c = s_cfg;
  portEXIT_CRITICAL(&s_cfg_mux);
  return c;
}

DP3265SStats DP3265SMatrix::getStats() const {
  DP3265SStats st;
  st.frames          = s_stat_frames;
  st.fps_x10         = s_stat_fps_x10;
  st.dma_eof_count   = s_stat_eof_count;
  st.underruns       = s_stat_underruns;
  st.max_fill_us     = s_stat_max_fill_us;
  st.dma_bytes_alloc = s_stat_dma_bytes;
  st.fb_bytes_alloc  = s_stat_fb_bytes;
  return st;
}

const char* DP3265SMatrix::initModeName(DP3265SInitMode mode) {
  switch (mode) {
    case DP3265S_INIT_DP3265S:  return "dp";
    case DP3265S_INIT_ICND1065: return "icn";
    case DP3265S_INIT_BOTH:     return "both";
    default:                    return "unknown";
  }
}
