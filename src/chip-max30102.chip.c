// Wokwi Custom Chip - MAX30102 pulse oximeter and heart-rate sensor
// For docs and examples see: https://docs.wokwi.com/chips-api/getting-started
//
// SPDX-License-Identifier: MIT
// Copyright 2026 Darwin WasWrong
//
// Emulates the Maxim (Analog Devices) MAX30102 at register level on I2C
// (address 0x57), so the SparkFun MAX3010x library and code that talks to the
// registers directly work unchanged.
//
//  - a synthetic photoplethysmogram (PPG) is written into the 32-sample FIFO:
//    a pulse shape at the "heart rate" slider, with a red/IR ratio chosen so the
//    usual Maxim ratio-of-ratios formula gives the "SpO2" slider value
//  - "finger" slider: 0 = no finger (only a little reflected light), 1 = finger
//  - modes: heart rate (red), SpO2 (red + IR) and multi-LED (slots 1-4)
//  - sample rate, sample averaging, LED pulse width (ADC resolution), ADC range
//    and LED currents all change the samples as on the real part
//  - FIFO write / read / overflow pointers, roll-over, almost-full level
//  - interrupts A_FULL, PPG_RDY, PWR_RDY and DIE_TEMP_RDY on the INT pin
//    (active low)
//  - die temperature (TEMP_EN, 0x1F / 0x20) from the "temperature" slider
//  - shutdown, reset, part ID 0x15
//  - not emulated: ambient light cancellation overflow (ALC_OVF), the
//    proximity function of the MAX30105, sensor noise beyond a few counts

#include "wokwi-api.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define I2C_ADDR        0x57

#define REG_INTR_STATUS_1  0x00
#define REG_INTR_STATUS_2  0x01
#define REG_INTR_ENABLE_1  0x02
#define REG_INTR_ENABLE_2  0x03
#define REG_FIFO_WR_PTR    0x04
#define REG_OVF_COUNTER    0x05
#define REG_FIFO_RD_PTR    0x06
#define REG_FIFO_DATA      0x07
#define REG_FIFO_CONFIG    0x08
#define REG_MODE_CONFIG    0x09
#define REG_SPO2_CONFIG    0x0A
#define REG_LED1_PA        0x0C
#define REG_LED2_PA        0x0D
#define REG_PILOT_PA       0x10
#define REG_MULTI_LED_1    0x11
#define REG_MULTI_LED_2    0x12
#define REG_TEMP_INT       0x1F
#define REG_TEMP_FRAC      0x20
#define REG_TEMP_CONFIG    0x21
#define REG_REV_ID         0xFE
#define REG_PART_ID        0xFF

#define INT_A_FULL      0x80
#define INT_PPG_RDY     0x40
#define INT_ALC_OVF     0x20
#define INT_PWR_RDY     0x01
#define INT_DIE_TEMP    0x02

#define FIFO_DEPTH      32
#define MAX_CH          4

#define TICK_US         1000          // model step; samples are made from sim time
#define DISPLAY_EVERY   40            // ticks between display updates (40 ms)
#define TEMP_CONV_NS    29000000ULL   // die temperature conversion time

// counts for the IR channel with a finger, LED 0x1F (6.2 mA), 411 us, 4096 nA
#define IR_DC_FINGER    100000.0f
#define RED_DC_FINGER   80000.0f
#define DC_NO_FINGER    1200.0f

#define DISP_W          64
#define DISP_H          56
#define WAVE_Y          40
#define WAVE_H          15

static const uint16_t SAMPLE_RATES[8] = { 50, 100, 200, 400, 800, 1000, 1600, 3200 };
static const uint16_t PULSE_WIDTH[4]  = { 69, 118, 215, 411 };   // us
static const uint8_t  ADC_BITS[4]     = { 15, 16, 17, 18 };
static const uint16_t ADC_RANGE[4]    = { 2048, 4096, 8192, 16384 }; // nA full scale

typedef struct {
  pin_t   int_pin;
  uint8_t regs[256];
  uint8_t ptr;
  bool    first_write;

  // FIFO
  uint8_t  fifo[FIFO_DEPTH][MAX_CH * 3];
  uint8_t  count;           // unread samples
  uint8_t  byte_idx;        // next byte inside the sample being read
  uint64_t produced;        // samples made since sampling (re)started
  uint64_t start_ns;        // when sampling (re)started
  uint32_t cfg_key;         // mode/rate/averaging, to see when to restart

  // pulse model
  double   phase;           // beat phase, 0..1
  uint32_t rng;
  float    last_ir_ac;      // for the trace

  // temperature
  bool     temp_busy;
  uint64_t temp_done_ns;

  // controls
  uint32_t a_hr, a_spo2, a_finger, a_pi, a_temp;

  // display
  uint32_t fb_w, fb_h;
  buffer_t fb;
  uint8_t  pixels[DISP_W * DISP_H * 4];
  int8_t   wave[DISP_W];
  uint32_t ticks;
  uint32_t wave_acc;

  timer_t timer;
} chip_t;

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static uint8_t mode_of(chip_t *c) { return c->regs[REG_MODE_CONFIG] & 0x07; }
static bool    shut_down(chip_t *c) { return c->regs[REG_MODE_CONFIG] & 0x80; }

// FIFO channels in the current mode: 1 = red, 2 = IR, other = no LED data
static int channels(chip_t *c, uint8_t led[MAX_CH]) {
  switch (mode_of(c)) {
    case 2: led[0] = 1; return 1;                      // heart rate: red
    case 3: led[0] = 1; led[1] = 2; return 2;          // SpO2: red, IR
    case 7: {                                          // multi-LED
      uint8_t s[4] = {
        c->regs[REG_MULTI_LED_1] & 0x07, (c->regs[REG_MULTI_LED_1] >> 4) & 0x07,
        c->regs[REG_MULTI_LED_2] & 0x07, (c->regs[REG_MULTI_LED_2] >> 4) & 0x07,
      };
      int n = 0;
      for (int i = 0; i < 4 && s[i]; i++) led[n++] = s[i];   // slots stop at the first empty one
      return n;
    }
    default: return 0;                                 // reserved modes: no sampling
  }
}

static double sample_period_ns(chip_t *c) {
  uint8_t sr  = (c->regs[REG_SPO2_CONFIG] >> 2) & 0x07;
  uint8_t ave = (c->regs[REG_FIFO_CONFIG] >> 5) & 0x07;
  int n_ave = 1 << (ave > 5 ? 5 : ave);                // 1, 2, 4, 8, 16, 32
  return 1e9 * n_ave / SAMPLE_RATES[sr];
}

static void update_int(chip_t *c) {
  bool active = (c->regs[REG_INTR_STATUS_1] & (c->regs[REG_INTR_ENABLE_1] | INT_PWR_RDY)) ||
                (c->regs[REG_INTR_STATUS_2] & c->regs[REG_INTR_ENABLE_2]);
  pin_write(c->int_pin, active ? LOW : HIGH);
}

static void clear_fifo(chip_t *c) {
  c->regs[REG_FIFO_WR_PTR] = 0;
  c->regs[REG_FIFO_RD_PTR] = 0;
  c->regs[REG_OVF_COUNTER] = 0;
  c->count = 0;
  c->byte_idx = 0;
}

static void reset_regs(chip_t *c) {
  memset(c->regs, 0, sizeof c->regs);
  c->regs[REG_INTR_STATUS_1] = INT_PWR_RDY;
  c->regs[REG_REV_ID]  = 0x03;
  c->regs[REG_PART_ID] = 0x15;
  clear_fifo(c);
  c->temp_busy = false;
  c->cfg_key = 0xFFFFFFFF;
}

// ---------------------------------------------------------------------------
// pulse model
// ---------------------------------------------------------------------------

// blood volume over one beat, 0..1: fast upstroke, slower fall, dicrotic bump
static float pulse_shape(double ph) {
  float p = (float)ph;
  if (p < 0.14f) {
    float s = sinf(p / 0.14f * 1.5707963f);
    return s * s;
  }
  float fall = expf(-(p - 0.14f) / 0.20f);
  float bump = 0.10f * expf(-((p - 0.44f) / 0.05f) * ((p - 0.44f) / 0.05f));
  return fall + bump;
}

// R = (AC_red / DC_red) / (AC_ir / DC_ir) that gives this SpO2 with
// SpO2 = -45.060 R^2 + 30.354 R + 94.845 (the Maxim reference algorithm)
static float ratio_for_spo2(float spo2) {
  float a = 45.060f, b = -30.354f, k = spo2 - 94.845f;
  float d = b * b - 4 * a * k;
  if (d < 0) d = 0;
  return (-b + sqrtf(d)) / (2 * a);                    // falling branch: R up -> SpO2 down
}

static float noise(chip_t *c) {
  c->rng = c->rng * 1664525u + 1013904223u;
  return ((c->rng >> 16) & 0xFF) / 255.0f - 0.5f;      // -0.5 .. 0.5
}

static uint32_t to_counts(chip_t *c, float v) {
  uint8_t cfg = c->regs[REG_SPO2_CONFIG];
  uint8_t pw = cfg & 0x03;
  if (v < 0) v = 0;
  if (v > 262143.0f) v = 262143.0f;                    // 18-bit full scale: saturates
  uint32_t n = (uint32_t)v;
  n &= ~((1u << (18 - ADC_BITS[pw])) - 1);             // lower resolution: data is left justified
  return n;
}

static void make_sample(chip_t *c) {
  uint8_t led[MAX_CH];
  int n = channels(c, led);
  if (n == 0) return;

  uint8_t cfg = c->regs[REG_SPO2_CONFIG];
  float gain = (PULSE_WIDTH[cfg & 0x03] / 411.0f) * (4096.0f / ADC_RANGE[(cfg >> 5) & 0x03]);

  float hr     = clampf(attr_read_float(c->a_hr), 20, 250);
  float spo2   = clampf(attr_read_float(c->a_spo2), 70, 100);
  bool  finger = attr_read_float(c->a_finger) >= 0.5f;
  float pi     = clampf(attr_read_float(c->a_pi), 0, 20) / 100.0f;   // AC/DC of the IR signal

  c->phase += sample_period_ns(c) * 1e-9 * hr / 60.0;
  c->phase -= floor(c->phase);
  float shape = pulse_shape(c->phase);

  float r = ratio_for_spo2(spo2);
  float pa_red = c->regs[REG_LED1_PA] / 31.0f;
  float pa_ir  = c->regs[REG_LED2_PA] / 31.0f;

  float dc_red = (finger ? RED_DC_FINGER : DC_NO_FINGER) * pa_red * gain;
  float dc_ir  = (finger ? IR_DC_FINGER  : DC_NO_FINGER) * pa_ir  * gain;
  float red = dc_red, ir = dc_ir;
  if (finger) {                                        // more blood = more absorbed = less light
    ir  -= dc_ir  * pi       * shape;
    red -= dc_red * pi * r   * shape;
  }
  red += noise(c) * 4.0f;
  ir  += noise(c) * 4.0f;
  c->last_ir_ac = finger && pa_ir > 0 ? shape : 0;

  uint8_t wr = c->regs[REG_FIFO_WR_PTR] & 0x1F;
  if (c->count >= FIFO_DEPTH) {                        // full
    uint8_t ovf = c->regs[REG_OVF_COUNTER] & 0x1F;
    if (ovf < 0x1F) c->regs[REG_OVF_COUNTER] = ovf + 1;
    if (!(c->regs[REG_FIFO_CONFIG] & 0x10)) return;    // no roll-over: drop the new sample
    c->regs[REG_FIFO_RD_PTR] = (c->regs[REG_FIFO_RD_PTR] + 1) & 0x1F;  // overwrite the oldest
    c->count--;
    c->byte_idx = 0;
  }
  for (int i = 0; i < n; i++) {
    uint32_t v = 0;
    if (led[i] == 1 || led[i] == 5)      v = to_counts(c, red);
    else if (led[i] == 2 || led[i] == 6) v = to_counts(c, ir);
    c->fifo[wr][i * 3 + 0] = (v >> 16) & 0x03;
    c->fifo[wr][i * 3 + 1] = (v >> 8) & 0xFF;
    c->fifo[wr][i * 3 + 2] = v & 0xFF;
  }
  c->regs[REG_FIFO_WR_PTR] = (wr + 1) & 0x1F;
  c->count++;

  c->regs[REG_INTR_STATUS_1] |= INT_PPG_RDY;
  uint8_t a_full = c->regs[REG_FIFO_CONFIG] & 0x0F;   // free slots that trigger A_FULL
  if (c->count == FIFO_DEPTH - a_full) c->regs[REG_INTR_STATUS_1] |= INT_A_FULL;
}

// ---------------------------------------------------------------------------
// registers
// ---------------------------------------------------------------------------

static void write_reg(chip_t *c, uint8_t reg, uint8_t v) {
  switch (reg) {
    case REG_INTR_STATUS_1: case REG_INTR_STATUS_2:
    case REG_TEMP_INT: case REG_TEMP_FRAC:
    case REG_REV_ID: case REG_PART_ID:
      return;                                          // read only
    case REG_INTR_ENABLE_1: c->regs[reg] = v & 0xE0; break;
    case REG_INTR_ENABLE_2: c->regs[reg] = v & 0x02; break;
    case REG_FIFO_WR_PTR:
    case REG_FIFO_RD_PTR:
      c->regs[reg] = v & 0x1F;
      c->count = (c->regs[REG_FIFO_WR_PTR] - c->regs[REG_FIFO_RD_PTR]) & 0x1F;
      c->byte_idx = 0;
      break;
    case REG_OVF_COUNTER: c->regs[reg] = v & 0x1F; break;
    case REG_FIFO_DATA: break;
    case REG_MODE_CONFIG:
      if (v & 0x40) {                                  // RESET, clears itself
        reset_regs(c);
        printf("MAX30102: reset\n");
        break;
      }
      c->regs[reg] = v & 0x87;
      break;
    case REG_TEMP_CONFIG:
      if ((v & 0x01) && !c->temp_busy) {
        c->temp_busy = true;
        c->temp_done_ns = get_sim_nanos() + TEMP_CONV_NS;
        c->regs[reg] = 0x01;
      }
      break;
    default:
      c->regs[reg] = v;
  }
  update_int(c);
}

static uint8_t read_reg(chip_t *c, uint8_t reg) {
  uint8_t v;
  switch (reg) {
    case REG_INTR_STATUS_1:
      v = c->regs[reg];
      c->regs[reg] = 0;                                // cleared by reading
      update_int(c);
      return v;
    case REG_INTR_STATUS_2:
      v = c->regs[reg];
      c->regs[reg] = 0;
      update_int(c);
      return v;
    case REG_FIFO_DATA: {
      uint8_t led[MAX_CH];
      int n = channels(c, led);
      if (n == 0) n = 1;
      uint8_t rd = c->regs[REG_FIFO_RD_PTR] & 0x1F;
      v = c->fifo[rd][c->byte_idx];
      if (++c->byte_idx >= n * 3) {                    // whole sample read: next one
        c->byte_idx = 0;
        if (c->count > 0) {
          c->regs[REG_FIFO_RD_PTR] = (rd + 1) & 0x1F;
          c->count--;
        }
      }
      c->regs[REG_INTR_STATUS_1] &= ~(INT_A_FULL | INT_PPG_RDY);
      update_int(c);
      return v;
    }
    default:
      return c->regs[reg];
  }
}

// ---------------------------------------------------------------------------
// I2C
// ---------------------------------------------------------------------------

static bool on_i2c_connect(void *user_data, uint32_t address, bool read) {
  chip_t *c = user_data;
  if (!read) c->first_write = true;
  return true;
}

static uint8_t on_i2c_read(void *user_data) {
  chip_t *c = user_data;
  uint8_t v = read_reg(c, c->ptr);
  if (c->ptr != REG_FIFO_DATA) c->ptr++;               // FIFO_DATA does not advance the pointer
  return v;
}

static bool on_i2c_write(void *user_data, uint8_t data) {
  chip_t *c = user_data;
  if (c->first_write) {                                // first byte = register address
    c->ptr = data;
    c->first_write = false;
    return true;
  }
  write_reg(c, c->ptr, data);
  if (c->ptr != REG_FIFO_DATA) c->ptr++;
  return true;
}

// ---------------------------------------------------------------------------
// display: module, LED window, heart, BPM / SpO2 and a pulse trace
// ---------------------------------------------------------------------------

static void px(chip_t *c, int x, int y, uint8_t r, uint8_t g, uint8_t b) {
  if (x < 0 || y < 0 || x >= DISP_W || y >= DISP_H) return;
  uint8_t *p = &c->pixels[(y * DISP_W + x) * 4];
  p[0] = r; p[1] = g; p[2] = b; p[3] = 0xFF;
}

static void rect(chip_t *c, int x0, int y0, int w, int h, uint8_t r, uint8_t g, uint8_t b) {
  for (int y = y0; y < y0 + h; y++)
    for (int x = x0; x < x0 + w; x++) px(c, x, y, r, g, b);
}

// 3x5 font: 0-9, B, P, M, %, -, S, O
static const uint8_t FONT[17][5] = {
  {7,5,5,5,7}, {2,6,2,2,7}, {7,1,7,4,7}, {7,1,7,1,7}, {5,5,7,1,1},
  {7,4,7,1,7}, {7,4,7,5,7}, {7,1,1,1,1}, {7,5,7,5,7}, {7,5,7,1,7},
  {6,5,6,5,6}, {6,5,6,4,4}, {5,7,7,5,5}, {5,1,2,4,5}, {0,0,7,0,0},
  {7,4,7,1,7}, {7,5,5,5,7},
};

static int glyph_of(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  switch (ch) {
    case 'B': return 10; case 'P': return 11; case 'M': return 12;
    case '%': return 13; case '-': return 14; case 'S': return 15; case 'O': return 16;
  }
  return -1;
}

static void text(chip_t *c, int x, int y, const char *s, uint8_t r, uint8_t g, uint8_t b) {
  for (; *s; s++, x += 4) {
    int gl = glyph_of(*s);
    if (gl < 0) continue;
    for (int row = 0; row < 5; row++)
      for (int bit = 0; bit < 3; bit++)
        if (FONT[gl][row] & (4 >> bit)) px(c, x + bit, y + row, r, g, b);
  }
}

static const uint8_t HEART[7] = { 0x36, 0x7F, 0x7F, 0x7F, 0x3E, 0x1C, 0x08 };   // 7x7

static void draw(chip_t *c) {
  bool  finger  = attr_read_float(c->a_finger) >= 0.5f;
  bool  running = !shut_down(c) && channels(c, (uint8_t[MAX_CH]){0}) > 0;
  float hr      = clampf(attr_read_float(c->a_hr), 20, 250);
  float spo2    = clampf(attr_read_float(c->a_spo2), 70, 100);

  rect(c, 0, 0, DISP_W, DISP_H, 0x4A, 0x1F, 0x6E);                  // purple PCB
  for (int x = 0; x < DISP_W; x++) { px(c, x, 0, 0x33, 0x14, 0x4D); px(c, x, DISP_H - 1, 0x33, 0x14, 0x4D); }
  for (int y = 0; y < DISP_H; y++) { px(c, 0, y, 0x33, 0x14, 0x4D); px(c, DISP_W - 1, y, 0x33, 0x14, 0x4D); }

  // mounting holes
  rect(c, 3, 3, 3, 3, 0xC8, 0xA0, 0x40); px(c, 4, 4, 0x20, 0x10, 0x28);
  rect(c, DISP_W - 6, 3, 3, 3, 0xC8, 0xA0, 0x40); px(c, DISP_W - 5, 4, 0x20, 0x10, 0x28);

  // sensor package with LED window (left) and photodiode (right)
  rect(c, 20, 5, 24, 14, 0x10, 0x10, 0x12);
  rect(c, 21, 6, 22, 12, 0x24, 0x24, 0x28);
  uint8_t red_on = running && c->regs[REG_LED1_PA] ? (uint8_t)(80 + c->regs[REG_LED1_PA] * 175 / 255) : 0;
  rect(c, 23, 8, 7, 8, 0x30 + red_on * 3 / 4, 0x10, 0x14);
  if (red_on) rect(c, 25, 10, 3, 4, 0xFF, 0x50 + red_on / 4, 0x50);
  rect(c, 33, 8, 8, 8, 0x08, 0x0C, 0x18);
  rect(c, 35, 10, 4, 4, 0x18, 0x24, 0x40);

  // heart: bright on the beat
  float beat = finger && running ? pulse_shape(c->phase) : 0;
  uint8_t hr_r = (uint8_t)(0x60 + 0x9F * beat), hr_g = (uint8_t)(0x10 + 0x30 * beat);
  for (int y = 0; y < 7; y++)
    for (int x = 0; x < 7; x++)
      if (HEART[y] & (0x40 >> x)) px(c, 4 + x, 24 + y, hr_r, hr_g, hr_g);

  char buf[16];
  if (finger) snprintf(buf, sizeof buf, "%d BPM", (int)(hr + 0.5f));
  else        snprintf(buf, sizeof buf, "-- BPM");
  text(c, 14, 25, buf, 0xFF, 0xFF, 0xFF);
  if (finger) snprintf(buf, sizeof buf, "SPO2 %d%%", (int)(spo2 + 0.5f));
  else        snprintf(buf, sizeof buf, "SPO2 --%%");
  text(c, 14, 32, buf, 0x80, 0xE0, 0xFF);

  // pulse trace
  rect(c, 2, WAVE_Y - 1, DISP_W - 4, WAVE_H + 1, 0x0C, 0x14, 0x10);
  for (int x = 2; x < DISP_W - 2; x++) {
    int8_t v = c->wave[x];
    if (v < 0) continue;
    int y = WAVE_Y + WAVE_H - 2 - v;
    px(c, x, y, 0x40, 0xFF, 0x60);
    if (x > 2 && c->wave[x - 1] >= 0) {               // join to the previous point
      int yp = WAVE_Y + WAVE_H - 2 - c->wave[x - 1];
      for (int yy = (yp < y ? yp : y); yy <= (yp < y ? y : yp); yy++) px(c, x, yy, 0x40, 0xFF, 0x60);
    }
  }

  uint32_t w = c->fb_w < DISP_W ? c->fb_w : DISP_W;
  uint32_t h = c->fb_h < DISP_H ? c->fb_h : DISP_H;
  for (uint32_t y = 0; y < h; y++)
    buffer_write(c->fb, y * c->fb_w * 4, &c->pixels[y * DISP_W * 4], w * 4);
}

// ---------------------------------------------------------------------------
// model
// ---------------------------------------------------------------------------

static void on_timer(void *user_data) {
  chip_t *c = user_data;
  uint64_t now = get_sim_nanos();

  // samples, made from sim time so any rate is exact
  uint8_t led[MAX_CH];
  bool running = !shut_down(c) && channels(c, led) > 0;
  uint32_t key = running ? ((uint32_t)c->regs[REG_MODE_CONFIG] << 16 |
                            (uint32_t)(c->regs[REG_SPO2_CONFIG] & 0x1C) << 8 |
                            (c->regs[REG_FIFO_CONFIG] & 0xE0)) : 0;
  if (key != c->cfg_key) {                            // sampling started or its timing changed
    c->cfg_key = key;
    c->start_ns = now;
    c->produced = 0;
  }
  if (running) {
    double period = sample_period_ns(c);
    uint64_t due = (uint64_t)((now - c->start_ns) / period);
    int guard = 0;
    while (c->produced < due && guard++ < 64) {
      make_sample(c);
      c->produced++;
    }
    c->produced = due;                                // never fall behind
  }

  // temperature conversion
  if (c->temp_busy && now >= c->temp_done_ns) {
    float t = clampf(attr_read_float(c->a_temp), -40, 85);
    int ti = (int)floorf(t);
    c->regs[REG_TEMP_INT]  = (uint8_t)(int8_t)ti;
    c->regs[REG_TEMP_FRAC] = (uint8_t)((t - ti) * 16.0f) & 0x0F;
    c->regs[REG_TEMP_CONFIG] = 0;
    c->regs[REG_INTR_STATUS_2] |= INT_DIE_TEMP;
    c->temp_busy = false;
  }
  update_int(c);

  // trace: one column every 20 ms (about 1.2 s across)
  if (++c->wave_acc >= 20) {
    c->wave_acc = 0;
    memmove(&c->wave[0], &c->wave[1], DISP_W - 1);
    bool finger = attr_read_float(c->a_finger) >= 0.5f;
    c->wave[DISP_W - 1] = running ? (int8_t)((finger ? pulse_shape(c->phase) : 0) * (WAVE_H - 3) + 0.5f) : -1;
  }
  if (++c->ticks >= DISPLAY_EVERY) {
    c->ticks = 0;
    draw(c);
  }
}

void chip_init(void) {
  chip_t *c = calloc(1, sizeof(chip_t));

  pin_init("VIN", INPUT);
  pin_init("GND", INPUT);
  c->int_pin = pin_init("INT", OUTPUT_HIGH);

  c->a_hr     = attr_init_float("heartRate", 72.0f);
  c->a_spo2   = attr_init_float("spo2", 98.0f);
  c->a_finger = attr_init_float("finger", 1.0f);
  c->a_pi     = attr_init_float("perfusion", 0.5f);
  c->a_temp   = attr_init_float("temperature", 31.0f);

  c->rng = 12345;
  memset(c->wave, -1, sizeof c->wave);
  reset_regs(c);

  const i2c_config_t i2c = {
    .address    = I2C_ADDR,
    .scl        = pin_init("SCL", INPUT_PULLUP),
    .sda        = pin_init("SDA", INPUT_PULLUP),
    .connect    = on_i2c_connect,
    .read       = on_i2c_read,
    .write      = on_i2c_write,
    .user_data  = c,
  };
  i2c_init(&i2c);

  c->fb = framebuffer_init(&c->fb_w, &c->fb_h);
  draw(c);
  update_int(c);

  const timer_config_t tcfg = { .callback = on_timer, .user_data = c };
  c->timer = timer_init(&tcfg);
  timer_start(c->timer, TICK_US, true);

  printf("MAX30102 ready: I2C 0x57, part ID 0x15\n");
}
