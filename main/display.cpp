#include "display.h"

#include <ESP32-HUB75-MatrixPanel-I2S-DMA.h>

#include "font5x7.h"
#include "nvs_settings.h"
#if CONFIG_BOARD_TIDBYT_GEN2
#define R1 5
#define G1 23
#define BL1 4
#define R2 2
#define G2 22
#define BL2 32

#define CH_A 25
#define CH_B 21
#define CH_C 26
#define CH_D 19
#define CH_E -1  // assign to pin 14 if using more than two panels

#define LAT 18
#define OE 27
#define CLK 15

#elif CONFIG_BOARD_TRONBYT_S3_WIDE
#define R1 4
#define G1 5
#define BL1 6
#define R2 7
#define G2 15
#define BL2 16

#define CH_A 17
#define CH_B 18
#define CH_C 8
#define CH_D 3
#define CH_E 46
#define LAT 9
#define OE 10
#define CLK 11

#define WIDTH 128
#define HEIGHT 64
#elif CONFIG_BOARD_TRONBYT_S3
#define R1 4
#define G1 6
#define BL1 5
#define R2 7
#define G2 16
#define BL2 15

#define CH_A 17
#define CH_B 18
#define CH_C 8
#define CH_D 3
#define CH_E -1

#define LAT 9
#define OE 10
#define CLK 11
#elif CONFIG_BOARD_PIXOTICKER
#define R1 2
#define G1 4
#define BL1 15
#define R2 16
#define G2 17
#define BL2 27
#define CH_A 5
#define CH_B 18
#define CH_C 19
#define CH_D 21
#define CH_E 12
#define CLK 22
#define LAT 26
#define OE 25

#elif CONFIG_BOARD_WAVESHARE_S3
#define R1 4
#define G1 5
#define BL1 6
#define R2 7
#define G2 15
#define BL2 16

#define CH_A 18
#define CH_B 8
#define CH_C 3
#define CH_D 42
#define CH_E 9

#define LAT 40
#define OE 2
#define CLK 41

#elif CONFIG_BOARD_MATRIXPORTAL_S3_WIDE
#define R1 42
#define G1 41
#define BL1 40
#define R2 38
#define G2 39
#define BL2 37
#define CH_A 45
#define CH_B 36
#define CH_C 48
#define CH_D 35
// Address E is GPIO 21 on a stock MatrixPortal S3, exactly as on the 64x32
// and 64x64 targets above - every other pin in this block is identical to
// theirs, so E cannot differ. Adafruit's Address-E solder jumper selects
// which HUB75 CONNECTOR PIN (8 or 16) GPIO 21 reaches; "8" there is a
// connector pin number, not a GPIO. This was 8 until 2026-09-16, which
// left a 1/32-scan panel without its top address bit: rows 32-63 alias
// onto 0-31 and the image looks vertically doubled rather than dead.
#define CH_E 21
#define CLK 2
#define LAT 47
#define OE 14

#define WIDTH 128
#define HEIGHT 64

#elif CONFIG_BOARD_MATRIXPORTAL_S3
//                     R1, G1, B1, R2, G2, B2
// uint8_t rgbPins[] = {42, 41, 40, 38, 39, 37};
// uint8_t addrPins[] = {45, 36, 48, 35, 21};
// uint8_t clockPin = 2;
// uint8_t latchPin = 47;
// uint8_t oePin = 14;
#define R1 42
#define G1 41
#define BL1 40
#define R2 38
#define G2 39
#define BL2 37
#define CH_A 45
#define CH_B 36
#define CH_C 48
#define CH_D 35
#define CH_E 21
#define CLK 2
#define LAT 47
#define OE 14
#else  // GEN1 from here down.
#define R1 2
#define G1 22
#define BL1 21
#define R2 4
#define G2 27
#define BL2 23
#define CH_A 26
#define CH_B 5
#define CH_C 25
#define CH_D 18
#define CH_E -1  // assign to pin 14 if using more than two panels

#define LAT 19
#define OE 32
#define CLK 33

// Genuine Tidbyt hardware: match the stock HDK brightness convention
// (0-100% feeds setBrightness8() 1:1, ~39% max panel PWM duty).
#define BRIGHTNESS_8BIT_MAX 100
#endif

#ifndef WIDTH
#define WIDTH 64
#endif

// Boards that drive a fixed 128x64 panel set HEIGHT in their block above.
// Everything else is a 64-wide panel that is either 32 or 64 rows tall, which
// is the same wiring either way plus the E address line, so the row count
// comes from the build target rather than from a separate board definition.
#ifndef HEIGHT
#if CONFIG_PANEL_HEIGHT_64
#define HEIGHT 64
#else
#define HEIGHT 32
#endif
#endif

// A four-scan 64x64 panel is electrically a 128x32 two-scan panel with the
// 8-row groups folded side by side, so the DMA engine runs 128x32 and every
// logical pixel is remapped on the way in. The transform is the library's
// ScanTypeMapping<FOUR_SCAN_64PX_HIGH> with pixel_base = WIDTH, inlined here
// because the firmware draws through its own path rather than the virtual
// panel class.
#if CONFIG_PANEL_FOUR_SCAN_64
#undef HEIGHT
#define HEIGHT 64
#define DMA_WIDTH (WIDTH * 2)
#define DMA_HEIGHT (HEIGHT / 2)
static inline void four_scan_map(int *x, int *y) {
  int yy = *y;
  if ((yy & 8) != ((yy & 16) >> 1)) {
    yy = ((yy & 0b11000) ^ 0b11000) + (yy & 0b11100111);
  }
  if ((yy & 8) == 0) {
    *x += ((*x / WIDTH) + 1) * WIDTH;
  } else {
    *x += (*x / WIDTH) * WIDTH;
  }
  *y = (yy >> 4) * 8 + (yy & 0b00000111);
}
#else
#define DMA_WIDTH WIDTH
#define DMA_HEIGHT HEIGHT
#endif

static MatrixPanel_I2S_DMA *_matrix;
static uint8_t _brightness = DISPLAY_DEFAULT_BRIGHTNESS;
static const char *TAG = "display";

// Per-board ceiling for the 0-100% -> setBrightness8() (0-255) mapping.
// Genuine Tidbyt hardware (Gen1/Gen2) defines this as 100 in its board block
// above, matching the stock HDK convention where the brightness percentage
// feeds setBrightness8() 1:1 (max ~39% panel PWM duty). Third-party panels with
// no Tidbyt reference fall back to the legacy 230 (~90% duty) and can be tuned
// empirically per board.
#ifndef BRIGHTNESS_8BIT_MAX
#define BRIGHTNESS_8BIT_MAX 230
#endif

static inline uint8_t brightness_percent_to_8bit(uint8_t pct) {
  return (uint8_t)(((uint32_t)pct * BRIGHTNESS_8BIT_MAX + 50) / 100);
}

int display_initialize(void) {
#if CONFIG_FORCE_SWAP_COLORS_OFF
  // Service build: correct the stored flag, then carry on normally. The
  // panel this is for shows blue as green because the target default swaps
  // G/B for Adafruit's own panels.
  if (nvs_get_swap_colors()) {
    nvs_set_swap_colors(false);
    esp_err_t err = nvs_save_settings();
    ESP_LOGW(TAG, "FORCE_SWAP_COLORS_OFF: wrote swap_colors=false (%s)",
             esp_err_to_name(err));
  } else {
    ESP_LOGW(TAG, "FORCE_SWAP_COLORS_OFF: swap_colors already false");
  }
#endif

  // Get swap_colors setting
  bool swap_colors = nvs_get_swap_colors();
#if CONFIG_FORCE_SWAP_COLORS_ON
  // Diagnostic build: override the stored value for this boot only. Nothing
  // is written back, so flashing the normal firmware restores the setting.
  swap_colors = true;
  ESP_LOGW(TAG, "FORCE_SWAP_COLORS_ON: overriding NVS for this boot only");
#endif

  // Initialize all pins to their default configuration
  int8_t pin_R1 = R1, pin_G1 = G1, pin_BL1 = BL1;
  int8_t pin_R2 = R2, pin_G2 = G2, pin_BL2 = BL2;

  // Apply board-specific color swap
  if (swap_colors) {
#if CONFIG_BOARD_MATRIXPORTAL_S3 || CONFIG_BOARD_MATRIXPORTAL_S3_WIDE || CONFIG_BOARD_TRONBYT_S3
    // Swap green and blue channels
    int8_t tmp = pin_G1; pin_G1 = pin_BL1; pin_BL1 = tmp;
    tmp = pin_G2; pin_G2 = pin_BL2; pin_BL2 = tmp;
#elif CONFIG_BOARD_TIDBYT_GEN1
    // Rotate R -> BL -> G -> R
    int8_t tmp = pin_R1; pin_R1 = pin_BL1; pin_BL1 = pin_G1; pin_G1 = tmp;
    tmp = pin_R2; pin_R2 = pin_BL2; pin_BL2 = pin_G2; pin_G2 = tmp;
#endif
  }

  ESP_LOGI(TAG, "Initializing display with swap_colors=%s",
           swap_colors ? "true" : "false");

  // Initialize the panel.
  HUB75_I2S_CFG::i2s_pins pins = {pin_R1,  pin_G1, pin_BL1, pin_R2, pin_G2,
                                  pin_BL2, CH_A,   CH_B,    CH_C,   CH_D,
                                  CH_E,    LAT,    OE,      CLK};

#if CONFIG_NO_INVERT_CLOCK_PHASE
  bool invert_clock_phase = false;
#else
  bool invert_clock_phase = true;
#endif

#if CONFIG_PANEL_LINE_DRIVER_595
#define LINE_DRIVER HUB75_I2S_CFG::TYPE595
#elif CONFIG_PANEL_LINE_DRIVER_SM5266P
#define LINE_DRIVER HUB75_I2S_CFG::SM5266P
#else
#define LINE_DRIVER HUB75_I2S_CFG::TYPE138
#endif

  HUB75_I2S_CFG mxconfig(DMA_WIDTH,               // width
                         DMA_HEIGHT,              // height
                         1,                       // chain length
                         pins,                    // pin mapping
                         HUB75_I2S_CFG::FM6126A,  // driver chip
                         LINE_DRIVER,             // line driver
                         true,                    // double-buffering
                         HUB75_I2S_CFG::HZ_10M,   // clock speed
                         1,                       // latch blanking
                         invert_clock_phase       // invert clock phase
  );

  _matrix = new MatrixPanel_I2S_DMA(mxconfig);

  if (!_matrix->begin()) {
    ESP_LOGE(TAG, "MatrixPanel_I2S_DMA begin() failed");
    delete _matrix;
    _matrix = NULL;
    return 1;
  }

  // Apply stored brightness immediately so reboots (especially at night with
  // brightness 0) don't flash the boot animation at full brightness.
  uint8_t brightness_pct = nvs_get_brightness();
  _matrix->setBrightness8(brightness_percent_to_8bit(brightness_pct));
  _brightness = brightness_pct;
  ESP_LOGI(TAG, "Restored brightness to %d%%", brightness_pct);

  return 0;
}

void display_set_brightness(uint8_t brightness_pct) {
  if (brightness_pct > DISPLAY_MAX_BRIGHTNESS) {
    ESP_LOGW(TAG, "Ignoring invalid brightness %u (valid range %d-%d)",
             brightness_pct, DISPLAY_MIN_BRIGHTNESS, DISPLAY_MAX_BRIGHTNESS);
    return;
  }
  if (brightness_pct != _brightness) {
    uint8_t brightness_8bit = brightness_percent_to_8bit(brightness_pct);

    ESP_LOGI(TAG, "Setting brightness to %d%% (%d)", brightness_pct,
             brightness_8bit);
    _matrix->setBrightness8(brightness_8bit);
    _matrix->clearScreen();
    _brightness = brightness_pct;
    esp_err_t err = nvs_set_brightness(brightness_pct);
    if (err != ESP_OK) {
      ESP_LOGW(TAG, "Failed to store brightness: %s", esp_err_to_name(err));
    } else if ((err = nvs_persist_brightness()) != ESP_OK) {
      ESP_LOGW(TAG, "Failed to persist brightness: %s", esp_err_to_name(err));
    }
  }
}

void display_shutdown(void) {
  _matrix->clearScreen();
  _matrix->stopDMAoutput();
  delete _matrix;
  _matrix = NULL;
}

void display_draw(const uint8_t *pix, int width, int height, int channels,
                  int ixR, int ixG, int ixB) {
  int scale = 1;
#if CONFIG_BOARD_TRONBYT_S3_WIDE || CONFIG_BOARD_MATRIXPORTAL_S3_WIDE
  if (width == 64 && height == 32) {
    scale = 2;  // Scale up to 128x64
  }
#endif

  const int drawn_w = width * scale;
  const int drawn_h = height * scale;

  // An image smaller than the panel - a 64x32 app on a 64x64 panel, say -
  // covers only part of the buffer, and this draws straight into the DMA
  // buffer without clearing. The rows it does not cover would otherwise keep
  // what was in THIS buffer two frames ago, which double buffering turns into
  // a frozen remnant alternating between two old frames. Centre it and clear
  // the rest so what lands on the panel is defined by this frame alone.
  int off_x = (WIDTH - drawn_w) / 2;
  int off_y = (HEIGHT - drawn_h) / 2;
  if (off_x < 0) {
    off_x = 0;
  }
  if (off_y < 0) {
    off_y = 0;
  }
  if (drawn_w < WIDTH || drawn_h < HEIGHT) {
    _matrix->clearScreen();
  }

  for (unsigned int i = 0; i < height; i++) {
    for (unsigned int j = 0; j < width; j++) {
      const uint8_t *p = &pix[(i * width + j) * channels];
      uint8_t r = p[ixR];
      uint8_t g = p[ixG];
      uint8_t b = p[ixB];

      // Draw each pixel scaled up (2x2 pixels for each original pixel)
      for (int sy = 0; sy < scale; sy++) {
        for (int sx = 0; sx < scale; sx++) {
          int px = off_x + j * scale + sx;
          int py = off_y + i * scale + sy;
#if CONFIG_PANEL_FOUR_SCAN_64
          four_scan_map(&px, &py);
#endif
          _matrix->drawPixelRGB888(px, py, r, g, b);
        }
      }
    }
  }
  _matrix->flipDMABuffer();
}

void display_clear(void) { _matrix->clearScreen(); }

void display_draw_pixel(int x, int y, uint8_t r, uint8_t g, uint8_t b) {
  if (_matrix != NULL) {
#if CONFIG_PANEL_FOUR_SCAN_64
    four_scan_map(&x, &y);
#endif
    _matrix->drawPixelRGB888(x, y, r, g, b);
    _matrix->flipDMABuffer();
  }
}

void draw_error_indicator_pixel(void) { display_draw_pixel(0, 0, 100, 0, 0); }

void display_fill_rect(int x, int y, int w, int h, uint8_t r, uint8_t g,
                       uint8_t b) {
  if (_matrix != NULL) {
    for (int iy = y; iy < y + h; iy++) {
      for (int ix = x; ix < x + w; ix++) {
        _matrix->drawPixelRGB888(ix, iy, r, g, b);
      }
    }
  }
}

void display_text(const char *text, int x, int y, uint8_t r, uint8_t g,
                  uint8_t b, int scale) {
  if (_matrix == NULL || text == NULL) {
    return;
  }

  int cursor_x = x;
  int cursor_y = y;

  // Iterate through each character in the string
  for (int i = 0; text[i] != '\0'; i++) {
    char c = text[i];

    // Check if character is in font range
    if (c < FONT5X7_FIRST_CHAR || c > FONT5X7_LAST_CHAR) {
      c = ' ';  // Replace unsupported characters with space
    }

    // Get font data for this character
    int char_index = c - FONT5X7_FIRST_CHAR;
    const uint8_t *char_data = font5x7[char_index];

    // Draw each column of the character
    for (int col = 0; col < FONT5X7_CHAR_WIDTH; col++) {
      uint8_t column_data = char_data[col];

      // Draw each row in the column
      for (int row = 0; row < FONT5X7_CHAR_HEIGHT; row++) {
        if (column_data & (1 << row)) {
          // Draw pixel(s) based on scale
          for (int sy = 0; sy < scale; sy++) {
            for (int sx = 0; sx < scale; sx++) {
              int px = cursor_x + (col * scale) + sx;
              int py = cursor_y + (row * scale) + sy;

              // Check bounds
              if (px >= 0 && px < WIDTH && py >= 0 && py < HEIGHT) {
                _matrix->drawPixelRGB888(px, py, r, g, b);
              }
            }
          }
        }
      }
    }

    // Move cursor to next character position (5 pixels + 1 pixel spacing)
    cursor_x += (FONT5X7_CHAR_WIDTH + 1) * scale;
  }

  // Note: Not flipping buffer here anymore - caller must call display_flip()
}

void display_flip(void) {
  if (_matrix != NULL) {
    _matrix->flipDMABuffer();
  }
}
