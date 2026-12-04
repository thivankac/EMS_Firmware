#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define SSD1306_PHYS_WIDTH   128
#define SSD1306_PHYS_HEIGHT  64

typedef enum {
    SSD1306_ROTATION_0 = 0,    // Landscape (128x64) - default
    SSD1306_ROTATION_90,       // Portrait (64x128) - 90 deg clockwise
    SSD1306_ROTATION_180,      // Landscape inverted (128x64)
    SSD1306_ROTATION_270,      // Portrait (64x128) - 90 deg counter-clockwise (to left)
} ssd1306_rotation_t;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the SSD1306 OLED display via I2C.
 *        Automatically detects address 0x3C or 0x3D.
 * @return ESP_OK on success, or error code on failure.
 */
esp_err_t ssd1306_init(void);

/**
 * @brief Set display orientation (0, 90, 180, or 270 degrees).
 */
void ssd1306_set_rotation(ssd1306_rotation_t rot);

/**
 * @brief Get current display orientation.
 */
ssd1306_rotation_t ssd1306_get_rotation(void);

/**
 * @brief Get current logical width in pixels (64 in portrait, 128 in landscape).
 */
int ssd1306_get_width(void);

/**
 * @brief Get current logical height in pixels (128 in portrait, 64 in landscape).
 */
int ssd1306_get_height(void);

/**
 * @brief Clear the display buffer (all pixels OFF).
 */
void ssd1306_clear(void);

/**
 * @brief Set or clear a single pixel in the framebuffer.
 * @param x Logical X coordinate (0..width-1)
 * @param y Logical Y coordinate (0..height-1)
 * @param on true to turn pixel ON, false to turn OFF
 */
void ssd1306_draw_pixel(int x, int y, bool on);

/**
 * @brief Draw a single character at (x, y) using the 5x7 font.
 * @param x Logical X coordinate
 * @param y Logical Y coordinate
 * @param c ASCII character
 * @param invert true for inverted colors
 */
void ssd1306_draw_char(int x, int y, char c, bool invert);

/**
 * @brief Draw an ASCII string at (x, y).
 * @param x Logical X coordinate
 * @param y Logical Y coordinate
 * @param str Null-terminated ASCII string
 * @param invert true to invert text colors
 */
void ssd1306_draw_string(int x, int y, const char *str, bool invert);

/**
 * @brief Draw a horizontal line.
 */
void ssd1306_draw_hline(int x, int y, int width, bool on);

/**
 * @brief Draw a vertical line.
 */
void ssd1306_draw_vline(int x, int y, int height, bool on);

/**
 * @brief Draw a rectangle (outline or filled).
 */
void ssd1306_draw_rect(int x, int y, int w, int h, bool fill, bool on);

/**
 * @brief Turn the OLED panel ON (0xAF) or OFF (0xAE) to save power.
 */
void ssd1306_set_power(bool on);

/**
 * @brief Push the internal framebuffer to the SSD1306 display via I2C.
 * @return ESP_OK on success, or error code on failure.
 */
esp_err_t ssd1306_update(void);

#ifdef __cplusplus
}
#endif
