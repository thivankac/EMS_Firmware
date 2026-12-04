#include "ssd1306.h"
#include "board.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "ssd1306";

#define SSD1306_BUFFER_SIZE ((SSD1306_PHYS_WIDTH * SSD1306_PHYS_HEIGHT) / 8) // 1024 bytes

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static ssd1306_rotation_t      s_rotation = SSD1306_ROTATION_270; // 90 degrees counter-clockwise (to left)

// Buffer prefix 0x40 is SSD1306 data control byte (Co=0, D/C#=1)
static uint8_t s_tx_buf[1 + SSD1306_BUFFER_SIZE];
#define s_buffer (&s_tx_buf[1])

// Standard 5x7 ASCII font table (characters 32 ' ' to 126 '~')
static const uint8_t font5x7[95][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // 32 ' '
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // 33 '!'
    {0x00, 0x07, 0x00, 0x07, 0x00}, // 34 '"'
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // 35 '#'
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // 36 '$'
    {0x23, 0x13, 0x08, 0x64, 0x62}, // 37 '%'
    {0x36, 0x49, 0x55, 0x22, 0x50}, // 38 '&'
    {0x00, 0x05, 0x03, 0x00, 0x00}, // 39 '''
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // 40 '('
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // 41 ')'
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // 42 '*'
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // 43 '+'
    {0x00, 0x50, 0x30, 0x00, 0x00}, // 44 ','
    {0x08, 0x08, 0x08, 0x08, 0x08}, // 45 '-'
    {0x00, 0x60, 0x60, 0x00, 0x00}, // 46 '.'
    {0x20, 0x10, 0x08, 0x04, 0x02}, // 47 '/'
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 48 '0'
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 49 '1'
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 50 '2'
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 51 '3'
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 52 '4'
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 53 '5'
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 54 '6'
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 55 '7'
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 56 '8'
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 57 '9'
    {0x00, 0x36, 0x36, 0x00, 0x00}, // 58 ':'
    {0x00, 0x56, 0x36, 0x00, 0x00}, // 59 ';'
    {0x08, 0x14, 0x22, 0x41, 0x00}, // 60 '<'
    {0x14, 0x14, 0x14, 0x14, 0x14}, // 61 '='
    {0x00, 0x41, 0x22, 0x14, 0x08}, // 62 '>'
    {0x02, 0x01, 0x51, 0x09, 0x06}, // 63 '?'
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // 64 '@'
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 65 'A'
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // 66 'B'
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // 67 'C'
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 68 'D'
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // 69 'E'
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // 70 'F'
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 71 'G'
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 72 'H'
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // 73 'I'
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // 74 'J'
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // 75 'K'
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // 76 'L'
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 77 'M'
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 78 'N'
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 79 'O'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 80 'P'
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 81 'Q'
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // 82 'R'
    {0x46, 0x49, 0x49, 0x49, 0x31}, // 83 'S'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 84 'T'
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 85 'U'
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 86 'V'
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 87 'W'
    {0x63, 0x14, 0x08, 0x14, 0x63}, // 88 'X'
    {0x07, 0x08, 0x70, 0x08, 0x07}, // 89 'Y'
    {0x61, 0x51, 0x49, 0x45, 0x43}, // 90 'Z'
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // 91 '['
    {0x02, 0x04, 0x08, 0x10, 0x20}, // 92 '\'
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // 93 ']'
    {0x04, 0x02, 0x01, 0x02, 0x04}, // 94 '^'
    {0x40, 0x40, 0x40, 0x40, 0x40}, // 95 '_'
    {0x00, 0x01, 0x02, 0x04, 0x00}, // 96 '`'
    {0x20, 0x54, 0x54, 0x54, 0x78}, // 97 'a'
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // 98 'b'
    {0x38, 0x44, 0x44, 0x44, 0x20}, // 99 'c'
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // 100 'd'
    {0x38, 0x54, 0x54, 0x54, 0x18}, // 101 'e'
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // 102 'f'
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, // 103 'g'
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // 104 'h'
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // 105 'i'
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // 106 'j'
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // 107 'k'
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // 108 'l'
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // 109 'm'
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // 110 'n'
    {0x38, 0x44, 0x44, 0x44, 0x38}, // 111 'o'
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // 112 'p'
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // 113 'q'
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // 114 'r'
    {0x48, 0x54, 0x54, 0x54, 0x20}, // 115 's'
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // 116 't'
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // 117 'u'
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // 118 'v'
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // 119 'w'
    {0x44, 0x28, 0x10, 0x28, 0x44}, // 120 'x'
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // 121 'y'
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // 122 'z'
    {0x00, 0x08, 0x36, 0x41, 0x00}, // 123 '{'
    {0x00, 0x00, 0x7F, 0x00, 0x00}, // 124 '|'
    {0x00, 0x41, 0x36, 0x08, 0x00}, // 125 '}'
    {0x10, 0x08, 0x08, 0x10, 0x08}  // 126 '~'
};

// Initialization commands from Section 4.4.2 of datasheet
static const uint8_t init_cmds[] = {
    0x00,       // Co=0, D/C#=0 (command stream)
    0xAE,       // Display OFF
    0xD5, 0x80, // Display Clock Divide Ratio / Osc Frequency
    0xA8, 0x3F, // Multiplex Ratio (64 mux = 0x3F)
    0xD3, 0x00, // Display Offset (0)
    0x40,       // Display Start Line (0)
    0x8D, 0x14, // Charge Pump Setting (0x14 = Enable internal 7.5V DC/DC)
    0x20, 0x00, // Memory Addressing Mode (0x00 = Horizontal)
    0xA1,       // Segment Re-Map (Column 127 is SEG0)
    0xC8,       // COM Output Scan Direction (Remapped, COM[N-1] to COM0)
    0xDA, 0x12, // COM Pins Hardware Configuration
    0x81, 0xCF, // Contrast Control (0xCF)
    0xD9, 0xF1, // Pre-Charge Period (Phase 1 = 1 DCLK, Phase 2 = 15 DCLK)
    0xDB, 0x30, // VCOMH Deselect Level
    0xA4,       // Entire Display ON (Follow RAM content)
    0xA6,       // Normal Display (non-inverted)
    0x2E,       // Deactivate Scroll
    0xAF        // Display ON
};

esp_err_t ssd1306_init(void)
{
    s_tx_buf[0] = 0x40; // Co=0, D/C#=1 (data stream)
    ssd1306_clear();

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C bus: %s", esp_err_to_name(err));
        return err;
    }

    // Auto-detect I2C address: probe 0x3C first, then 0x3D
    const uint8_t addrs[] = {0x3C, 0x3D};
    bool found = false;

    for (int i = 0; i < 2; i++) {
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addrs[i],
            .scl_speed_hz = 400000,
        };

        err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
        if (err == ESP_OK) {
            uint8_t test_cmd[] = {0x00, 0xAE}; // Send Display OFF
            err = i2c_master_transmit(s_dev, test_cmd, sizeof(test_cmd), 50);
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "SSD1306 OLED found at I2C address 0x%02X", addrs[i]);
                found = true;
                break;
            }
            i2c_master_bus_rm_device(s_dev);
            s_dev = NULL;
        }
    }

    if (!found) {
        ESP_LOGE(TAG, "SSD1306 not detected on I2C bus (checked 0x3C and 0x3D)");
        return ESP_ERR_NOT_FOUND;
    }

    // Send complete initialization command sequence
    err = i2c_master_transmit(s_dev, init_cmds, sizeof(init_cmds), 100);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send initialization commands: %s", esp_err_to_name(err));
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(100)); // Allow charge pump to stabilize

    // Clear display RAM
    ssd1306_clear();
    ssd1306_update();

    ESP_LOGI(TAG, "SSD1306 initialized successfully");
    return ESP_OK;
}

void ssd1306_set_rotation(ssd1306_rotation_t rot)
{
    s_rotation = rot;
}

ssd1306_rotation_t ssd1306_get_rotation(void)
{
    return s_rotation;
}

int ssd1306_get_width(void)
{
    return (s_rotation == SSD1306_ROTATION_90 || s_rotation == SSD1306_ROTATION_270)
               ? SSD1306_PHYS_HEIGHT
               : SSD1306_PHYS_WIDTH;
}

int ssd1306_get_height(void)
{
    return (s_rotation == SSD1306_ROTATION_90 || s_rotation == SSD1306_ROTATION_270)
               ? SSD1306_PHYS_WIDTH
               : SSD1306_PHYS_HEIGHT;
}

void ssd1306_clear(void)
{
    memset(s_buffer, 0x00, SSD1306_BUFFER_SIZE);
}

void ssd1306_draw_pixel(int x, int y, bool on)
{
    int phys_x = 0;
    int phys_y = 0;

    switch (s_rotation)
    {
    case SSD1306_ROTATION_0:
        if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
        phys_x = x;
        phys_y = y;
        break;

    case SSD1306_ROTATION_90: // 90 deg clockwise
        if (x < 0 || x >= 64 || y < 0 || y >= 128) return;
        phys_x = y;
        phys_y = 63 - x;
        break;

    case SSD1306_ROTATION_180:
        if (x < 0 || x >= 128 || y < 0 || y >= 64) return;
        phys_x = 127 - x;
        phys_y = 63 - y;
        break;

    case SSD1306_ROTATION_270: // 90 deg counter-clockwise (to left)
        if (x < 0 || x >= 64 || y < 0 || y >= 128) return;
        phys_x = 127 - y;
        phys_y = x;
        break;
    }

    int page = phys_y / 8;
    int bit  = phys_y % 8;
    int index = phys_x + (page * 128);

    if (on) {
        s_buffer[index] |= (1 << bit);
    } else {
        s_buffer[index] &= ~(1 << bit);
    }
}

void ssd1306_draw_char(int x, int y, char c, bool invert)
{
    if (c < 32 || c > 126) c = ' ';
    const uint8_t *glyph = font5x7[c - 32];

    for (int col = 0; col < 5; col++) {
        uint8_t line = glyph[col];
        for (int row = 0; row < 7; row++) {
            bool pixel = (line >> row) & 0x01;
            if (invert) pixel = !pixel;
            ssd1306_draw_pixel(x + col, y + row, pixel);
        }
    }

    // 6th column: spacing
    for (int row = 0; row < 7; row++) {
        ssd1306_draw_pixel(x + 5, y + row, invert);
    }
}

void ssd1306_draw_string(int x, int y, const char *str, bool invert)
{
    int max_w = ssd1306_get_width();
    while (*str) {
        if (x + 6 > max_w) break;
        ssd1306_draw_char(x, y, *str++, invert);
        x += 6;
    }
}

void ssd1306_draw_hline(int x, int y, int width, bool on)
{
    for (int i = 0; i < width; i++) {
        ssd1306_draw_pixel(x + i, y, on);
    }
}

void ssd1306_draw_vline(int x, int y, int height, bool on)
{
    for (int i = 0; i < height; i++) {
        ssd1306_draw_pixel(x, y + i, on);
    }
}

void ssd1306_draw_rect(int x, int y, int w, int h, bool fill, bool on)
{
    if (fill) {
        for (int i = 0; i < w; i++) {
            for (int j = 0; j < h; j++) {
                ssd1306_draw_pixel(x + i, y + j, on);
            }
        }
    } else {
        ssd1306_draw_hline(x, y, w, on);
        ssd1306_draw_hline(x, y + h - 1, w, on);
        for (int j = 0; j < h; j++) {
            ssd1306_draw_pixel(x, y + j, on);
            ssd1306_draw_pixel(x + w - 1, y + j, on);
        }
    }
}

void ssd1306_set_power(bool on)
{
    if (s_dev == NULL) return;
    uint8_t cmd[2] = { 0x00, (uint8_t)(on ? 0xAF : 0xAE) };
    i2c_master_transmit(s_dev, cmd, sizeof(cmd), 50);
}

esp_err_t ssd1306_update(void)
{
    if (s_dev == NULL) return ESP_ERR_INVALID_STATE;

    // Set column address range 0..127 and page address range 0..7
    static const uint8_t setup_cmds[] = {
        0x00,       // Co=0, D/C#=0 (command stream)
        0x21, 0x00, 127, // Set Column Address range
        0x22, 0x00, 7    // Set Page Address range
    };

    esp_err_t err = i2c_master_transmit(s_dev, setup_cmds, sizeof(setup_cmds), 50);
    if (err != ESP_OK) return err;

    // Transmit framebuffer (1 byte prefix 0x40 + 1024 bytes pixel data)
    return i2c_master_transmit(s_dev, s_tx_buf, sizeof(s_tx_buf), 200);
}
