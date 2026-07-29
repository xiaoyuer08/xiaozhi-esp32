#include "st7735s_panel.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io_interface.h"
#include "esp_lcd_panel_interface.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "st7735s";

typedef struct {
    esp_lcd_panel_t base;
    esp_lcd_panel_io_handle_t io;
    int reset_gpio_num;
    bool reset_level;
    bool inited;
} st7735s_panel_t;

static esp_err_t st7735s_panel_del(esp_lcd_panel_t *panel);
static esp_err_t st7735s_panel_reset(esp_lcd_panel_t *panel);
static esp_err_t st7735s_panel_init(esp_lcd_panel_t *panel);
static esp_err_t st7735s_panel_draw_bitmap(esp_lcd_panel_t *panel, int x0, int y0, int x1, int y1, const void *color_data);
static esp_err_t st7735s_panel_invert_color(esp_lcd_panel_t *panel, bool invert);
static esp_err_t st7735s_panel_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y);
static esp_err_t st7735s_panel_swap_xy(esp_lcd_panel_t *panel, bool swap_axes);
static esp_err_t st7735s_panel_disp_on_off(esp_lcd_panel_t *panel, bool on);
static esp_err_t st7735s_panel_set_brightness(esp_lcd_panel_t *panel, int brightness);
static esp_err_t st7735s_panel_sleep(esp_lcd_panel_t *panel, bool sleep);

/** @brief Send a command with no parameters, with optional post-delay */
static inline esp_err_t cmd(esp_lcd_panel_io_handle_t io, uint8_t cmd) {
    return esp_lcd_panel_io_tx_param(io, cmd, NULL, 0);
}

/** @brief Send a command with a parameter byte */
static inline esp_err_t cmd1(esp_lcd_panel_io_handle_t io, uint8_t cmd, uint8_t p1) {
    return esp_lcd_panel_io_tx_param(io, cmd, (uint8_t[]){p1}, 1);
}

/** @brief Send a command with multiple parameter bytes */
static inline esp_err_t cmdn(esp_lcd_panel_io_handle_t io, uint8_t cmd, const uint8_t *params, size_t n) {
    return esp_lcd_panel_io_tx_param(io, cmd, params, n);
}

static const uint8_t gammap[] = {
    0x02, 0x1c, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2d,
    0x29, 0x25, 0x2b, 0x39, 0x00, 0x01, 0x03, 0x10
};
static const uint8_t gamman[] = {
    0x03, 0x1d, 0x07, 0x06, 0x2e, 0x2c, 0x29, 0x2d,
    0x2e, 0x2e, 0x37, 0x3f, 0x00, 0x00, 0x02, 0x10
};

static esp_err_t st7735s_panel_del(esp_lcd_panel_t *panel) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    if (s->reset_gpio_num >= 0) {
        gpio_reset_pin(s->reset_gpio_num);
    }
    free(s);
    return ESP_OK;
}

static esp_err_t st7735s_panel_reset(esp_lcd_panel_t *panel) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    if (s->reset_gpio_num < 0) return ESP_OK;

    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << s->reset_gpio_num,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(s->reset_gpio_num, !s->reset_level);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(s->reset_gpio_num, s->reset_level);
    vTaskDelay(pdMS_TO_TICKS(120));
    gpio_set_level(s->reset_gpio_num, !s->reset_level);
    vTaskDelay(pdMS_TO_TICKS(120));
    return ESP_OK;
}

static esp_err_t st7735s_panel_init(esp_lcd_panel_t *panel) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    esp_lcd_panel_io_handle_t io = s->io;

    ESP_RETURN_ON_ERROR(cmd(io, 0x01), TAG, "SWRESET failed");       // Soft reset
    vTaskDelay(pdMS_TO_TICKS(150));
    ESP_RETURN_ON_ERROR(cmd(io, 0x11), TAG, "SLPOUT failed");        // Sleep out
    vTaskDelay(pdMS_TO_TICKS(200));

    // Frame rate control
    cmdn(io, 0xB1, (uint8_t[]){0x01, 0x2C, 0x2D}, 3);
    cmdn(io, 0xB2, (uint8_t[]){0x01, 0x2C, 0x2D}, 3);
    cmdn(io, 0xB3, (uint8_t[]){0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D}, 6);
    cmd1(io, 0xB4, 0x07);                                            // Display inversion

    // Power control
    cmdn(io, 0xC0, (uint8_t[]){0xA2, 0x02, 0x84}, 3);               // PWCTR1
    cmd1(io, 0xC1, 0xC5);                                             // PWCTR2
    cmdn(io, 0xC2, (uint8_t[]){0x0A, 0x00}, 2);                      // PWCTR3
    cmdn(io, 0xC3, (uint8_t[]){0x8A, 0x2A}, 2);                      // PWCTR4
    cmdn(io, 0xC4, (uint8_t[]){0x8A, 0xEE}, 2);                      // PWCTR5
    cmd1(io, 0xC5, 0x0E);                                             // VMCTR1

    cmd1(io, 0x36, 0xC0);                                             // MADCTL: MX=1, MY=1, RGB
    cmd1(io, 0x3A, 0x05);                                             // COLMOD: 16bpp (RGB565)

    // Gamma correction
    cmdn(io, 0xE0, gammap, 16);
    cmdn(io, 0xE1, gamman, 16);

    ESP_RETURN_ON_ERROR(cmd(io, 0x13), TAG, "NORON failed");         // Normal mode on
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(cmd(io, 0x29), TAG, "DISPON failed");        // Display on
    vTaskDelay(pdMS_TO_TICKS(10));

    s->inited = true;
    return ESP_OK;
}

static esp_err_t st7735s_panel_draw_bitmap(esp_lcd_panel_t *panel, int x0, int y0, int x1, int y1, const void *color_data) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    esp_lcd_panel_io_handle_t io = s->io;

    // Set column address range
    uint8_t col_params[4] = { (x0 >> 8) & 0xFF, x0 & 0xFF, ((x1 - 1) >> 8) & 0xFF, (x1 - 1) & 0xFF };
    ESP_RETURN_ON_ERROR(cmdn(io, 0x2A, col_params, 4), TAG, "CASET failed");

    // Set row address range
    uint8_t row_params[4] = { (y0 >> 8) & 0xFF, y0 & 0xFF, ((y1 - 1) >> 8) & 0xFF, (y1 - 1) & 0xFF };
    ESP_RETURN_ON_ERROR(cmdn(io, 0x2B, row_params, 4), TAG, "RASET failed");

    // Send pixel data (RAMWR)
    size_t len = (x1 - x0) * (y1 - y0) * 2;
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_color(io, 0x2C, color_data, len), TAG, "RAMWR failed");
    return ESP_OK;
}

static esp_err_t st7735s_panel_invert_color(esp_lcd_panel_t *panel, bool invert) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    return cmd(s->io, invert ? 0x21 : 0x20);
}

static esp_err_t st7735s_panel_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    uint8_t madctl = 0xC0; // MX=1, MY=1, RGB
    if (mirror_x) madctl &= ~0x80;  // Clear MX
    if (mirror_y) madctl &= ~0x40;  // Clear MY
    return cmd1(s->io, 0x36, madctl);
}

static esp_err_t st7735s_panel_swap_xy(esp_lcd_panel_t *panel, bool swap_axes) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    uint8_t madctl = 0xC0;
    if (swap_axes) madctl |= 0x20;  // Set MV
    return cmd1(s->io, 0x36, madctl);
}

static esp_err_t st7735s_panel_disp_on_off(esp_lcd_panel_t *panel, bool on) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    return cmd(s->io, on ? 0x29 : 0x28);
}

static esp_err_t st7735s_panel_set_brightness(esp_lcd_panel_t *panel, int brightness) {
    // ST7735S has no internal brightness control; handled by external PWM backlight
    return ESP_OK;
}

static esp_err_t st7735s_panel_sleep(esp_lcd_panel_t *panel, bool sleep) {
    st7735s_panel_t *s = __containerof(panel, st7735s_panel_t, base);
    ESP_RETURN_ON_ERROR(cmd(s->io, sleep ? 0x10 : 0x11), TAG, "Sleep failed");
    vTaskDelay(pdMS_TO_TICKS(sleep ? 120 : 120));
    return ESP_OK;
}

esp_err_t esp_lcd_new_panel_st7735s(esp_lcd_panel_io_handle_t io,
                                     const esp_lcd_panel_dev_config_t *panel_dev_config,
                                     esp_lcd_panel_handle_t *ret_panel) {
    ESP_RETURN_ON_FALSE(io && panel_dev_config && ret_panel, ESP_ERR_INVALID_ARG, TAG, "Invalid args");

    st7735s_panel_t *s = calloc(1, sizeof(st7735s_panel_t));
    ESP_RETURN_ON_FALSE(s, ESP_ERR_NO_MEM, TAG, "No memory");

    s->io = io;
    s->inited = false;
    s->reset_gpio_num = panel_dev_config->reset_gpio_num;
    s->reset_level = panel_dev_config->flags.reset_active_high;

    s->base.del = st7735s_panel_del;
    s->base.reset = st7735s_panel_reset;
    s->base.init = st7735s_panel_init;
    s->base.draw_bitmap = st7735s_panel_draw_bitmap;
    s->base.invert_color = st7735s_panel_invert_color;
    s->base.mirror = st7735s_panel_mirror;
    s->base.swap_xy = st7735s_panel_swap_xy;
    s->base.disp_on_off = st7735s_panel_disp_on_off;
    s->base.disp_off = NULL;
    s->base.set_brightness = st7735s_panel_set_brightness;
    s->base.sleep = st7735s_panel_sleep;

    *ret_panel = &s->base;
    ESP_LOGD(TAG, "ST7735S panel created");
    return ESP_OK;
}
