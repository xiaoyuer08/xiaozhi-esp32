#pragma once

#include "esp_lcd_panel.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Create a new ST7735S panel driver (1.8" 128x160)
 *
 * @param io SPI panel IO handle
 * @param panel_dev_config Panel device configuration
 * @param ret_panel Returned panel handle
 * @return ESP_OK on success
 */
esp_err_t esp_lcd_new_panel_st7735s(esp_lcd_panel_io_handle_t io,
                                     const esp_lcd_panel_dev_config_t *panel_dev_config,
                                     esp_lcd_panel_handle_t *ret_panel);

#ifdef __cplusplus
}
#endif
