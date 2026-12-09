#pragma once

#include <LovyanGFX.hpp>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "touch-report.h"

namespace waveshare_amoled {

inline constexpr int touchTimeoutMs = 20;

inline bool readTouchReport(i2c_master_dev_handle_t device, TouchReport& report)
{
    constexpr std::uint8_t address[]{0xd0, 0x00};
    constexpr std::uint8_t ack[]{0xd0, 0x00, 0xab};
    return i2c_master_transmit_receive(device, address, sizeof(address), report.data(), report.size(),
                                       touchTimeoutMs) == ESP_OK &&
           i2c_master_transmit(device, ack, sizeof(ack), touchTimeoutMs) == ESP_OK;
}

inline bool initDisplay(lgfx::LGFX_Device& display, lgfx::Panel_CO5300& panel, lgfx::Bus_SPI& bus)
{
    auto spi = bus.config();
    spi.spi_host = SPI2_HOST;
    // Match the board's verified CO5300 configuration.
    spi.freq_write = 20000000;
    spi.pin_sclk = 38;
    spi.pin_io0 = 4;
    spi.pin_io1 = 5;
    spi.pin_io2 = 6;
    spi.pin_io3 = 7;
    bus.config(spi);

    auto lcd = panel.config();
    lcd.pin_cs = 12;
    lcd.pin_rst = -1;
    lcd.panel_width = screenSize;
    lcd.panel_height = screenSize;
    lcd.memory_width = screenSize + 12;
    lcd.memory_height = screenSize;
    lcd.offset_x = 6;
    lcd.readable = false;
    lcd.invert = false;
    panel.config(lcd);
    panel.setBus(&bus);
    display.setPanel(&panel);

    constexpr auto reset = GPIO_NUM_1;
    ESP_ERROR_CHECK(gpio_set_level(reset, 1));
    ESP_ERROR_CHECK(gpio_set_direction(reset, GPIO_MODE_OUTPUT));
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_ERROR_CHECK(gpio_set_level(reset, 0));
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_ERROR_CHECK(gpio_set_level(reset, 1));
    vTaskDelay(pdMS_TO_TICKS(200));
    if (!display.init_without_reset()) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(120));
    display.setBrightness(110);
    return true;
}

inline i2c_master_dev_handle_t initTouch()
{
    i2c_master_bus_config_t busConfig{};
    busConfig.i2c_port = I2C_NUM_0;
    busConfig.sda_io_num = GPIO_NUM_15;
    busConfig.scl_io_num = GPIO_NUM_14;
    busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
    busConfig.glitch_ignore_cnt = 7;
    busConfig.flags.enable_internal_pullup = true;
    i2c_master_bus_handle_t bus = nullptr;
    ESP_ERROR_CHECK(i2c_new_master_bus(&busConfig, &bus));

    constexpr auto reset = GPIO_NUM_2;
    ESP_ERROR_CHECK(gpio_set_level(reset, 0));
    ESP_ERROR_CHECK(gpio_set_direction(reset, GPIO_MODE_OUTPUT));
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_ERROR_CHECK(gpio_set_level(reset, 1));
    vTaskDelay(pdMS_TO_TICKS(50));

    i2c_device_config_t config{};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = 0x5a;
    config.scl_speed_hz = 100000;
    i2c_master_dev_handle_t touch = nullptr;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &config, &touch));
    const std::uint8_t normalMode[] = {0xd1, 0x09};
    ESP_ERROR_CHECK(i2c_master_transmit(touch, normalMode, sizeof(normalMode), touchTimeoutMs));
    return touch;
}

}
