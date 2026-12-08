# Target board

| Item | Value |
| --- | --- |
| Model | Waveshare ESP32-S3-Touch-AMOLED-1.75C |
| ESP-IDF target | `esp32s3` |
| Memory | 32 MB flash, 8 MB PSRAM |
| Display | 1.75-inch 466 × 466 AMOLED, CO5300 over QSPI |
| Touch | CST9217 over I²C |

[Waveshare board specifications and examples](https://github.com/waveshareteam/ESP32-S3-Touch-AMOLED-1.75C)

## Board support

Waveshare provides the managed ESP-IDF component [`waveshare/esp32_s3_touch_amoled_1_75c`](https://components.espressif.com/components/waveshare/esp32_s3_touch_amoled_1_75c). Games using it declare it in `main/idf_component.yml`. Verify that touch coordinates follow the display orientation on the board, especially near the screen edges.

Each game documents the installation methods it supports. For an EspHub OTA build, use the device's existing partition layout and verify that the application image fits its OTA slot.
