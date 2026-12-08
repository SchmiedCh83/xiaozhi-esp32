// =====================================================================
// XIAOZHI CONSOLE (https://xiaozhi.me) + FLASH DOWNLOAD TOOL PAKET
// Board: Seeed Studio XIAO ESP32-S3 Sense (8MB Flash, Octal PSRAM)
// =====================================================================
// WICHTIG VORAB:
// Eine fertige ".bin"-Datei fuer das Flash Download Tool muss mit Espressifs
// ESP-IDF Compiler (idf.py) gebaut werden. Diese Web-App kann keine .bin
// direkt kompilieren – aber mit diesen fertigen Board-Dateien kompiliert
// GitHub (kostenlos!) in ~5 Min automatisch deine "merged-binary.bin"!
//
// HARDWARE-BELEGUNG (exakt fuer dein XIAO ESP32-S3 Sense):
//  - Onboard PDM-Mikrofon: CLK = GPIO 42, DIN = GPIO 41
//  - Verstaerker MAX98357A: BCLK = GPIO 7 (D8), LRC = GPIO 4 (D3), DIN = GPIO 2 (D1)
//  - OLED Display (I2C):    SDA = GPIO 5 (D4), SCL = GPIO 6 (D5), Adresse 0x3C
//  - Taster (Wake/Stop):    GPIO 0 (BOOT) oder GPIO 3 (D2) gegen GND
//
// =====================================================================
// SCHRITT 1: Offizielles Repo forken & Board-Ordner anlegen
// =====================================================================
// 1. Forke https://github.com/78/xiaozhi-esp32 auf deinen GitHub-Account.
// 2. Erstelle den Ordner:  main/boards/xiao-esp32s3-sense/
// 3. Lege dort die folgenden Dateien ab:
//
// ---------------------------------------------------------------------
// DATEI A: main/boards/xiao-esp32s3-sense/config.h
// ---------------------------------------------------------------------
#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

// Onboard PDM-Mikrofon (XIAO ESP32-S3 Sense)
#define AUDIO_I2S_MIC_GPIO_SCK   GPIO_NUM_42
#define AUDIO_I2S_MIC_GPIO_DIN   GPIO_NUM_41

// Externer MAX98357A I2S-Verstaerker (D8, D3, D1)
#define AUDIO_I2S_SPK_GPIO_BCLK  GPIO_NUM_7
#define AUDIO_I2S_SPK_GPIO_LRCK  GPIO_NUM_4
#define AUDIO_I2S_SPK_GPIO_DOUT  GPIO_NUM_2

// OLED I2C (D4 = SDA, D5 = SCL)
#define DISPLAY_SDA_PIN          GPIO_NUM_5
#define DISPLAY_SCL_PIN          GPIO_NUM_6
#define DISPLAY_WIDTH            128
#define DISPLAY_HEIGHT           64   // Bei 1.5" SH1107 128x128: 128 setzen + esp_lcd_sh1107 nutzen
#define DISPLAY_MIRROR_X         true
#define DISPLAY_MIRROR_Y         true

// Taster (BOOT = GPIO0, D2 = GPIO3)
#define BOOT_BUTTON_GPIO         GPIO_NUM_0
#define TOUCH_BUTTON_GPIO        GPIO_NUM_3

#endif // _BOARD_CONFIG_H_

// ---------------------------------------------------------------------
// DATEI B: main/boards/xiao-esp32s3-sense/xiao_s3_sense_board.cc
// ---------------------------------------------------------------------
#include "wifi_board.h"
#include "audio/codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "application.h"
#include "button.h"
#include "config.h"

#include <esp_log.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
// Fuer 1.5" SH1107 (128x128): idf.py add-dependency "espressif/esp_lcd_sh1107^1.2.0"
// #include <esp_lcd_sh1107.h>

#define TAG "XiaoS3SenseBoard"

class XiaoS3SenseBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    Button boot_button_;
    Button touch_button_;

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags = { .enable_internal_pullup = true },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeOledDisplay() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .flags = { .dc_low_on_data = 0, .disable_control_phase = 0 },
            .scl_speed_hz = 400 * 1000,
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));

        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting && !WifiStation::GetInstance().IsConnected()) {
                ResetWifiConfiguration();
            }
            app.ToggleChatState();
        });
        touch_button_.OnClick([this]() {
            Application::GetInstance().ToggleChatState();
        });
    }

public:
    XiaoS3SenseBoard() : boot_button_(BOOT_BUTTON_GPIO), touch_button_(TOUCH_BUTTON_GPIO) {
        InitializeDisplayI2c();
        InitializeOledDisplay();
        InitializeButtons();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplexPdm audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_DIN
        );
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
};

DECLARE_BOARD(XiaoS3SenseBoard);

// ---------------------------------------------------------------------
// DATEI C: main/boards/xiao-esp32s3-sense/config.json
// ---------------------------------------------------------------------
/*
{
  "type": "xiao-esp32s3-sense",
  "target": "esp32s3",
  "builds": [
    {
      "name": "xiao-esp32s3-sense",
      "sdkconfig_append": [
        "CONFIG_IDF_TARGET_ESP32S3=y",
        "CONFIG_SPIRAM=y",
        "CONFIG_SPIRAM_MODE_OCT=y",
        "CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y",
        "CONFIG_PARTITION_TABLE_CUSTOM_FILENAME=\"partitions/v2/8m.csv\""
      ]
    }
  ]
}
*/

// ---------------------------------------------------------------------
// DATEI D: Registrierung in main/Kconfig.projbuild & main/CMakeLists.txt
// ---------------------------------------------------------------------
// In main/Kconfig.projbuild unter "choice BOARD_TYPE" ergaenzen:
//   config BOARD_TYPE_XIAO_ESP32S3_SENSE
//       bool "Seeed XIAO ESP32-S3 Sense"
//       depends on IDF_TARGET_ESP32S3
//
// In main/CMakeLists.txt ergaenzen:
//   elseif(CONFIG_BOARD_TYPE_XIAO_ESP32S3_SENSE)
//       set(BOARD_TYPE "xiao-esp32s3-sense")
//       set(BUILTIN_TEXT_FONT font_puhui_basic_14_1)
//       set(BUILTIN_ICON_FONT font_awesome_14_1)
//
// =====================================================================
// SCHRITT 2: .bin automatisch auf GitHub bauen (.github/workflows/build-xiao.yml)
// =====================================================================
// Lege in deinem Fork die Datei ".github/workflows/build-xiao.yml" an:
/*
name: Build XIAO S3 Sense
on:
  workflow_dispatch:
jobs:
  build:
    runs-on: ubuntu-latest
    container: espressif/idf:v5.4
    steps:
      - uses: actions/checkout@v4
      - name: Build Firmware
        run: python3 scripts/release.py xiao-esp32s3-sense
      - uses: actions/upload-artifact@v4
        with:
          name: xiao-esp32s3-sense-bin
          path: releases/*.zip
*/
// Danach auf GitHub unter "Actions" -> "Build XIAO S3 Sense" -> "Run workflow" klicken.
// Nach ~5 Min das ZIP bei Artifacts herunterladen -> darin liegt "merged-binary.bin"!
//
// =====================================================================
// SCHRITT 3: Flashen mit Espressif Flash Download Tool (Windows)
// =====================================================================
// 1. XIAO ESP32-S3 Sense in Download-Modus setzen:
//    BOOT-Taste gedrueckt halten -> RST kurz druecken -> BOOT loslassen.
// 2. Flash Download Tool starten:
//    - ChipType: ESP32-S3 | WorkMode: Develop | LoadMode: UART
//    - Datei:    merged-binary.bin   | Adresse: 0x0   | Haken [x] setzen!
//    - Flash:    80MHz | SPI Mode: DIO | COM-Port waehlen | Baud: 921600
// 3. Klicke auf "START" bis "FINISH" erscheint, dann RST druecken.
//
// =====================================================================
// SCHRITT 4: Mit Xiaozhi Console (https://xiaozhi.me) verbinden
// =====================================================================
// 1. Am Handy/PC mit WLAN-Hotspot "Xiaozhi-XXXXXX" verbinden.
// 2. Im Browser http://192.168.4.1 oeffnen & dein WLAN-Passwort speichern.
// 3. Bot startet neu & zeigt/spricht einen 6-stelligen Aktivierungscode.
// 4. Auf https://xiaozhi.me einloggen -> Geraet hinzufuegen -> Code eingeben!
