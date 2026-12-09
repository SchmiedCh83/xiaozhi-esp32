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
#define DISPLAY_MIRROR_X         false
#define DISPLAY_MIRROR_Y         false

// Taster (BOOT = GPIO0, D2 = GPIO3)
#define BOOT_BUTTON_GPIO         GPIO_NUM_0
#define TOUCH_BUTTON_GPIO        GPIO_NUM_3

#endif // _BOARD_CONFIG_H_
