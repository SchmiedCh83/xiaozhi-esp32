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
#define DISPLAY_HEIGHT           64   // OledDisplay UI nutzt 128x64 (wird auf 128x128 SH1107 mittig dargestellt)
#define DISPLAY_MIRROR_X         false
#define DISPLAY_MIRROR_Y         false

// Taster (BOOT = GPIO0, D2 = GPIO3)
#define BOOT_BUTTON_GPIO         GPIO_NUM_0
#define TOUCH_BUTTON_GPIO        GPIO_NUM_3

// Integrierte Kamera (XIAO ESP32-S3 Sense: OV2640 / OV3660)
#define CAMERA_PIN_PWDN          -1
#define CAMERA_PIN_RESET         -1
#define CAMERA_PIN_XCLK          GPIO_NUM_10
#define CAMERA_PIN_SIOD          GPIO_NUM_40
#define CAMERA_PIN_SIOC          GPIO_NUM_39
#define CAMERA_PIN_D7            GPIO_NUM_48
#define CAMERA_PIN_D6            GPIO_NUM_11
#define CAMERA_PIN_D5            GPIO_NUM_12
#define CAMERA_PIN_D4            GPIO_NUM_14
#define CAMERA_PIN_D3            GPIO_NUM_16
#define CAMERA_PIN_D2            GPIO_NUM_18
#define CAMERA_PIN_D1            GPIO_NUM_17
#define CAMERA_PIN_D0            GPIO_NUM_15
#define CAMERA_PIN_VSYNC         GPIO_NUM_38
#define CAMERA_PIN_HREF          GPIO_NUM_47
#define CAMERA_PIN_PCLK          GPIO_NUM_13

// Blickverfolgung per Kamera (1 = spiegeln/invertieren, 0 = normal)
#define CAMERA_TRACK_INVERT_X    0
#define CAMERA_TRACK_INVERT_Y    0

#endif // _BOARD_CONFIG_H_
