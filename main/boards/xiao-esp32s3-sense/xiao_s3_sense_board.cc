#include "wifi_board.h"
#include <ssid_manager.h>
#include "audio/codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "esp32_camera.h"
#include "application.h"
#include "button.h"
#include "config.h"

#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <esp_camera.h>
#include <esp_wifi.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <driver/i2c_master.h>
#if __has_include(<driver/usb_serial_jtag.h>)
#include <driver/usb_serial_jtag.h>
#define HAS_USB_SERIAL_JTAG_CHECK 1
#else
#define HAS_USB_SERIAL_JTAG_CHECK 0
#endif
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_interface.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>

#define TAG "XiaoS3SenseBoard"

struct Sh1107Panel {
    esp_lcd_panel_t base;
    esp_lcd_panel_io_handle_t io;
    SemaphoreHandle_t io_mutex;
    SemaphoreHandle_t camera_lock = nullptr;
    int x_gap;
    int y_gap;
    uint8_t mirror_x_cmd;
    uint8_t mirror_y_cmd;
    uint8_t top_left_byte = 0;
    std::atomic<bool> face_mode{true};
    std::atomic<int> track_gx_milli{0};
    std::atomic<int> track_gy_milli{0};
    std::atomic<bool> track_active{false};
    std::atomic<int64_t> last_audio_output_ms{0};
    std::atomic<int> wifi_bars{0};
    std::atomic<int> battery_bars{4};
    std::atomic<bool> battery_charging{false};
    std::atomic<bool> touch_held{false};
    std::atomic<int64_t> pet_until_ms{0};
    std::atomic<void*> audio_codec{nullptr};
};

static esp_err_t sh1107_tx_cmd(esp_lcd_panel_io_handle_t io, uint8_t cmd) {
    return esp_lcd_panel_io_tx_param(io, cmd, nullptr, 0);
}

static esp_err_t sh1107_tx_cmd2(esp_lcd_panel_io_handle_t io, uint8_t cmd, uint8_t arg) {
    return esp_lcd_panel_io_tx_param(io, cmd, &arg, 1);
}

static esp_err_t sh1107_clear_all(Sh1107Panel* p) {
    uint8_t zeros[128] = {};
    for (uint8_t page = 0; page < 16; page++) {
        uint8_t col_cmds[2] = {0x00, 0x10};
        esp_err_t err = esp_lcd_panel_io_tx_param(p->io, 0xB0 | page, col_cmds, 2);
        if (err != ESP_OK) return err;
        err = esp_lcd_panel_io_tx_color(p->io, -1, zeros, sizeof(zeros));
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

static esp_err_t sh1107_reset(esp_lcd_panel_t* panel) {
    return ESP_OK;
}

static esp_err_t sh1107_del(esp_lcd_panel_t* panel) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    if (p->io_mutex) {
        vSemaphoreDelete(p->io_mutex);
    }
    delete p;
    return ESP_OK;
}

static esp_err_t sh1107_init(esp_lcd_panel_t* panel) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    esp_lcd_panel_io_handle_t io = p->io;

    sh1107_tx_cmd(io, 0xAE);        // Display OFF
    sh1107_tx_cmd2(io, 0xDC, 0x00); // Display Start Line = 0
    sh1107_tx_cmd2(io, 0x81, 0x7F); // Contrast
    sh1107_tx_cmd(io, 0x20);        // Page Addressing Mode (SH1107!)
    sh1107_tx_cmd(io, p->mirror_x_cmd);
    sh1107_tx_cmd(io, p->mirror_y_cmd);
    sh1107_tx_cmd2(io, 0xA8, 0x7F); // Multiplex Ratio = 128 (128x128)
    sh1107_tx_cmd2(io, 0xD3, 0x00); // Display Offset = 0
    sh1107_tx_cmd2(io, 0xD5, 0x51); // Clock Divide
    sh1107_tx_cmd2(io, 0xD9, 0x22); // Pre-charge
    sh1107_tx_cmd2(io, 0xDB, 0x35); // VCOMH
    sh1107_tx_cmd2(io, 0xAD, 0x8A); // DC-DC Enable
    sh1107_tx_cmd(io, 0xA4);        // Resume to RAM
    sh1107_tx_cmd(io, 0xA6);        // Normal Display

    return sh1107_clear_all(p);
}

static esp_err_t sh1107_draw_bitmap(esp_lcd_panel_t* panel, int x_start, int y_start, int x_end, int y_end, const void* color_data) {
    if (x_end <= x_start || y_end <= y_start) return ESP_OK;
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);

    if (p->io_mutex) xSemaphoreTake(p->io_mutex, portMAX_DELAY);

    if (p->face_mode.load()) {
        // WICHTIG: esp_lvgl_port wartet auf on_color_trans_done (ausgeloest durch tx_color).
        // Ohne diesen 1-Byte-Transfer blockiert lvgl_port_task dauerhaft mit gehaltenem Lock!
        uint8_t col_cmds[2] = {0x00, 0x10};
        esp_err_t err = esp_lcd_panel_io_tx_param(p->io, 0xB0, col_cmds, 2);
        if (err == ESP_OK) {
            err = esp_lcd_panel_io_tx_color(p->io, -1, &p->top_left_byte, 1);
        }
        if (p->io_mutex) xSemaphoreGive(p->io_mutex);
        return err;
    }

    int col = x_start + p->x_gap;
    int row_len = x_end - x_start;
    uint8_t page_start = static_cast<uint8_t>(y_start / 8);
    uint8_t page_end = static_cast<uint8_t>((y_end - 1) / 8);
    const uint8_t* ptr = static_cast<const uint8_t*>(color_data);

    esp_err_t err = ESP_OK;
    for (uint8_t page = page_start; page <= page_end; page++) {
        uint8_t hw_page = static_cast<uint8_t>((page + 4) & 0x0F);
        uint8_t col_cmds[2] = {
            static_cast<uint8_t>(0x00 | (col & 0x0F)),
            static_cast<uint8_t>(0x10 | ((col >> 4) & 0x0F)),
        };
        err = esp_lcd_panel_io_tx_param(p->io, 0xB0 | hw_page, col_cmds, 2);
        if (err != ESP_OK) break;
        err = esp_lcd_panel_io_tx_color(p->io, -1, ptr, row_len);
        if (err != ESP_OK) break;
        ptr += row_len;
    }

    if (p->io_mutex) xSemaphoreGive(p->io_mutex);
    return err;
}

static esp_err_t sh1107_mirror(esp_lcd_panel_t* panel, bool mirror_x, bool mirror_y) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    if (p->io_mutex) xSemaphoreTake(p->io_mutex, portMAX_DELAY);
    p->mirror_x_cmd = mirror_x ? 0xA1 : 0xA0;
    p->mirror_y_cmd = mirror_y ? 0xC8 : 0xC0;
    sh1107_tx_cmd(p->io, p->mirror_x_cmd);
    esp_err_t err = sh1107_tx_cmd(p->io, p->mirror_y_cmd);
    if (p->io_mutex) xSemaphoreGive(p->io_mutex);
    return err;
}

static esp_err_t sh1107_swap_xy(esp_lcd_panel_t* panel, bool swap_axes) {
    return ESP_OK;
}

static esp_err_t sh1107_set_gap(esp_lcd_panel_t* panel, int x_gap, int y_gap) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    p->x_gap = x_gap;
    p->y_gap = y_gap;
    return ESP_OK;
}

static esp_err_t sh1107_invert_color(esp_lcd_panel_t* panel, bool invert) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    if (p->io_mutex) xSemaphoreTake(p->io_mutex, portMAX_DELAY);
    esp_err_t err = sh1107_tx_cmd(p->io, invert ? 0xA7 : 0xA6);
    if (p->io_mutex) xSemaphoreGive(p->io_mutex);
    return err;
}

static esp_err_t sh1107_disp_on_off(esp_lcd_panel_t* panel, bool on_off) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    if (p->io_mutex) xSemaphoreTake(p->io_mutex, portMAX_DELAY);
    esp_err_t err = sh1107_tx_cmd(p->io, on_off ? 0xAF : 0xAE);
    if (p->io_mutex) xSemaphoreGive(p->io_mutex);
    return err;
}

static esp_err_t esp_lcd_new_panel_sh1107_128x128(esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t* ret_panel) {
    auto* p = new Sh1107Panel();
    p->io = io;
    p->io_mutex = xSemaphoreCreateMutex();
    p->mirror_x_cmd = 0xA0;
    p->mirror_y_cmd = 0xC0;
    p->face_mode.store(true);
    p->base.reset = sh1107_reset;
    p->base.init = sh1107_init;
    p->base.del = sh1107_del;
    p->base.draw_bitmap = sh1107_draw_bitmap;
    p->base.mirror = sh1107_mirror;
    p->base.swap_xy = sh1107_swap_xy;
    p->base.set_gap = sh1107_set_gap;
    p->base.invert_color = sh1107_invert_color;
    p->base.disp_on_off = sh1107_disp_on_off;
    *ret_panel = &p->base;
    return ESP_OK;
}

// ================= 128x128 BOT-GESICHT RENDERER =================
enum class FaceMood { Idle, Listen, Think, Speak, Error };
enum class FunnyFace { None = 0, WinkTongue = 1, CrossEyed = 2, HappyLaugh = 3, GoofySurprise = 4, MiniPong = 5, PettingHappy = 6 };

static inline void fbSetPixel(uint8_t* fb, int x, int y, bool on) {
    if (x < 0 || x >= 128 || y < 0 || y >= 128) return;
    uint8_t mask = static_cast<uint8_t>(1U << (y & 7));
    uint8_t& cell = fb[(y >> 3) * 128 + x];
    if (on) cell |= mask;
    else cell &= static_cast<uint8_t>(~mask);
}

static void fbFillCircle(uint8_t* fb, int cx, int cy, int r, bool on) {
    int r2 = r * r;
    for (int dy = -r; dy <= r; dy++) {
        for (int dx = -r; dx <= r; dx++) {
            if (dx * dx + dy * dy <= r2) {
                fbSetPixel(fb, cx + dx, cy + dy, on);
            }
        }
    }
}

static void fbFillRoundRect(uint8_t* fb, int x, int y, int w, int h, int r, bool on) {
    r = std::min(r, std::min(w / 2, h / 2));
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            bool inside = true;
            if (i < r && j < r) {
                int dx = r - 1 - i, dy = r - 1 - j;
                inside = (dx * dx + dy * dy <= r * r);
            } else if (i >= w - r && j < r) {
                int dx = i - (w - r), dy = r - 1 - j;
                inside = (dx * dx + dy * dy <= r * r);
            } else if (i < r && j >= h - r) {
                int dx = r - 1 - i, dy = j - (h - r);
                inside = (dx * dx + dy * dy <= r * r);
            } else if (i >= w - r && j >= h - r) {
                int dx = i - (w - r), dy = j - (h - r);
                inside = (dx * dx + dy * dy <= r * r);
            }
            if (inside) fbSetPixel(fb, x + i, y + j, on);
        }
    }
}

static void fbDrawThickLine(uint8_t* fb, int x0, int y0, int x1, int y1, int r, bool on) {
    int steps = std::max(1, std::max(std::abs(x1 - x0), std::abs(y1 - y0)));
    for (int i = 0; i <= steps; i++) {
        float t = static_cast<float>(i) / static_cast<float>(steps);
        int x = static_cast<int>(std::lroundf(x0 + (x1 - x0) * t));
        int y = static_cast<int>(std::lroundf(y0 + (y1 - y0) * t));
        fbFillCircle(fb, x, y, r, on);
    }
}

static void fbDrawQuadCurve(uint8_t* fb, int x0, int y0, int cx, int cy, int x1, int y1, int r, bool on) {
    const int steps = 24;
    for (int i = 0; i <= steps; i++) {
        float t = static_cast<float>(i) / static_cast<float>(steps);
        float u = 1.0f - t;
        int x = static_cast<int>(std::lroundf(u * u * x0 + 2.0f * u * t * cx + t * t * x1));
        int y = static_cast<int>(std::lroundf(u * u * y0 + 2.0f * u * t * cy + t * t * y1));
        fbFillCircle(fb, x, y, r, on);
    }
}

static void fbDrawBattery(uint8_t* fb, int level, bool charging, int64_t now_ms) {
    // Batterie-Gehaeuse oben rechts (x=102..123, y=4..13)
    for (int x = 102; x <= 121; x++) {
        fbSetPixel(fb, x, 4, true);
        fbSetPixel(fb, x, 13, true);
    }
    for (int y = 5; y <= 12; y++) {
        fbSetPixel(fb, 102, y, true);
        fbSetPixel(fb, 121, y, true);
    }
    for (int y = 7; y <= 10; y++) {
        fbSetPixel(fb, 122, y, true);
        fbSetPixel(fb, 123, y, true);
    }

    if (charging) {
        // Kleines Blitz-Symbol links neben dem Akku (x=95..99, y=4..13)
        static constexpr uint8_t bolt[10] = {
            0b00110, // y=4
            0b01100, // y=5
            0b11000, // y=6
            0b11100, // y=7
            0b11111, // y=8
            0b00111, // y=9
            0b00110, // y=10
            0b01100, // y=11
            0b11000, // y=12
            0b10000, // y=13
        };
        for (int ry = 0; ry < 10; ry++) {
            for (int rx = 0; rx < 5; rx++) {
                if ((bolt[ry] >> (4 - rx)) & 1U) {
                    fbSetPixel(fb, 95 + rx, 4 + ry, true);
                }
            }
        }
    }

    int clamped = std::clamp(level, 0, 4);
    int active_level = clamped;
    if (charging) {
        if (clamped >= 4) {
            active_level = 4; // Voll geladen am Kabel: alle 4 Balken + Blitz
        } else {
            // Lade-Animation: Balken laufen vom aktuellen Stand bis 4 hoch
            int base = clamped;
            int span = 5 - base;
            active_level = base + static_cast<int>((now_ms / 450LL) % span);
        }
    } else if (clamped <= 0) {
        // Kritisch leer: Rahmen bleibt sichtbar, 1. Balken blinkt langsam als Warnung
        active_level = (((now_ms / 500LL) % 2LL) == 0) ? 1 : 0;
    }

    for (int b = 0; b < 4; b++) {
        if (b < active_level) {
            int bx = 104 + b * 4;
            for (int by = 6; by <= 11; by++) {
                for (int subx = 0; subx < 3; subx++) {
                    fbSetPixel(fb, bx + subx, by, true);
                }
            }
        }
    }
}

static void ReadBatteryStatusOnGpio1(int& out_bars, bool& out_charging) {
    static adc_oneshot_unit_handle_t adc_handle = nullptr;
    static adc_cali_handle_t cali_handle = nullptr;
    static bool cali_ok = false;
    static bool initialized = false;
    static float smooth_mv = -1.0f;
    static int sample_calls = 0;
    static int ref_min_mv = 9999;
    static int ref_max_mv = 0;
    static int last_bars = 4;
    static bool last_charging = false;

    if (!initialized) {
        initialized = true;
        adc_oneshot_unit_init_cfg_t init_cfg = {};
        init_cfg.unit_id = ADC_UNIT_1;
        if (adc_oneshot_new_unit(&init_cfg, &adc_handle) == ESP_OK && adc_handle != nullptr) {
            adc_oneshot_chan_cfg_t chan_cfg = {};
            chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
            chan_cfg.atten = ADC_ATTEN_DB_12;
            adc_oneshot_config_channel(adc_handle, ADC_CHANNEL_0, &chan_cfg); // GPIO 1 = D0 = ADC1_CH0

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
            adc_cali_curve_fitting_config_t cali_cfg = {};
            cali_cfg.unit_id = ADC_UNIT_1;
            cali_cfg.chan = ADC_CHANNEL_0;
            cali_cfg.atten = ADC_ATTEN_DB_12;
            cali_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
            if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle) == ESP_OK) {
                cali_ok = true;
            }
#endif
        }
    }

    bool usb_host_connected = false;
#if HAS_USB_SERIAL_JTAG_CHECK
    usb_host_connected = usb_serial_jtag_is_connected();
#endif

    if (!adc_handle) {
        out_bars = last_bars;
        out_charging = last_charging || usb_host_connected;
        return;
    }

    int sum_mv = 0;
    int valid_samples = 0;
    for (int i = 0; i < 16; i++) {
        int raw = 0;
        if (adc_oneshot_read(adc_handle, ADC_CHANNEL_0, &raw) == ESP_OK) {
            int pin_mv = 0;
            if (cali_ok && adc_cali_raw_to_voltage(cali_handle, raw, &pin_mv) == ESP_OK) {
                sum_mv += pin_mv;
            } else {
                sum_mv += (raw * 3100) / 4095;
            }
            valid_samples++;
        }
    }

    if (valid_samples == 0) {
        out_bars = last_bars;
        out_charging = last_charging || usb_host_connected;
        return;
    }

    // 1:1 Spannungsteiler (2x 100 kOhm zwischen BAT+, GPIO 1 / D0 und GND) -> Pin-Spannung x 2
    int bat_mv = (sum_mv / valid_samples) * 2;
    if (smooth_mv < 0.0f) {
        smooth_mv = static_cast<float>(bat_mv);
    } else {
        smooth_mv = smooth_mv * 0.70f + static_cast<float>(bat_mv) * 0.30f;
    }

    int mv = static_cast<int>(std::lroundf(smooth_mv));
    if (mv < 1500) {
        // Kein Spannungsteiler / 0 V am Messpin
        last_bars = 0;
        last_charging = false;
        out_bars = last_bars;
        out_charging = last_charging;
        return;
    }

    sample_calls++;
    if (sample_calls <= 3) {
        // Erste Start-Spitzen (WLAN/Kamera) abwarten, bevor Min/Max getrackt wird
        ref_min_mv = mv;
        ref_max_mv = mv;
    } else {
        if (mv < ref_min_mv) ref_min_mv = mv;
        if (mv > ref_max_mv) ref_max_mv = mv;
    }

    static bool prev_usb_host = false;
    if (prev_usb_host && !usb_host_connected) {
        last_charging = false;
        ref_min_mv = mv;
        ref_max_mv = mv;
    }
    prev_usb_host = usb_host_connected;

    // Ladeerkennung: aktives USB-Kabel (PC/Hub), hohe Ladespannung (>= 4,135 V) oder Anstieg (+20 mV)
    if (usb_host_connected || mv >= 4135 || (sample_calls > 3 && (mv - ref_min_mv >= 20))) {
        last_charging = true;
    } else if (mv < 4100 && (ref_max_mv - mv >= 25)) {
        last_charging = false;
        ref_min_mv = mv;
        ref_max_mv = mv;
    }

    if (mv >= 4050) last_bars = 4;
    else if (mv >= 3850) last_bars = 3;
    else if (mv >= 3650) last_bars = 2;
    else if (mv >= 3450) last_bars = 1;
    else last_bars = 0;

    out_bars = last_bars;
    out_charging = last_charging;
}

static void fbDrawWifi(uint8_t* fb, int wifi_bars, [[maybe_unused]] int64_t now_ms) {
    auto drawArc1 = [&]() {
        for (int x = 10; x <= 14; x++) fbSetPixel(fb, x, 8, true);
        fbSetPixel(fb, 9, 9, true);
        fbSetPixel(fb, 15, 9, true);
    };
    auto drawArc2 = [&]() {
        for (int x = 10; x <= 14; x++) fbSetPixel(fb, x, 6, true);
        fbSetPixel(fb, 8, 7, true);
        fbSetPixel(fb, 9, 7, true);
        fbSetPixel(fb, 15, 7, true);
        fbSetPixel(fb, 16, 7, true);
        fbSetPixel(fb, 7, 8, true);
        fbSetPixel(fb, 17, 8, true);
    };
    auto drawArc3 = [&]() {
        for (int x = 9; x <= 15; x++) fbSetPixel(fb, x, 4, true);
        fbSetPixel(fb, 7, 5, true);
        fbSetPixel(fb, 8, 5, true);
        fbSetPixel(fb, 16, 5, true);
        fbSetPixel(fb, 17, 5, true);
        fbSetPixel(fb, 5, 6, true);
        fbSetPixel(fb, 6, 6, true);
        fbSetPixel(fb, 18, 6, true);
        fbSetPixel(fb, 19, 6, true);
        fbSetPixel(fb, 4, 7, true);
        fbSetPixel(fb, 20, 7, true);
    };

    if (wifi_bars <= 0) {
        fbFillCircle(fb, 12, 12, 1, true);
        drawArc1();
        drawArc2();
        drawArc3();
        fbDrawThickLine(fb, 5, 4, 19, 13, 1, false);
        fbDrawThickLine(fb, 5, 4, 19, 13, 0, true);
        return;
    }

    fbFillCircle(fb, 12, 12, 1, true);
    if (wifi_bars >= 2) drawArc1();
    if (wifi_bars >= 3) drawArc2();
    if (wifi_bars >= 4) drawArc3();
}

static void renderBotFaceFrame(uint8_t* fb, FaceMood mood, FunnyFace funny, float gx, float gy, bool blinking, int64_t now_ms, int wifi_bars, int battery_bars, bool battery_charging) {
    std::memset(fb, 0, 128 * 16);
    int vShift = 16; // Gesicht 16 Pixel nach unten verschoben

    auto drawEyeCustom = [&](int cx, int cy, bool halfOpen, int eyePx, int eyePy) {
        if (blinking) {
            fbFillRoundRect(fb, cx - 17, cy - 2, 34, 4, 2, true);
            return;
        }
        int w = 34;
        int h = (mood == FaceMood::Error) ? 14 : 32;
        fbFillRoundRect(fb, cx - w / 2, cy - h / 2, w, h, (mood == FaceMood::Error) ? 5 : 10, true);

        int clampedPy = halfOpen ? std::clamp(eyePy, -2, 2) : eyePy;
        fbFillCircle(fb, cx + eyePx, cy + clampedPy, 6, false);
        fbFillCircle(fb, cx + eyePx - 2, cy + clampedPy - 2, 2, true);
    };

    // Lustige Standby-Grimassen & Mini-Games (nur im Idle-Modus)
    if (mood == FaceMood::Idle && funny != FunnyFace::None) {
        if (funny == FunnyFace::WinkTongue) {
            fbDrawQuadCurve(fb, 20, 21 + vShift, 38, 13 + vShift, 54, 21 + vShift, 1, true);
            fbDrawQuadCurve(fb, 75, 25 + vShift, 90, 22 + vShift, 106, 27 + vShift, 1, true);
            drawEyeCustom(38, 50 + vShift, false, -2, -1);
            fbDrawThickLine(fb, 76, 40 + vShift, 102, 50 + vShift, 2, true);
            fbDrawThickLine(fb, 102, 50 + vShift, 76, 60 + vShift, 2, true);
            fbDrawQuadCurve(fb, 42, 85 + vShift, 64, 100 + vShift, 86, 85 + vShift, 2, true);
            fbFillRoundRect(fb, 66, 92 + vShift, 16, 17, 7, true);
            fbDrawThickLine(fb, 74, 94 + vShift, 74, 104 + vShift, 0, false);
        } else if (funny == FunnyFace::CrossEyed) {
            fbDrawQuadCurve(fb, 20, 18 + vShift, 38, 12 + vShift, 54, 20 + vShift, 1, true);
            fbDrawThickLine(fb, 74, 29 + vShift, 106, 23 + vShift, 1, true);
            drawEyeCustom(38, 50 + vShift, false, 9, -3);
            drawEyeCustom(90, 50 + vShift, false, -9, 3);
            fbDrawQuadCurve(fb, 42, 92 + vShift, 53, 83 + vShift, 64, 92 + vShift, 1, true);
            fbDrawQuadCurve(fb, 64, 92 + vShift, 75, 101 + vShift, 86, 92 + vShift, 1, true);
        } else if (funny == FunnyFace::HappyLaugh) {
            fbDrawQuadCurve(fb, 20, 22 + vShift, 38, 14 + vShift, 54, 22 + vShift, 1, true);
            fbDrawQuadCurve(fb, 74, 22 + vShift, 90, 14 + vShift, 108, 22 + vShift, 1, true);
            fbDrawQuadCurve(fb, 22, 56 + vShift, 38, 34 + vShift, 54, 56 + vShift, 2, true);
            fbDrawQuadCurve(fb, 74, 56 + vShift, 90, 34 + vShift, 106, 56 + vShift, 2, true);
            fbFillRoundRect(fb, 42, 83 + vShift, 44, 23, 10, true);
            fbFillRoundRect(fb, 40, 78 + vShift, 48, 10, 0, false);
            fbDrawThickLine(fb, 43, 88 + vShift, 85, 88 + vShift, 1, true);
        } else if (funny == FunnyFace::GoofySurprise) {
            // GoofySurprise: Ein riesiges Auge, ein kleines Auge, Pfeif-Schnute
            fbDrawQuadCurve(fb, 20, 15 + vShift, 38, 8 + vShift, 54, 16 + vShift, 1, true);
            fbDrawThickLine(fb, 75, 29 + vShift, 106, 27 + vShift, 1, true);
            fbFillRoundRect(fb, 38 - 18, 50 + vShift - 18, 36, 36, 11, true);
            fbFillCircle(fb, 40, 48 + vShift, 7, false);
            fbFillCircle(fb, 38, 46 + vShift, 2, true);
            fbFillRoundRect(fb, 90 - 11, 52 + vShift - 8, 22, 16, 6, true);
            fbFillCircle(fb, 89, 52 + vShift, 4, false);
            fbFillCircle(fb, 88, 51 + vShift, 1, true);
            fbFillRoundRect(fb, 66, 86 + vShift, 16, 16, 8, true);
            fbFillRoundRect(fb, 70, 90 + vShift, 8, 8, 4, false);
        } else if (funny == FunnyFace::PettingHappy) {
            // Streichel-Reaktion: Glueckliche ^ ^ Augen, W-Laecheln & Baeckchen
            fbDrawQuadCurve(fb, 21, 55 + vShift, 38, 33 + vShift, 55, 55 + vShift, 2, true);
            fbDrawQuadCurve(fb, 73, 55 + vShift, 90, 33 + vShift, 107, 55 + vShift, 2, true);

            // Kleine Wangen-Baeckchen
            fbDrawThickLine(fb, 16, 67 + vShift, 24, 67 + vShift, 1, true);
            fbDrawThickLine(fb, 104, 67 + vShift, 112, 67 + vShift, 1, true);

            // Susses :3-Laecheln
            fbDrawQuadCurve(fb, 44, 86 + vShift, 54, 98 + vShift, 64, 87 + vShift, 1, true);
            fbDrawQuadCurve(fb, 64, 87 + vShift, 74, 98 + vShift, 84, 86 + vShift, 1, true);
        } else {
            // MiniPong: Echte Ball-Bounce-Physik mit unabhängigen Schlägern!
            static float p_ballX = 64.0f;
            static float p_ballY = 64.0f;
            static float p_vx = 2.0f;
            static float p_vy = 1.4f;
            static float p_paddleLY = 50.0f;
            static float p_paddleRY = 50.0f;

            p_ballX += p_vx;
            p_ballY += p_vy;

            if (p_ballY <= 12.0f) { p_ballY = 12.0f; p_vy = -p_vy; }
            if (p_ballY >= 116.0f) { p_ballY = 116.0f; p_vy = -p_vy; }

            // Linker Schläger (x = 8)
            if (p_ballX <= 14.0f && p_ballX >= 8.0f) {
                if (p_ballY >= p_paddleLY - 12 && p_ballY <= p_paddleLY + 12) {
                    p_ballX = 14.0f;
                    p_vx = -p_vx;
                }
            }
            // Rechter Schläger (x = 116)
            if (p_ballX >= 114.0f && p_ballX <= 120.0f) {
                if (p_ballY >= p_paddleRY - 12 && p_ballY <= p_paddleRY + 12) {
                    p_ballX = 114.0f;
                    p_vx = -p_vx;
                }
            }

            // Punkt erzielt / Reset zur Mitte
            if (p_ballX < 4.0f || p_ballX > 124.0f) {
                p_ballX = 64.0f;
                p_ballY = 64.0f;
                p_vx = (p_vx > 0) ? -2.0f : 2.0f;
            }

            p_paddleLY += (p_ballY - p_paddleLY) * 0.18f;
            p_paddleRY += (p_ballY - p_paddleRY) * 0.12f;
            p_paddleLY = std::clamp(p_paddleLY, 16.0f, 108.0f);
            p_paddleRY = std::clamp(p_paddleRY, 16.0f, 108.0f);

            // Netz in der Mitte gestrichelt
            for (int y = 10; y < 118; y += 8) {
                fbSetPixel(fb, 64, y, true);
                fbSetPixel(fb, 64, y + 1, true);
            }
            // Linke und rechte Paddle
            fbFillRoundRect(fb, 8, static_cast<int>(p_paddleLY) - 11, 4, 22, 2, true);
            fbFillRoundRect(fb, 116, static_cast<int>(p_paddleRY) - 11, 4, 22, 2, true);
            // Ball
            fbFillCircle(fb, static_cast<int>(p_ballX), static_cast<int>(p_ballY), 3, true);
        }
        fbDrawWifi(fb, wifi_bars, now_ms);
        fbDrawBattery(fb, battery_bars, battery_charging, now_ms);
        return;
    }

    float cgx = std::clamp(gx, -1.0f, 1.0f);
    float cgy = std::clamp(gy, -1.0f, 1.0f);
    int px = static_cast<int>(std::lroundf(cgx * 10.0f));
    int py = static_cast<int>(std::lroundf(cgy * 8.0f));
    int headX = static_cast<int>(std::lroundf(cgx * 5.0f));
    int headY = static_cast<int>(std::lroundf(cgy * 3.0f));
    int browLift = static_cast<int>(std::lroundf(cgy * 3.0f));

    // 1. Augenbrauen (folgen mit leichter Kopf-Parallaxe)
    if (mood == FaceMood::Idle) {
        fbDrawQuadCurve(fb, 21 + headX, 24 + vShift + headY + browLift, 38 + headX, 19 + vShift + headY + browLift, 54 + headX, 24 + vShift + headY + browLift, 1, true);
        fbDrawQuadCurve(fb, 74 + headX, 24 + vShift + headY + browLift, 90 + headX, 19 + vShift + headY + browLift, 107 + headX, 24 + vShift + headY + browLift, 1, true);
    } else if (mood == FaceMood::Listen) {
        fbDrawQuadCurve(fb, 20 + headX, 19 + vShift + headY + browLift, 38 + headX, 13 + vShift + headY + browLift, 55 + headX, 19 + vShift + headY + browLift, 1, true);
        fbDrawQuadCurve(fb, 73 + headX, 19 + vShift + headY + browLift, 90 + headX, 13 + vShift + headY + browLift, 108 + headX, 19 + vShift + headY + browLift, 1, true);
    } else if (mood == FaceMood::Think) {
        fbDrawThickLine(fb, 21 + headX, 27 + vShift + headY, 54 + headX, 30 + vShift + headY, 1, true);
        fbDrawQuadCurve(fb, 74 + headX, 21 + vShift + headY + browLift, 90 + headX, 15 + vShift + headY + browLift, 107 + headX, 19 + vShift + headY + browLift, 1, true);
    } else if (mood == FaceMood::Speak) {
        float bounceWave = std::sinf(now_ms * 0.014f) * 0.5f + 0.5f;
        int talkBounce = static_cast<int>(std::lroundf(bounceWave * 2.5f));
        fbDrawQuadCurve(fb, 21 + headX, 22 + vShift + headY + browLift - talkBounce, 38 + headX, 17 + vShift + headY + browLift - talkBounce, 54 + headX, 22 + vShift + headY + browLift - talkBounce, 1, true);
        fbDrawQuadCurve(fb, 74 + headX, 22 + vShift + headY + browLift - talkBounce, 90 + headX, 17 + vShift + headY + browLift - talkBounce, 107 + headX, 22 + vShift + headY + browLift - talkBounce, 1, true);
    } else {
        fbDrawThickLine(fb, 22 + headX, 20 + vShift + headY, 52 + headX, 28 + vShift + headY, 1, true);
        fbDrawThickLine(fb, 76 + headX, 28 + vShift + headY, 106 + headX, 20 + vShift + headY, 1, true);
    }

    // 2. Augen & Pupillen
    float breath = (mood == FaceMood::Idle) ? std::sinf(now_ms * 0.003f) * 1.5f : 0.0f;
    int offsetY = static_cast<int>(std::lroundf(breath)) + headY;

    drawEyeCustom(38 + headX, 50 + vShift + offsetY, mood == FaceMood::Think, px, py);
    drawEyeCustom(90 + headX, 50 + vShift + offsetY, false, px, py);

    // 3. Mund
    int mouthX = headX / 2;
    int mouthY = headY / 2;
    if (mood == FaceMood::Idle) {
        fbDrawQuadCurve(fb, 46 + mouthX, 88 + vShift + mouthY, 64 + mouthX, 98 + vShift + mouthY, 82 + mouthX, 88 + vShift + mouthY, 1, true);
    } else if (mood == FaceMood::Listen) {
        fbFillRoundRect(fb, 56 + mouthX, 89 + vShift + mouthY, 16, 10, 5, true);
        fbFillRoundRect(fb, 59 + mouthX, 92 + vShift + mouthY, 10, 4, 2, false);
    } else if (mood == FaceMood::Think) {
        fbDrawThickLine(fb, 50 + mouthX, 95 + vShift + mouthY, 78 + mouthX, 92 + vShift + mouthY, 1, true);
    } else if (mood == FaceMood::Speak) {
        float amp = 0.25f + 0.70f * std::fabsf(std::sinf(now_ms * 0.015f) * std::cosf(now_ms * 0.006f));
        int mouthH = static_cast<int>(std::lroundf(5.0f + amp * 11.0f));
        int mouthW = static_cast<int>(std::lroundf(24.0f + amp * 12.0f));
        int r = std::min(5, mouthH / 2);
        int mx = 64 + mouthX - mouthW / 2;
        int my = 94 + vShift + mouthY - mouthH / 2;
        fbFillRoundRect(fb, mx, my, mouthW, mouthH, r, true);
        if (mouthW > 4 && mouthH > 4) {
            fbFillRoundRect(fb, mx + 2, my + 2, mouthW - 4, mouthH - 4, std::max(0, r - 1), false);
        }
    } else {
        fbDrawQuadCurve(fb, 48 + mouthX, 98 + vShift + mouthY, 64 + mouthX, 88 + vShift + mouthY, 80 + mouthX, 98 + vShift + mouthY, 1, true);
    }

    // WLAN-Anzeige im oberen linken Eck & Akku-Anzeige im oberen rechten Eck
    fbDrawWifi(fb, wifi_bars, now_ms);
    fbDrawBattery(fb, battery_bars, battery_charging, now_ms);
}

static void FaceRenderTask(void* arg) {
    auto* p = reinterpret_cast<Sh1107Panel*>(arg);
    static uint8_t fb[128 * 16] = {};
    static uint8_t prev_fb[128 * 16] = {};
    bool force_full = true;
    bool was_face_mode = true;

    float gx = 0.0f, gy = 0.0f;
    float target_gx = 0.0f, target_gy = 0.0f;
    int64_t last_blink_ms = 0;
    int64_t last_gaze_ms = 0;
    int gaze_step = 0;
    static int64_t idle_start_ms = 0;

    static const float gaze_points[][2] = {
        { 0.0f,  0.0f},
        {-0.45f, -0.10f},
        { 0.0f,  0.0f},
        { 0.45f, -0.10f},
        { 0.0f,  0.20f},
    };

    // Erstes neutrales Bot-Gesicht sofort anzeigen, bevor Application-Singleton abgefragt wird
    int initial_bat_bars = 4;
    bool initial_bat_charging = false;
    ReadBatteryStatusOnGpio1(initial_bat_bars, initial_bat_charging);
    p->battery_bars.store(initial_bat_bars);
    p->battery_charging.store(initial_bat_charging);
    renderBotFaceFrame(fb, FaceMood::Idle, FunnyFace::None, 0.0f, 0.0f, false, 0, 0, initial_bat_bars, initial_bat_charging);
    if (p->io_mutex) xSemaphoreTake(p->io_mutex, portMAX_DELAY);
    p->top_left_byte = fb[0];
    for (uint8_t page = 0; page < 16; page++) {
        uint8_t col_cmds[2] = {0x00, 0x10};
        esp_lcd_panel_io_tx_param(p->io, 0xB0 | page, col_cmds, 2);
        esp_lcd_panel_io_tx_color(p->io, -1, fb + page * 128, 128);
    }
    if (p->io_mutex) xSemaphoreGive(p->io_mutex);
    std::memcpy(prev_fb, fb, sizeof(fb));
    force_full = false;

    vTaskDelay(pdMS_TO_TICKS(350));

    while (true) {
        int64_t now_ms = esp_timer_get_time() / 1000LL;
        auto state = Application::GetInstance().GetDeviceState();

        bool want_face = (state != kDeviceStateWifiConfiguring &&
                          state != kDeviceStateActivating &&
                          state != kDeviceStateUpgrading);

        if (!want_face) {
            if (was_face_mode) {
                if (p->io_mutex) xSemaphoreTake(p->io_mutex, portMAX_DELAY);
                sh1107_clear_all(p);
                if (p->io_mutex) xSemaphoreGive(p->io_mutex);
                p->face_mode.store(false);
                was_face_mode = false;
                force_full = true;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!was_face_mode) {
            p->face_mode.store(true);
            was_face_mode = true;
            force_full = true;
        }

        static bool spoke_in_turn = false;
        FaceMood mood = FaceMood::Idle;
        int64_t last_audio = p->last_audio_output_ms.load();
        bool audio_actually_playing = (last_audio > 0) && ((now_ms - last_audio) < 300);

        if (state == kDeviceStateListening) {
            mood = FaceMood::Listen;
            spoke_in_turn = false;
        } else if (state == kDeviceStateSpeaking) {
            if (audio_actually_playing) {
                mood = FaceMood::Speak;
                spoke_in_turn = true;
            } else if (!spoke_in_turn) {
                mood = FaceMood::Think;
            } else {
                mood = FaceMood::Idle;
            }
        } else if (state == kDeviceStateConnecting || state == kDeviceStateStarting) {
            mood = FaceMood::Think;
            spoke_in_turn = false;
        } else if (state == kDeviceStateFatalError) {
            mood = FaceMood::Error;
            spoke_in_turn = false;
        } else {
            mood = FaceMood::Idle;
            spoke_in_turn = false;
        }

        bool tracking_now = p->track_active.load();
        if (tracking_now) {
            if (mood == FaceMood::Idle || mood == FaceMood::Listen || mood == FaceMood::Speak) {
                target_gx = std::clamp(static_cast<float>(p->track_gx_milli.load()) / 1000.0f, -1.0f, 1.0f);
                target_gy = std::clamp(static_cast<float>(p->track_gy_milli.load()) / 1000.0f, -1.0f, 1.0f);
            } else {
                target_gx = 0.0f;
                target_gy = 0.0f;
            }
        } else if (mood == FaceMood::Idle) {
            if (now_ms - last_gaze_ms > 2800) {
                gaze_step = (gaze_step + 1) % 5;
                target_gx = gaze_points[gaze_step][0];
                target_gy = gaze_points[gaze_step][1];
                last_gaze_ms = now_ms;
            }
        } else {
            target_gx = 0.0f;
            target_gy = 0.0f;
        }

        float follow_alpha = tracking_now ? 0.55f : 0.22f;
        gx += (target_gx - gx) * follow_alpha;
        gy += (target_gy - gy) * follow_alpha;

        bool is_petting = p->touch_held.load() || (now_ms < p->pet_until_ms.load());
        FunnyFace funny = FunnyFace::None;
        if (mood == FaceMood::Idle) {
            if (is_petting) {
                funny = FunnyFace::PettingHappy;
                idle_start_ms = now_ms;
            } else {
                if (state != kDeviceStateIdle) {
                    idle_start_ms = now_ms;
                }
                if (idle_start_ms == 0) {
                    idle_start_ms = now_ms;
                }
                int64_t idle_duration = now_ms - idle_start_ms;
                if (idle_duration >= 900000LL && idle_duration < 925000LL) {
                    funny = FunnyFace::MiniPong;
                } else if (idle_duration >= 925000LL) {
                    idle_start_ms = now_ms;
                } else {
                    int64_t cycle = (now_ms / 1000LL) % 20LL;
                    if (cycle >= 12LL && cycle < 15LL) {
                        int face_idx = static_cast<int>(((now_ms / 1000LL) / 20LL) % 4LL);
                        switch (face_idx) {
                            case 0: funny = FunnyFace::WinkTongue; break;
                            case 1: funny = FunnyFace::CrossEyed; break;
                            case 2: funny = FunnyFace::HappyLaugh; break;
                            case 3: funny = FunnyFace::GoofySurprise; break;
                        }
                    }
                }
            }
        } else {
            idle_start_ms = now_ms;
        }

        bool blinking = false;
        if (mood == FaceMood::Idle && funny == FunnyFace::None) {
            int64_t since_blink = now_ms - last_blink_ms;
            if (since_blink >= 3800 && since_blink < 3940) {
                blinking = true;
            } else if (since_blink >= 3940) {
                last_blink_ms = now_ms;
            }
        }

        static int64_t last_wifi_check_ms = -1000;
        static int wifi_bars = 0;
        if (now_ms - last_wifi_check_ms >= 500) {
            last_wifi_check_ms = now_ms;
            wifi_ap_record_t ap_info = {};
            if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
                if (ap_info.rssi >= -55) wifi_bars = 4;
                else if (ap_info.rssi >= -67) wifi_bars = 3;
                else if (ap_info.rssi >= -78) wifi_bars = 2;
                else wifi_bars = 1;
            } else {
                wifi_bars = 0;
            }
            p->wifi_bars.store(wifi_bars);
        }

        static int64_t last_bat_check_ms = -2000;
        static int battery_bars = 4;
        static bool battery_charging = false;
        if (now_ms - last_bat_check_ms >= 2000) {
            last_bat_check_ms = now_ms;
            ReadBatteryStatusOnGpio1(battery_bars, battery_charging);
            p->battery_bars.store(battery_bars);
            p->battery_charging.store(battery_charging);
        }

        renderBotFaceFrame(fb, mood, funny, gx, gy, blinking, now_ms, wifi_bars, battery_bars, battery_charging);

        for (uint8_t page = 0; page < 16; page++) {
            const uint8_t* row = fb + page * 128;
            if (force_full || std::memcmp(row, prev_fb + page * 128, 128) != 0) {
                if (p->io_mutex) xSemaphoreTake(p->io_mutex, portMAX_DELAY);
                if (page == 0) p->top_left_byte = row[0];
                uint8_t col_cmds[2] = {0x00, 0x10};
                esp_lcd_panel_io_tx_param(p->io, 0xB0 | page, col_cmds, 2);
                esp_lcd_panel_io_tx_color(p->io, -1, row, 128);
                if (p->io_mutex) xSemaphoreGive(p->io_mutex);
                std::memcpy(prev_fb + page * 128, row, 128);
            }
        }
        force_full = false;

        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

static void CameraTrackTask(void* arg) {
    auto* p = reinterpret_cast<Sh1107Panel*>(arg);
    constexpr int GW = 32;
    constexpr int GH = 24;
    constexpr int N = GW * GH;
    constexpr int HIST_LEN = 5; // 5 * 40ms = 200ms Verlaufsfenster
    static uint8_t curr[N] = {};
    static uint8_t hist[HIST_LEN][N] = {};
    static uint8_t bg[N] = {};

    // Kurz warten, bis Auto-Exposure des Sensors eingeschwungen ist
    vTaskDelay(pdMS_TO_TICKS(1200));

    sensor_t* sensor = esp_camera_sensor_get();
    if (!sensor) {
        ESP_LOGW(TAG, "Keine Kamera erkannt - Augenverfolgung deaktiviert");
        vTaskDelete(nullptr);
        return;
    }
    ESP_LOGI(TAG, "Kamera-Augenverfolgung aktiv (PID=0x%04x)", sensor->id.PID);

    int warmup_frames = 0;
    int hist_idx = 0;
    [[maybe_unused]] int miss_count = 0;
    int64_t last_motion_ms = 0;
    float smooth_gx = 0.0f;
    float smooth_gy = 0.0f;
    float last_cx = 0.5f;
    float last_cy = 0.5f;

    while (true) {
        if (!p->face_mode.load()) {
            vTaskDelay(pdMS_TO_TICKS(120));
            continue;
        }

        bool sampled = false;
        if (!p->camera_lock || xSemaphoreTake(p->camera_lock, pdMS_TO_TICKS(15)) == pdTRUE) {
            camera_fb_t* fb = esp_camera_fb_get();
            if (fb) {
                size_t expected_len = static_cast<size_t>(fb->width) * static_cast<size_t>(fb->height) * 2U;
                if (fb->format == PIXFORMAT_RGB565 && fb->width >= GW && fb->height >= GH && fb->len >= expected_len) {
                    const uint16_t* pixels = reinterpret_cast<const uint16_t*>(fb->buf);
                    int w = static_cast<int>(fb->width);
                    int h = static_cast<int>(fb->height);
                    for (int gy_i = 0; gy_i < GH; gy_i++) {
                        int py = (gy_i * h) / GH + (h / (GH * 2));
                        for (int gx_i = 0; gx_i < GW; gx_i++) {
                            int px = (gx_i * w) / GW + (w / (GW * 2));
                            uint16_t raw = pixels[py * w + px];
                            uint16_t pix = static_cast<uint16_t>((raw >> 8) | (raw << 8));
                            int r = (pix >> 11) & 0x1F;
                            int g = (pix >> 5) & 0x3F;
                            int b = pix & 0x1F;
                            int luma = (r * 5 + g * 5 + b * 2) >> 1;
                            curr[gy_i * GW + gx_i] = static_cast<uint8_t>(std::min(255, luma));
                        }
                    }
                    sampled = true;
                }
                esp_camera_fb_return(fb);
            }
            if (p->camera_lock) xSemaphoreGive(p->camera_lock);
        }

        if (!sampled) {
            if (++miss_count == 30) {
                ESP_LOGW(TAG, "Kamera liefert aktuell keine RGB565-Frames fuer Tracking");
            }
            vTaskDelay(pdMS_TO_TICKS(40));
            continue;
        }
        miss_count = 0;

        if (warmup_frames < HIST_LEN) {
            std::memcpy(hist[warmup_frames], curr, N);
            if (warmup_frames == 0) {
                std::memcpy(bg, curr, N);
            }
            warmup_frames++;
            vTaskDelay(pdMS_TO_TICKS(40));
            continue;
        }

        const uint8_t* prev_slow = hist[hist_idx]; // vor ~200ms (langsame Bewegungen)
        const uint8_t* prev_fast = hist[(hist_idx + HIST_LEN - 2) % HIST_LEN]; // vor ~80ms (schnelle Reaktion)

        int sum_curr = 0, sum_prev = 0;
        for (int i = 0; i < N; i++) {
            sum_curr += curr[i];
            sum_prev += prev_slow[i];
        }
        int mean_diff = std::abs(sum_curr - sum_prev) / N;
        if (mean_diff > 38) {
            for (int k = 0; k < HIST_LEN; k++) {
                std::memcpy(hist[k], curr, N);
            }
            for (int i = 0; i < N; i++) {
                bg[i] = static_cast<uint8_t>((static_cast<int>(bg[i]) * 7 + curr[i]) >> 3);
            }
            vTaskDelay(pdMS_TO_TICKS(40));
            continue;
        }

        int64_t sum_mx = 0, sum_my = 0, sum_mw = 0;
        int64_t sum_fx = 0, sum_fy = 0, sum_fw = 0;
        int motion_cells = 0;
        int fg_cells = 0;

        for (int y = 1; y < GH - 1; y++) {
            for (int x = 1; x < GW - 1; x++) {
                int idx = y * GW + x;
                int dm_fast = std::abs(static_cast<int>(curr[idx]) - static_cast<int>(prev_fast[idx]));
                int dm_slow = std::abs(static_cast<int>(curr[idx]) - static_cast<int>(prev_slow[idx]));
                int dm = std::max(dm_fast, dm_slow);
                int df = std::abs(static_cast<int>(curr[idx]) - static_cast<int>(bg[idx]));

                if (dm >= 6) {
                    int w = dm - 3;
                    sum_mx += static_cast<int64_t>(x) * w;
                    sum_my += static_cast<int64_t>(y) * w;
                    sum_mw += w;
                    motion_cells++;
                } else {
                    bg[idx] = static_cast<uint8_t>((static_cast<int>(bg[idx]) * 31 + curr[idx]) >> 5);
                }

                if (df >= 13) {
                    float dx_n = static_cast<float>(x) / (GW - 1.0f) - last_cx;
                    float dy_n = static_cast<float>(y) / (GH - 1.0f) - last_cy;
                    if (dx_n * dx_n + dy_n * dy_n <= 0.25f) {
                        int fw = df - 9;
                        sum_fx += static_cast<int64_t>(x) * fw;
                        sum_fy += static_cast<int64_t>(y) * fw;
                        sum_fw += fw;
                        fg_cells++;
                    }
                }
            }
        }

        std::memcpy(hist[hist_idx], curr, N);
        hist_idx = (hist_idx + 1) % HIST_LEN;
        int64_t now_ms = esp_timer_get_time() / 1000LL;

        if (motion_cells >= 2 && sum_mw >= 14) {
            float cx = static_cast<float>(sum_mx) / (static_cast<float>(sum_mw) * (GW - 1.0f));
            float cy = static_cast<float>(sum_my) / (static_cast<float>(sum_mw) * (GH - 1.0f));
            last_cx = last_cx * 0.25f + cx * 0.75f;
            last_cy = last_cy * 0.25f + cy * 0.75f;
            last_motion_ms = now_ms;
        } else if (last_motion_ms > 0 && (now_ms - last_motion_ms) < 5500 && fg_cells >= 3 && sum_fw >= 35) {
            float fcx = static_cast<float>(sum_fx) / (static_cast<float>(sum_fw) * (GW - 1.0f));
            float fcy = static_cast<float>(sum_fy) / (static_cast<float>(sum_fw) * (GH - 1.0f));
            last_cx = last_cx * 0.65f + fcx * 0.35f;
            last_cy = last_cy * 0.65f + fcy * 0.35f;
        }

        if (last_motion_ms > 0 && (now_ms - last_motion_ms) < 5500) {
#if CAMERA_TRACK_INVERT_X
            float raw_x = 0.5f - last_cx;
#else
            float raw_x = last_cx - 0.5f;
#endif
#if CAMERA_TRACK_INVERT_Y
            float raw_y = 0.5f - last_cy;
#else
            float raw_y = last_cy - 0.5f;
#endif
            float tgx = std::clamp(raw_x * 4.2f, -1.0f, 1.0f);
            float tgy = std::clamp(raw_y * 3.4f, -1.0f, 1.0f);
            smooth_gx = smooth_gx * 0.30f + tgx * 0.70f;
            smooth_gy = smooth_gy * 0.30f + tgy * 0.70f;
            p->track_gx_milli.store(static_cast<int>(std::lroundf(smooth_gx * 1000.0f)));
            p->track_gy_milli.store(static_cast<int>(std::lroundf(smooth_gy * 1000.0f)));
            p->track_active.store(true);
        } else {
            p->track_active.store(false);
        }

        vTaskDelay(pdMS_TO_TICKS(40));
    }
}

class TrackableEsp32Camera : public Esp32Camera {
private:
    SemaphoreHandle_t lock_;

public:
    TrackableEsp32Camera(const camera_config_t& config, SemaphoreHandle_t lock)
        : Esp32Camera(config), lock_(lock) {}

    bool Capture() override {
        if (lock_) xSemaphoreTake(lock_, portMAX_DELAY);
        bool ok = Esp32Camera::Capture();
        if (lock_) xSemaphoreGive(lock_);
        return ok;
    }
};

class TrackableAudioCodec : public NoAudioCodecSimplexPdm {
private:
    std::atomic<int64_t>& last_audio_ms_;
    SemaphoreHandle_t output_mutex_ = nullptr;
    std::atomic<bool> local_playing_{false};
    bool enabled_by_local_ = false;

public:
    TrackableAudioCodec(int input_sample_rate, int output_sample_rate,
                        gpio_num_t bclk, gpio_num_t lrck, gpio_num_t dout,
                        gpio_num_t mic_sck, gpio_num_t mic_din,
                        std::atomic<int64_t>& last_audio_ms)
        : NoAudioCodecSimplexPdm(input_sample_rate, output_sample_rate, bclk, lrck, dout, mic_sck, mic_din),
          last_audio_ms_(last_audio_ms) {
        output_mutex_ = xSemaphoreCreateMutex();
    }

    void EnableOutput(bool enable) override {
        if (output_mutex_) xSemaphoreTake(output_mutex_, portMAX_DELAY);
        if (!enable && local_playing_.load()) {
            if (output_mutex_) xSemaphoreGive(output_mutex_);
            return;
        }
        if (enable) {
            enabled_by_local_ = false;
        }
        NoAudioCodecSimplexPdm::EnableOutput(enable);
        if (output_mutex_) xSemaphoreGive(output_mutex_);
    }

    void OutputData(std::vector<int16_t>& data) override {
        if (output_mutex_) xSemaphoreTake(output_mutex_, portMAX_DELAY);
        NoAudioCodecSimplexPdm::OutputData(data);
        if (output_mutex_) xSemaphoreGive(output_mutex_);
        if (!data.empty()) {
            last_audio_ms_.store(esp_timer_get_time() / 1000LL);
        }
    }

    void BeginLocalOutput() {
        if (output_mutex_) xSemaphoreTake(output_mutex_, portMAX_DELAY);
        local_playing_.store(true);
        if (!output_enabled()) {
            NoAudioCodecSimplexPdm::EnableOutput(true);
            enabled_by_local_ = true;
        }
        if (output_mutex_) xSemaphoreGive(output_mutex_);
    }

    void PlayLocalPcm(std::vector<int16_t>& data) {
        if (data.empty()) return;
        if (output_mutex_) xSemaphoreTake(output_mutex_, portMAX_DELAY);
        if (!local_playing_.load()) {
            if (output_mutex_) xSemaphoreGive(output_mutex_);
            return;
        }
        if (!output_enabled()) {
            NoAudioCodecSimplexPdm::EnableOutput(true);
            enabled_by_local_ = true;
        }
        NoAudioCodecSimplexPdm::OutputData(data);
        if (output_mutex_) xSemaphoreGive(output_mutex_);
    }

    void EndLocalOutput(bool allow_disable) {
        if (output_mutex_) xSemaphoreTake(output_mutex_, portMAX_DELAY);
        local_playing_.store(false);
        if (allow_disable && enabled_by_local_ && output_enabled()) {
            NoAudioCodecSimplexPdm::EnableOutput(false);
        }
        enabled_by_local_ = false;
        if (output_mutex_) xSemaphoreGive(output_mutex_);
    }
};

static void PurrAudioTask(void* arg) {
    auto* p = reinterpret_cast<Sh1107Panel*>(arg);
    static constexpr float kPi = 3.14159265f;
    static constexpr float kTwoPi = 6.28318530f;

    float purr_phase = 0.0f;
    float breath_phase = 0.0f;
    float thump_phase = 0.0f;
    float cycle_jitter_hz = 0.0f;
    float pulse_amp = 1.0f;
    float env = 0.0f;
    float noise_lp1 = 0.0f;
    float noise_lp2 = 0.0f;
    float noise_hp_lp = 0.0f;
    float lp_state = 0.0f;
    uint32_t rng_state = 0x13579BDFU;
    bool purr_started = false;
    std::vector<int16_t> pcm;

    auto nextRandSigned = [&]() -> float {
        rng_state = rng_state * 1664525U + 1013904223U;
        return (static_cast<float>(rng_state >> 16) / 32768.0f) - 1.0f;
    };

    while (true) {
        auto* codec = reinterpret_cast<TrackableAudioCodec*>(p->audio_codec.load());
        if (!codec) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        int64_t now_ms = esp_timer_get_time() / 1000LL;
        auto state = Application::GetInstance().GetDeviceState();
        int64_t last_tts = p->last_audio_output_ms.load();
        bool tts_quiet = (last_tts == 0) || ((now_ms - last_tts) > 350);
        bool is_petting = p->touch_held.load() || (now_ms < p->pet_until_ms.load());
        bool want_purr = (now_ms > 2500) && (state == kDeviceStateIdle) && tts_quiet && is_petting;

        if (state != kDeviceStateIdle || !tts_quiet) {
            if (purr_started) {
                codec->EndLocalOutput(false);
                purr_started = false;
            }
            env = 0.0f;
            noise_lp1 = 0.0f;
            noise_lp2 = 0.0f;
            noise_hp_lp = 0.0f;
            lp_state = 0.0f;
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        if (want_purr) {
            env = std::min(1.0f, env + 0.14f);
        } else if (purr_started) {
            env *= 0.78f;
            if (env < 0.01f) {
                env = 0.0f;
                codec->EndLocalOutput(true);
                purr_started = false;
                noise_lp1 = 0.0f;
                noise_lp2 = 0.0f;
                noise_hp_lp = 0.0f;
                lp_state = 0.0f;
                vTaskDelay(pdMS_TO_TICKS(30));
                continue;
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }

        if (!purr_started) {
            codec->BeginLocalOutput();
            purr_started = true;
            breath_phase = 0.02f;
            purr_phase = 0.0f;
            thump_phase = 0.0f;
        }

        int sr = codec->output_sample_rate();
        if (sr <= 0) sr = AUDIO_OUTPUT_SAMPLE_RATE;
        int block_samples = std::max(160, sr / 50); // 20 ms Block
        if (static_cast<int>(pcm.size()) != block_samples) {
            pcm.resize(block_samples);
        }

        float inv_sr = 1.0f / static_cast<float>(sr);
        float breath_inc = 0.42f * inv_sr; // ~2.38 s pro Ein-/Ausatem-Zyklus

        for (int i = 0; i < block_samples; i++) {
            breath_phase += breath_inc;
            if (breath_phase >= 1.0f) breath_phase -= 1.0f;

            bool inhale = (breath_phase < 0.50f);
            float half_p = inhale ? (breath_phase * 2.0f) : ((breath_phase - 0.50f) * 2.0f); // 0..1 innerhalb Ein- bzw. Ausatmen
            // Kurze Atempause zwischen Ein- und Ausatmen (wie beim echten Katzenschnurren)
            float breath_gain = 0.16f;
            if (half_p < 0.86f) {
                float s = std::sinf(kPi * (half_p / 0.86f));
                breath_gain = (inhale ? 0.22f : 0.18f) + (inhale ? 0.78f : 0.64f) * (s * s);
            }

            float base_flutter = inhale ? 26.0f : 22.6f;
            float f0 = std::clamp(base_flutter + cycle_jitter_hz, 19.0f, 30.0f);
            purr_phase += f0 * inv_sr;
            if (purr_phase >= 1.0f) {
                purr_phase -= 1.0f;
                thump_phase = 0.0f;
                cycle_jitter_hz = nextRandSigned() * 1.6f;
                pulse_amp = 0.86f + 0.24f * (nextRandSigned() * 0.5f + 0.5f);
            }

            // Weicher Stimmritzen-Impuls (gedaempfte Brust-Resonanz statt starrem Motor-Brummen)
            float chest_freq = inhale ? 138.0f : 114.0f;
            thump_phase += chest_freq * inv_sr;
            float chest_pulse = std::sinf(kTwoPi * thump_phase) * std::expf(-purr_phase * 5.2f) * pulse_amp;

            // Warmes, hauchiges Kehl-Rauschen (Bandpass ca. 100-420 Hz) im Schnurr-Rhythmus moduliert
            float white = nextRandSigned();
            noise_lp1 += 0.14f * (white - noise_lp1);
            noise_lp2 += 0.14f * (noise_lp1 - noise_lp2);
            noise_hp_lp += 0.025f * (noise_lp2 - noise_hp_lp);
            float throat_air = (noise_lp2 - noise_hp_lp) * 4.2f;

            float flutter = 0.22f + 0.78f * (0.5f - 0.5f * std::cosf(kTwoPi * purr_phase));
            float raw = (throat_air * flutter * 0.80f + chest_pulse * 0.42f) * breath_gain;
            lp_state += 0.35f * (raw - lp_state);

            float out_f = std::tanhf(lp_state * 1.15f) * env * 25500.0f;
            out_f = std::clamp(out_f, -31500.0f, 31500.0f);
            pcm[i] = static_cast<int16_t>(out_f);
        }

        codec->PlayLocalPcm(pcm);
    }
}

class XiaoS3SenseBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    SemaphoreHandle_t camera_lock_ = nullptr;
    Display* display_ = nullptr;
    Esp32Camera* camera_ = nullptr;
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
        esp_lcd_panel_io_i2c_config_t io_config = {};
        io_config.dev_addr = 0x3C;
        io_config.on_color_trans_done = nullptr;
        io_config.user_ctx = nullptr;
        io_config.control_phase_bytes = 1;
        io_config.dc_bit_offset = 6;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        io_config.flags.dc_low_on_data = 0;
        io_config.flags.disable_control_phase = 0;
        io_config.scl_speed_hz = 400 * 1000;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1107_128x128(panel_io_, &panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        xTaskCreate(FaceRenderTask, "bot_face", 6144, reinterpret_cast<Sh1107Panel*>(panel_), 3, nullptr);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
        // TTP223 Touch-Sensor (D2 / GPIO 3): Streicheln loest glueckliches Gesicht & Schnurren aus
        touch_button_.OnPressDown([this]() {
            if (panel_) {
                auto* p = reinterpret_cast<Sh1107Panel*>(panel_);
                p->touch_held.store(true);
                p->pet_until_ms.store((esp_timer_get_time() / 1000LL) + 2800LL);
            }
        });
        touch_button_.OnPressUp([this]() {
            if (panel_) {
                auto* p = reinterpret_cast<Sh1107Panel*>(panel_);
                p->touch_held.store(false);
                p->pet_until_ms.store((esp_timer_get_time() / 1000LL) + 2200LL);
            }
        });
        xTaskCreate(PurrAudioTask, "purr_audio", 4096, reinterpret_cast<Sh1107Panel*>(panel_), 2, nullptr);
    }

    void InitializeCamera() {
        camera_lock_ = xSemaphoreCreateMutex();
        if (panel_) {
            reinterpret_cast<Sh1107Panel*>(panel_)->camera_lock = camera_lock_;
        }

        camera_config_t config = {};
        config.ledc_channel = LEDC_CHANNEL_0;
        config.ledc_timer = LEDC_TIMER_0;
        config.pin_d0 = CAMERA_PIN_D0;
        config.pin_d1 = CAMERA_PIN_D1;
        config.pin_d2 = CAMERA_PIN_D2;
        config.pin_d3 = CAMERA_PIN_D3;
        config.pin_d4 = CAMERA_PIN_D4;
        config.pin_d5 = CAMERA_PIN_D5;
        config.pin_d6 = CAMERA_PIN_D6;
        config.pin_d7 = CAMERA_PIN_D7;
        config.pin_xclk = CAMERA_PIN_XCLK;
        config.pin_pclk = CAMERA_PIN_PCLK;
        config.pin_vsync = CAMERA_PIN_VSYNC;
        config.pin_href = CAMERA_PIN_HREF;
        config.pin_sccb_sda = CAMERA_PIN_SIOD;
        config.pin_sccb_scl = CAMERA_PIN_SIOC;
        config.sccb_i2c_port = 1; // I2C_NUM_1 (OLED nutzt I2C_NUM_0)
        config.pin_pwdn = CAMERA_PIN_PWDN;
        config.pin_reset = CAMERA_PIN_RESET;
        config.xclk_freq_hz = 16000000;
        config.pixel_format = PIXFORMAT_RGB565;
        config.frame_size = FRAMESIZE_QVGA;
        config.jpeg_quality = 12;
        config.fb_count = 3;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode = CAMERA_GRAB_LATEST;

        camera_ = new TrackableEsp32Camera(config, camera_lock_);
        xTaskCreate(CameraTrackTask, "cam_track", 6144, reinterpret_cast<Sh1107Panel*>(panel_), 2, nullptr);
    }

    void EnsurePresetWifiCredentials() {
        struct WifiPreset {
            const char* ssid;
            const char* password;
        };
        static constexpr WifiPreset presets[] = {
            {"1. FC Union Berlin", "4825794708509740"},
            {"S26 von Christian", "PA TY 320"},
            {"FRITZ!Box 7590 NR", "67166544894750629772"},
        };

        auto& ssid_manager = SsidManager::GetInstance();
        const auto& saved = ssid_manager.GetSsidList();
        for (const auto& preset : presets) {
            bool exists = false;
            for (const auto& item : saved) {
                if (item.ssid == preset.ssid && item.password == preset.password) {
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                ssid_manager.AddSsid(preset.ssid, preset.password);
            }
        }
    }

public:
    XiaoS3SenseBoard() : boot_button_(BOOT_BUTTON_GPIO), touch_button_(TOUCH_BUTTON_GPIO, true) {
        InitializeDisplayI2c();
        InitializeOledDisplay();
        InitializeCamera();
        InitializeButtons();
    }

    virtual void StartNetwork() override {
        EnsurePresetWifiCredentials();
        WifiBoard::StartNetwork();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static TrackableAudioCodec audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_DIN,
            reinterpret_cast<Sh1107Panel*>(panel_)->last_audio_output_ms
        );
        if (panel_) {
            reinterpret_cast<Sh1107Panel*>(panel_)->audio_codec.store(&audio_codec);
        }
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Camera* GetCamera() override {
        return camera_;
    }
};

DECLARE_BOARD(XiaoS3SenseBoard);
