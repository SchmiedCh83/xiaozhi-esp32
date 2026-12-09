#include "wifi_board.h"
#include "audio/codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "esp32_camera.h"
#include "application.h"
#include "button.h"
#include "config.h"

#include <esp_log.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <driver/i2c_master.h>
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
    int x_gap;
    int y_gap;
    uint8_t mirror_x_cmd;
    uint8_t mirror_y_cmd;
    uint8_t top_left_byte = 0;
    std::atomic<bool> face_mode{true};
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

static void renderBotFaceFrame(uint8_t* fb, FaceMood mood, float gx, float gy, bool blinking, int64_t now_ms) {
    std::memset(fb, 0, 128 * 16);

    int px = static_cast<int>(std::lroundf(std::clamp(gx, -1.0f, 1.0f) * 7.0f));
    int py = static_cast<int>(std::lroundf(std::clamp(gy, -1.0f, 1.0f) * 6.0f));
    int browLift = static_cast<int>(std::lroundf(std::clamp(gy, -1.0f, 1.0f) * 3.0f));

    // 1. Augenbrauen
    if (mood == FaceMood::Idle) {
        fbDrawQuadCurve(fb, 22, 24 + browLift, 38, 19 + browLift, 53, 24 + browLift, 1, true);
        fbDrawQuadCurve(fb, 75, 24 + browLift, 90, 19 + browLift, 106, 24 + browLift, 1, true);
    } else if (mood == FaceMood::Listen) {
        fbDrawQuadCurve(fb, 21, 19 + browLift, 38, 13 + browLift, 54, 19 + browLift, 1, true);
        fbDrawQuadCurve(fb, 74, 19 + browLift, 90, 13 + browLift, 107, 19 + browLift, 1, true);
    } else if (mood == FaceMood::Think) {
        fbDrawThickLine(fb, 22, 27, 54, 30, 1, true);
        fbDrawQuadCurve(fb, 74, 21 + browLift, 90, 15 + browLift, 106, 19 + browLift, 1, true);
    } else if (mood == FaceMood::Speak) {
        float bounceWave = std::sinf(now_ms * 0.014f) * 0.5f + 0.5f;
        int talkBounce = static_cast<int>(std::lroundf(bounceWave * 2.5f));
        fbDrawQuadCurve(fb, 22, 22 + browLift - talkBounce, 38, 17 + browLift - talkBounce, 53, 22 + browLift - talkBounce, 1, true);
        fbDrawQuadCurve(fb, 75, 22 + browLift - talkBounce, 90, 17 + browLift - talkBounce, 106, 22 + browLift - talkBounce, 1, true);
    } else {
        fbDrawThickLine(fb, 22, 20, 52, 28, 1, true);
        fbDrawThickLine(fb, 76, 28, 106, 20, 1, true);
    }

    // 2. Augen & Pupillen
    float breath = (mood == FaceMood::Idle) ? std::sinf(now_ms * 0.003f) * 1.5f : 0.0f;
    int offsetY = static_cast<int>(std::lroundf(breath));

    auto drawEye = [&](int cx, int cy, bool halfOpen) {
        if (blinking) {
            fbFillRoundRect(fb, cx - 16, cy - 2, 32, 4, 2, true);
            return;
        }
        int w = 30;
        int h = (mood == FaceMood::Error) ? 14 : 30;
        fbFillRoundRect(fb, cx - w / 2, cy - h / 2, w, h, (mood == FaceMood::Error) ? 5 : 9, true);

        int clampedPy = halfOpen ? std::clamp(py, -2, 2) : py;
        fbFillCircle(fb, cx + px, cy + clampedPy, 7, false);
        fbFillCircle(fb, cx + px - 2, cy + clampedPy - 2, 2, true);
    };

    drawEye(38, 50 + offsetY, mood == FaceMood::Think);
    drawEye(90, 50 + offsetY, false);

    // 3. Mund
    if (mood == FaceMood::Idle) {
        fbDrawQuadCurve(fb, 46, 88, 64, 98, 82, 88, 1, true);
    } else if (mood == FaceMood::Listen) {
        fbFillRoundRect(fb, 56, 89, 16, 10, 5, true);
        fbFillRoundRect(fb, 59, 92, 10, 4, 2, false);
    } else if (mood == FaceMood::Think) {
        fbDrawThickLine(fb, 50, 95, 78, 92, 1, true);
    } else if (mood == FaceMood::Speak) {
        float amp = 0.25f + 0.70f * std::fabsf(std::sinf(now_ms * 0.015f) * std::cosf(now_ms * 0.006f));
        int mouthH = static_cast<int>(std::lroundf(5.0f + amp * 11.0f));
        int mouthW = static_cast<int>(std::lroundf(24.0f + amp * 12.0f));
        int r = std::min(5, mouthH / 2);
        fbFillRoundRect(fb, 64 - mouthW / 2, 94 - mouthH / 2, mouthW, mouthH, r, true);
    } else {
        fbDrawQuadCurve(fb, 48, 98, 64, 88, 80, 98, 1, true);
    }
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

    static const float gaze_points[][2] = {
        { 0.0f,  0.0f},
        {-0.45f, -0.10f},
        { 0.0f,  0.0f},
        { 0.45f, -0.10f},
        { 0.0f,  0.20f},
    };

    // Erstes neutrales Bot-Gesicht sofort anzeigen, bevor Application-Singleton abgefragt wird
    renderBotFaceFrame(fb, FaceMood::Idle, 0.0f, 0.0f, false, 0);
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

        FaceMood mood = FaceMood::Idle;
        if (state == kDeviceStateListening) mood = FaceMood::Listen;
        else if (state == kDeviceStateSpeaking) mood = FaceMood::Speak;
        else if (state == kDeviceStateConnecting || state == kDeviceStateStarting) mood = FaceMood::Think;
        else if (state == kDeviceStateFatalError) mood = FaceMood::Error;

        if (mood == FaceMood::Idle) {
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

        gx += (target_gx - gx) * 0.20f;
        gy += (target_gy - gy) * 0.20f;

        bool blinking = false;
        if (mood == FaceMood::Idle) {
            int64_t since_blink = now_ms - last_blink_ms;
            if (since_blink >= 3800 && since_blink < 3940) {
                blinking = true;
            } else if (since_blink >= 3940) {
                last_blink_ms = now_ms;
            }
        }

        renderBotFaceFrame(fb, mood, gx, gy, blinking, now_ms);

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

class XiaoS3SenseBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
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
        touch_button_.OnClick([this]() {
            Application::GetInstance().ToggleChatState();
        });
    }

    void InitializeCamera() {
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
        config.xclk_freq_hz = 20000000;
        config.pixel_format = PIXFORMAT_RGB565;
        config.frame_size = FRAMESIZE_VGA;
        config.jpeg_quality = 12;
        config.fb_count = 1;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

        camera_ = new Esp32Camera(config);
    }

public:
    XiaoS3SenseBoard() : boot_button_(BOOT_BUTTON_GPIO), touch_button_(TOUCH_BUTTON_GPIO) {
        InitializeDisplayI2c();
        InitializeOledDisplay();
        InitializeCamera();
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

    virtual Camera* GetCamera() override {
        return camera_;
    }
};

DECLARE_BOARD(XiaoS3SenseBoard);
