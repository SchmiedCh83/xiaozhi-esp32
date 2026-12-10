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
enum class FunnyFace { None = 0, WinkTongue = 1, CrossEyed = 2, HappyLaugh = 3, GoofySurprise = 4, MiniPong = 5 };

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

static void renderBotFaceFrame(uint8_t* fb, FaceMood mood, FunnyFace funny, float gx, float gy, bool blinking, int64_t now_ms) {
    std::memset(fb, 0, 128 * 16);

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

    if (mood == FaceMood::Idle && funny != FunnyFace::None) {
        if (funny == FunnyFace::MiniPong) {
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
            // Score-Anzeige
            fbFillRoundRect(fb, 46, 8, 12, 6, 2, true);
            fbFillRoundRect(fb, 70, 8, 12, 6, 2, true);
        } else if (funny == FunnyFace::WinkTongue) {
            fbDrawQuadCurve(fb, 20, 21, 38, 13, 54, 21, 1, true);
            fbDrawQuadCurve(fb, 75, 25, 90, 22, 106, 27, 1, true);
            drawEyeCustom(38, 50, false, -2, -1);
            fbDrawThickLine(fb, 76, 40, 102, 50, 2, true);
            fbDrawThickLine(fb, 102, 50, 76, 60, 2, true);
            fbDrawQuadCurve(fb, 42, 85, 64, 100, 86, 85, 2, true);
            fbFillRoundRect(fb, 66, 92, 16, 17, 7, true);
            fbDrawThickLine(fb, 74, 94, 74, 104, 0, false);
        } else if (funny == FunnyFace::CrossEyed) {
            fbDrawQuadCurve(fb, 20, 18, 38, 12, 54, 20, 1, true);
            fbDrawThickLine(fb, 74, 29, 106, 23, 1, true);
            drawEyeCustom(38, 50, false, 9, -3);
            drawEyeCustom(90, 50, false, -9, 3);
            fbDrawQuadCurve(fb, 42, 92, 53, 83, 64, 92, 1, true);
            fbDrawQuadCurve(fb, 64, 92, 75, 101, 86, 92, 1, true);
        } else if (funny == FunnyFace::HappyLaugh) {
            fbDrawQuadCurve(fb, 20, 22, 38, 14, 54, 22, 1, true);
            fbDrawQuadCurve(fb, 74, 22, 90, 14, 108, 22, 1, true);
            fbDrawQuadCurve(fb, 22, 56, 38, 34, 54, 56, 2, true);
            fbDrawQuadCurve(fb, 74, 56, 90, 34, 106, 56, 2, true);
            fbFillRoundRect(fb, 42, 83, 44, 23, 10, true);
            fbFillRoundRect(fb, 40, 78, 48, 10, 0, false);
            fbDrawThickLine(fb, 43, 88, 85, 88, 1, true);
        } else if (funny == FunnyFace::GoofySurprise) {
            fbDrawQuadCurve(fb, 20, 15, 38, 8, 54, 16, 1, true);
            fbDrawThickLine(fb, 75, 29, 106, 27, 1, true);
            fbFillRoundRect(fb, 38 - 18, 50 - 18, 36, 36, 11, true);
            fbFillCircle(fb, 40, 48, 7, false);
            fbFillCircle(fb, 38, 46, 2, true);
            fbFillRoundRect(fb, 90 - 11, 52 - 8, 22, 16, 6, true);
            fbFillCircle(fb, 89, 52, 4, false);
            fbFillCircle(fb, 88, 51, 1, true);
            fbFillRoundRect(fb, 66, 86, 16, 16, 8, true);
            fbFillRoundRect(fb, 70, 90, 8, 8, 4, false);
        }
        return;
    }

    float cgx = std::clamp(gx, -1.0f, 1.0f);
    float cgy = std::clamp(gy, -1.0f, 1.0f);
    int px = static_cast<int>(std::lroundf(cgx * 10.0f));
    int py = static_cast<int>(std::lroundf(cgy * 8.0f));
    int headX = static_cast<int>(std::lroundf(cgx * 5.0f));
    int headY = static_cast<int>(std::lroundf(cgy * 3.0f));
    int browLift = static_cast<int>(std::lroundf(cgy * 3.0f));

    if (mood == FaceMood::Idle) {
        fbDrawQuadCurve(fb, 21 + headX, 24 + headY + browLift, 38 + headX, 19 + headY + browLift, 54 + headX, 24 + headY + browLift, 1, true);
        fbDrawQuadCurve(fb, 74 + headX, 24 + headY + browLift, 90 + headX, 19 + headY + browLift, 107 + headX, 24 + headY + browLift, 1, true);
    } else if (mood == FaceMood::Listen) {
        fbDrawQuadCurve(fb, 20 + headX, 19 + headY + browLift, 38 + headX, 13 + headY + browLift, 55 + headX, 19 + headY + browLift, 1, true);
        fbDrawQuadCurve(fb, 73 + headX, 19 + headY + browLift, 90 + headX, 13 + headY + browLift, 108 + headX, 19 + headY + browLift, 1, true);
    } else if (mood == FaceMood::Think) {
        fbDrawThickLine(fb, 21 + headX, 27 + headY, 54 + headX, 30 + headY, 1, true);
        fbDrawQuadCurve(fb, 74 + headX, 21 + headY + browLift, 90 + headX, 15 + headY + browLift, 107 + headX, 19 + headY + browLift, 1, true);
    } else if (mood == FaceMood::Speak) {
        float bounceWave = std::sinf(now_ms * 0.014f) * 0.5f + 0.5f;
        int talkBounce = static_cast<int>(std::lroundf(bounceWave * 2.5f));
        fbDrawQuadCurve(fb, 21 + headX, 22 + headY + browLift - talkBounce, 38 + headX, 17 + headY + browLift - talkBounce, 54 + headX, 22 + headY + browLift - talkBounce, 1, true);
        fbDrawQuadCurve(fb, 74 + headX, 22 + headY + browLift - talkBounce, 90 + headX, 17 + headY + browLift - talkBounce, 107 + headX, 22 + headY + browLift - talkBounce, 1, true);
    } else {
        fbDrawThickLine(fb, 22 + headX, 20 + headY, 52 + headX, 28 + headY, 1, true);
        fbDrawThickLine(fb, 76 + headX, 28 + headY, 106 + headX, 20 + headY, 1, true);
    }

    float breath = (mood == FaceMood::Idle) ? std::sinf(now_ms * 0.003f) * 1.5f : 0.0f;
    int offsetY = static_cast<int>(std::lroundf(breath)) + headY;

    drawEyeCustom(38 + headX, 50 + offsetY, mood == FaceMood::Think, px, py);
    drawEyeCustom(90 + headX, 50 + offsetY, false, px, py);

    int mouthX = headX / 2;
    int mouthY = headY / 2;
    if (mood == FaceMood::Idle) {
        fbDrawQuadCurve(fb, 46 + mouthX, 88 + mouthY, 64 + mouthX, 98 + mouthY, 82 + mouthX, 88 + mouthY, 1, true);
    } else if (mood == FaceMood::Listen) {
        fbFillRoundRect(fb, 56 + mouthX, 89 + mouthY, 16, 10, 5, true);
        fbFillRoundRect(fb, 59 + mouthX, 92 + mouthY, 10, 4, 2, false);
    } else if (mood == FaceMood::Think) {
        fbDrawThickLine(fb, 50 + mouthX, 95 + mouthY, 78 + mouthX, 92 + mouthY, 1, true);
    } else if (mood == FaceMood::Speak) {
        float amp = 0.25f + 0.70f * std::fabsf(std::sinf(now_ms * 0.015f) * std::cosf(now_ms * 0.006f));
        int mouthH = static_cast<int>(std::lroundf(5.0f + amp * 11.0f));
        int mouthW = static_cast<int>(std::lroundf(24.0f + amp * 12.0f));
        int r = std::min(5, mouthH / 2);
        fbFillRoundRect(fb, 64 + mouthX - mouthW / 2, 94 + mouthY - mouthH / 2, mouthW, mouthH, r, true);
    } else {
        fbDrawQuadCurve(fb, 48 + mouthX, 98 + mouthY, 64 + mouthX, 88 + mouthY, 80 + mouthX, 98 + mouthY, 1, true);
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
    int64_t idle_start_ms = 0;

    static const float gaze_points[][2] = {
        { 0.0f,  0.0f},
        {-0.45f, -0.10f},
        { 0.0f,  0.0f},
        { 0.45f, -0.10f},
        { 0.0f,  0.20f},
    };

    renderBotFaceFrame(fb, mood, funny, gx, gy, blinking, now_ms); // (inside loop below)
