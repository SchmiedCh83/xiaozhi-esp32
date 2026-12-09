#include "wifi_board.h"
#include "audio/codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "application.h"
#include "button.h"
#include "config.h"

#include <esp_log.h>
#include <esp_err.h>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_interface.h>

#define TAG "XiaoS3SenseBoard"

struct Sh1107Panel {
    esp_lcd_panel_t base;
    esp_lcd_panel_io_handle_t io;
    int x_gap;
    int y_gap;
    uint8_t mirror_x_cmd;
    uint8_t mirror_y_cmd;
};

static esp_err_t sh1107_tx_cmd(esp_lcd_panel_io_handle_t io, uint8_t cmd) {
    return esp_lcd_panel_io_tx_param(io, cmd, nullptr, 0);
}

static esp_err_t sh1107_tx_cmd2(esp_lcd_panel_io_handle_t io, uint8_t cmd, uint8_t arg) {
    return esp_lcd_panel_io_tx_param(io, cmd, &arg, 1);
}

static esp_err_t sh1107_reset(esp_lcd_panel_t* panel) {
    return ESP_OK;
}

static esp_err_t sh1107_del(esp_lcd_panel_t* panel) {
    delete reinterpret_cast<Sh1107Panel*>(panel);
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
    sh1107_tx_cmd2(io, 0xA8, 0x7F); // Multiplex Ratio = 128 (fuer 128x128)
    sh1107_tx_cmd2(io, 0xD3, 0x00); // Display Offset = 0
    sh1107_tx_cmd2(io, 0xD5, 0x51); // Clock Divide
    sh1107_tx_cmd2(io, 0xD9, 0x22); // Pre-charge
    sh1107_tx_cmd2(io, 0xDB, 0x35); // VCOMH
    sh1107_tx_cmd2(io, 0xAD, 0x8A); // DC-DC Enable
    sh1107_tx_cmd(io, 0xA4);        // Resume to RAM
    sh1107_tx_cmd(io, 0xA6);        // Normal Display

    uint8_t zeros[128] = {};
    for (uint8_t page = 0; page < 16; page++) {
        uint8_t col_cmds[2] = {0x00, 0x10};
        esp_err_t err = esp_lcd_panel_io_tx_param(io, 0xB0 | page, col_cmds, 2);
        if (err != ESP_OK) return err;
        err = esp_lcd_panel_io_tx_color(io, -1, zeros, sizeof(zeros));
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

static esp_err_t sh1107_draw_bitmap(esp_lcd_panel_t* panel, int x_start, int y_start, int x_end, int y_end, const void* color_data) {
    if (x_end <= x_start || y_end <= y_start) return ESP_OK;
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);

    int col = x_start + p->x_gap;
    int row_len = x_end - x_start;
    uint8_t page_start = static_cast<uint8_t>(y_start / 8);
    uint8_t page_end = static_cast<uint8_t>((y_end - 1) / 8);
    const uint8_t* ptr = static_cast<const uint8_t*>(color_data);

    for (uint8_t page = page_start; page <= page_end; page++) {
        uint8_t hw_page = static_cast<uint8_t>((page + 4) & 0x0F); // 64px UI mittig auf 128px SH1107
        uint8_t col_cmds[2] = {
            static_cast<uint8_t>(0x00 | (col & 0x0F)),
            static_cast<uint8_t>(0x10 | ((col >> 4) & 0x0F)),
        };
        esp_err_t err = esp_lcd_panel_io_tx_param(p->io, 0xB0 | hw_page, col_cmds, 2);
        if (err != ESP_OK) return err;
        err = esp_lcd_panel_io_tx_color(p->io, -1, ptr, row_len);
        if (err != ESP_OK) return err;
        ptr += row_len;
    }
    return ESP_OK;
}

static esp_err_t sh1107_mirror(esp_lcd_panel_t* panel, bool mirror_x, bool mirror_y) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    p->mirror_x_cmd = mirror_x ? 0xA1 : 0xA0;
    p->mirror_y_cmd = mirror_y ? 0xC8 : 0xC0;
    sh1107_tx_cmd(p->io, p->mirror_x_cmd);
    return sh1107_tx_cmd(p->io, p->mirror_y_cmd);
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
    return sh1107_tx_cmd(p->io, invert ? 0xA7 : 0xA6);
}

static esp_err_t sh1107_disp_on_off(esp_lcd_panel_t* panel, bool on_off) {
    auto* p = reinterpret_cast<Sh1107Panel*>(panel);
    return sh1107_tx_cmd(p->io, on_off ? 0xAF : 0xAE);
}

static esp_err_t esp_lcd_new_panel_sh1107_128x128(esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t* ret_panel) {
    auto* p = new Sh1107Panel();
    p->io = io;
    p->mirror_x_cmd = 0xA0;
    p->mirror_y_cmd = 0xC0;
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
