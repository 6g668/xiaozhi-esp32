// build: mode machine skeleton
#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include <esp_log.h>
#include <driver/spi_master.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_sh1106.h>

#define TAG "JmS3Diy"

// 模式开关：公共端接 GND，两个侧脚各接一个 GPIO，内部上拉
// 1/1 = 小智（都不接）  0/1 = 网络收音机（21 接地）  1/0 = 频谱仪（47 接地）
#define MODE_SW_A  GPIO_NUM_21
#define MODE_SW_B  GPIO_NUM_47

#define MODE_XIAOZHI  1
#define MODE_RADIO    2
#define MODE_SPECTRUM 3

class JmS3DiyBoard : public WifiBoard {
private:
    Button boot_button_;
    Display* display_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    int last_mode_ = -1;

    void InitializeModeSwitch() {
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask = (1ULL << MODE_SW_A) | (1ULL << MODE_SW_B);
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_conf.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&io_conf));
    }

    int ReadMode() {
        int a = gpio_get_level(MODE_SW_A);
        int b = gpio_get_level(MODE_SW_B);
        if (a == 1 && b == 1) return MODE_XIAOZHI;
        if (a == 0 && b == 1) return MODE_RADIO;
        if (a == 1 && b == 0) return MODE_SPECTRUM;
        return (last_mode_ > 0) ? last_mode_ : MODE_XIAOZHI;  // 0/0 非法，保持上一档
    }

    static const char* ModeName(int m) {
        if (m == MODE_RADIO) return "radio";
        if (m == MODE_SPECTRUM) return "spectrum";
        return "xiaozhi";
    }

    // 把当前档位打到屏幕上（SetChatMessage 内部自带 LVGL 锁，可跨任务调用）
    void ShowModeOnScreen(int m) {
        if (display_ == nullptr) return;
        if (m == MODE_RADIO) {
            display_->SetChatMessage("mode", "RADIO");
        } else if (m == MODE_SPECTRUM) {
            display_->SetChatMessage("mode", "SPECTRUM");
        } else {
            display_->SetChatMessage("mode", "XIAOZHI");
        }
    }

    static void ModePollTask(void* arg) {
        auto* self = static_cast<JmS3DiyBoard*>(arg);
        int tick = 0;
        while (true) {
            int m = self->ReadMode();
            if (m != self->last_mode_) {
                self->last_mode_ = m;
                ESP_LOGI(TAG, "mode switch -> %d (%s)", m, ModeName(m));
                self->ShowModeOnScreen(m);
            } else if (m != MODE_XIAOZHI && (++tick % 5) == 0) {
                self->ShowModeOnScreen(m);  // 约每秒重绘一次，防止被小智的状态文字盖掉
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    void InitializeDisplaySpi() {
        spi_bus_config_t buscfg = {};
        buscfg.sclk_io_num = DISPLAY_SPI_SCLK_PIN;
        buscfg.mosi_io_num = DISPLAY_SPI_MOSI_PIN;
        buscfg.miso_io_num = -1;
        buscfg.quadwp_io_num = -1;
        buscfg.quadhd_io_num = -1;
        buscfg.max_transfer_sz = 4096;
        ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_SPI_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = 0;
        io_config.pclk_hz = 8 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(
            (esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_SPI_RESET_PIN;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t sh1106_config = {};
        sh1106_config.height = static_cast<uint8_t>(DISPLAY_HEIGHT);
        panel_config.vendor_config = &sh1106_config;

        if (esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_) != ESP_OK) {
            ESP_LOGE(TAG, "SH1106 panel create failed");
            display_ = new NoDisplay();
            return;
        }
        if (esp_lcd_panel_reset(panel_) != ESP_OK || esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "SH1106 reset/init failed");
            display_ = new NoDisplay();
            return;
        }
        esp_lcd_panel_invert_color(panel_, false);
        esp_lcd_panel_disp_on_off(panel_, true);

        // 垂直对齐：D3 只做整体平移，16 行能消除上下裁切
        uint8_t com_offset = 16;
        esp_lcd_panel_io_tx_param(panel_io_, 0xD3, &com_offset, 1);

        display_ = new OledDisplay(panel_io_, panel_,
                                   DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                   DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        // 方向：0xA0 + 0xC0，必须在 OledDisplay 之后
        esp_lcd_panel_mirror(panel_, true, true);
        ESP_LOGI(TAG, "SH1106 SPI ready");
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
    }

public:
    JmS3DiyBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        InitializeDisplaySpi();
        InitializeModeSwitch();
        xTaskCreate(ModePollTask, "mode_poll", 3584, this, 3, nullptr);
        InitializeButtons();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
};

DECLARE_BOARD(JmS3DiyBoard);
// build: mode machine skeleton

