// jm-s3-diy: ESP32-S3 N16R8 + INMP441 + MAX98357A + SH1106 (7pin SPI)
// mode switch: GPIO21/GPIO47 内部上拉，公共端接 GND
//   1/1 = 小智   0/1 = 网络收音机   1/0 = 频谱仪
#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_lvgl_port.h>
#include <driver/spi_master.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_heap_caps.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_sh1106.h>
#include <cJSON.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netdb.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);

#define TAG "JmS3Diy"

#define MODE_SW_A  GPIO_NUM_21
#define MODE_SW_B  GPIO_NUM_47

#define MODE_XIAOZHI  1
#define MODE_RADIO    2
#define MODE_SPECTRUM 3

#define WEATHER_HOST "api.open-meteo.com"
#define WEATHER_PATH "/v1/forecast?latitude=22.58&longitude=113.08&current=temperature_2m,relative_humidity_2m,weather_code&daily=temperature_2m_max,temperature_2m_min&timezone=Asia%2FShanghai&forecast_days=1"

#define HOME_IDLE_MS      8000
#define WEATHER_OK_US     (600LL * 1000 * 1000)
#define WEATHER_RETRY_US  (60LL * 1000 * 1000)

class JmS3DiyBoard : public WifiBoard {
private:
    Button boot_button_;
    Display* display_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;

    int last_mode_ = -1;
    volatile int mode_ = MODE_XIAOZHI;

    lv_obj_t* orig_scr_ = nullptr;
    lv_obj_t* home_scr_ = nullptr;
    lv_obj_t* page_scr_ = nullptr;
    lv_obj_t* lbl_l1_ = nullptr;
    lv_obj_t* lbl_l2_ = nullptr;
    lv_obj_t* lbl_l3_ = nullptr;
    lv_obj_t* page_label_ = nullptr;
    lv_obj_t* cur_scr_ = nullptr;

    int idle_ms_ = 0;
    int w_temp_ = 0, w_hum_ = 0, w_code_ = -1, w_max_ = 0, w_min_ = 0;
    int64_t w_last_us_ = 0;

    // ==================== 模式开关 ====================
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
        return (last_mode_ > 0) ? last_mode_ : MODE_XIAOZHI;
    }

    static const char* ModeName(int m) {
        if (m == MODE_RADIO) return "radio";
        if (m == MODE_SPECTRUM) return "spectrum";
        return "xiaozhi";
    }

    static void ModePollTask(void* arg) {
        auto* self = static_cast<JmS3DiyBoard*>(arg);
        while (true) {
            int m = self->ReadMode();
            if (m != self->last_mode_) {
                self->last_mode_ = m;
                self->mode_ = m;
                ESP_LOGI(TAG, "mode switch -> %d (%s)", m, ModeName(m));
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    // ==================== 自建页面 ====================
    static lv_obj_t* MakeLabel(lv_obj_t* parent, int y, const char* text) {
        lv_obj_t* l = lv_label_create(parent);
        lv_obj_set_width(l, 128);
        lv_obj_set_pos(l, 0, y);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(l, &BUILTIN_TEXT_FONT, 0);
        lv_label_set_long_mode(l, LV_LABEL_LONG_CLIP);
        lv_label_set_text(l, text);
        return l;
    }

    static lv_obj_t* MakeScreen() {
        lv_obj_t* s = lv_obj_create(NULL);
        lv_obj_set_style_bg_color(s, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(s, LV_OPA_COVER, 0);
        lv_obj_set_style_text_color(s, lv_color_white(), 0);
        lv_obj_set_style_text_font(s, &BUILTIN_TEXT_FONT, 0);
        lv_obj_clear_flag(s, LV_OBJ_FLAG_SCROLLABLE);
        return s;
    }

    void InitUi() {
        if (display_ == nullptr) return;
        if (!lvgl_port_lock(0)) {
            ESP_LOGE(TAG, "lvgl lock failed, ui skipped");
            return;
        }
        orig_scr_ = lv_screen_active();

        home_scr_ = MakeScreen();
        lbl_l1_ = MakeLabel(home_scr_, 0, "--:-- --- --");
        lbl_l2_ = MakeLabel(home_scr_, 20, "--C NET WAIT");
        lbl_l3_ = MakeLabel(home_scr_, 40, "JIANGMEN");

        page_scr_ = MakeScreen();
        page_label_ = MakeLabel(page_scr_, 24, "WAIT");

        cur_scr_ = orig_scr_;
        lvgl_port_unlock();
        ESP_LOGI(TAG, "home ui ready");
    }

    void SetPageText(const char* t) {
        static const char* cur = "";
        if (strcmp(cur, t) == 0) return;
        cur = t;
        if (lvgl_port_lock(0)) {
            lv_label_set_text(page_label_, t);
            lv_obj_invalidate(page_scr_);
            lvgl_port_unlock();
        }
    }

    static const char* CodeText(int c) {
        if (c == 0) return "CLEAR";
        if (c >= 1 && c <= 3) return "CLOUDY";
        if (c == 45 || c == 48) return "FOG";
        if (c >= 51 && c <= 57) return "DRIZZLE";
        if (c >= 61 && c <= 67) return "RAIN";
        if (c >= 71 && c <= 77) return "SNOW";
        if (c >= 80 && c <= 82) return "SHOWERS";
        if (c >= 95) return "STORM";
        return "N/A";
    }

    void RefreshHome() {
        if (lbl_l1_ == nullptr) return;
        if (!lvgl_port_lock(0)) return;

        char b1[32], b2[32], b3[32];
        time_t now = time(nullptr);
        struct tm tmv;
        localtime_r(&now, &tmv);
        static const char* WD[] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};
        if (tmv.tm_year < 120) {
            snprintf(b1, sizeof(b1), "--:-- --- --");
        } else {
            snprintf(b1, sizeof(b1), "%02d:%02d %s %02d",
                     tmv.tm_hour, tmv.tm_min, WD[tmv.tm_wday % 7], tmv.tm_mday);
        }
        if (w_code_ >= 0) {
            snprintf(b2, sizeof(b2), "%dC %s %d%%", w_temp_, CodeText(w_code_), w_hum_);
            snprintf(b3, sizeof(b3), "JIANGMEN H%d L%d", w_max_, w_min_);
        } else {
            snprintf(b2, sizeof(b2), "--C NET WAIT");
            snprintf(b3, sizeof(b3), "JIANGMEN");
        }

        static char last1[32] = "", last2[32] = "", last3[32] = "";
        bool changed = false;
        if (strcmp(last1, b1) != 0) { strcpy(last1, b1); lv_label_set_text(lbl_l1_, b1); changed = true; }
        if (strcmp(last2, b2) != 0) { strcpy(last2, b2); lv_label_set_text(lbl_l2_, b2); changed = true; }
        if (strcmp(last3, b3) != 0) { strcpy(last3, b3); lv_label_set_text(lbl_l3_, b3); changed = true; }
        if (changed) {
            lv_obj_invalidate(home_scr_);
        }
        lvgl_port_unlock();
    }

    // ==================== 天气（裸 socket 最小 HTTP）====================
    bool HttpGetJson(const char* host, const char* path, char* out, int out_len) {
        struct addrinfo hints = {};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        struct addrinfo* res = nullptr;
        if (getaddrinfo(host, "80", &hints, &res) != 0 || res == nullptr) {
            ESP_LOGW(TAG, "weather dns failed");
            return false;
        }
        int sock = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
        if (sock < 0) {
            freeaddrinfo(res);
            return false;
        }
        struct timeval tv = {};
        tv.tv_sec = 6;
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        bool ok = false;
        if (connect(sock, res->ai_addr, res->ai_addrlen) == 0) {
            char req[256];
            int n = snprintf(req, sizeof(req),
                             "GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: xiaozhi\r\nConnection: close\r\n\r\n",
                             path, host);
            if (send(sock, req, n, 0) > 0) {
                char* raw = (char*)malloc(4096);
                if (raw != nullptr) {
                    int total = 0;
                    while (total < 4000) {
                        int r = recv(sock, raw + total, 4000 - total, 0);
                        if (r <= 0) break;
                        total += r;
                    }
                    raw[total] = '\0';
                    char* body = strstr(raw, "\r\n\r\n");
                    body = (body != nullptr) ? body + 4 : raw;
                    char* b = strchr(body, '{');
                    char* e = strrchr(body, '}');
                    if (b != nullptr && e != nullptr && e > b) {
                        int len = (int)(e - b) + 1;
                        if (len > out_len - 1) len = out_len - 1;
                        memcpy(out, b, len);
                        out[len] = '\0';
                        ok = true;
                    }
                    free(raw);
                }
            }
        }
        close(sock);
        freeaddrinfo(res);
        return ok;
    }

    void FetchWeather() {
        char* json = (char*)malloc(1536);
        if (json == nullptr) return;
        if (!HttpGetJson(WEATHER_HOST, WEATHER_PATH, json, 1536)) {
            ESP_LOGW(TAG, "weather fetch failed");
            free(json);
            return;
        }
        cJSON* root = cJSON_Parse(json);
        if (root != nullptr) {
            cJSON* cur = cJSON_GetObjectItem(root, "current");
            cJSON* day = cJSON_GetObjectItem(root, "daily");
            if (cur != nullptr) {
                cJSON* t = cJSON_GetObjectItem(cur, "temperature_2m");
                cJSON* h = cJSON_GetObjectItem(cur, "relative_humidity_2m");
                cJSON* c = cJSON_GetObjectItem(cur, "weather_code");
                if (cJSON_IsNumber(t)) w_temp_ = (int)(t->valuedouble + 0.5);
                if (cJSON_IsNumber(h)) w_hum_ = (int)(h->valuedouble + 0.5);
                if (cJSON_IsNumber(c)) w_code_ = c->valueint;
            }
            if (day != nullptr) {
                cJSON* mx = cJSON_GetObjectItem(day, "temperature_2m_max");
                cJSON* mn = cJSON_GetObjectItem(day, "temperature_2m_min");
                if (cJSON_IsArray(mx) && cJSON_GetArraySize(mx) > 0) {
                    w_max_ = (int)(cJSON_GetArrayItem(mx, 0)->valuedouble + 0.5);
                }
                if (cJSON_IsArray(mn) && cJSON_GetArraySize(mn) > 0) {
                    w_min_ = (int)(cJSON_GetArrayItem(mn, 0)->valuedouble + 0.5);
                }
            }
            cJSON_Delete(root);
            ESP_LOGI(TAG, "weather %dC %s hum%d H%d L%d",
                     w_temp_, CodeText(w_code_), w_hum_, w_max_, w_min_);
        }
        free(json);
    }

    // ==================== 页面调度 ====================
    void UiTick() {
        int m = mode_;
        auto state = Application::GetInstance().GetDeviceState();
        bool ui_ready = (display_ != nullptr) && display_->IsSetupUICalled();

        lv_obj_t* want = orig_scr_;
        if (ui_ready && orig_scr_ != nullptr) {
            if (m == MODE_RADIO) {
                SetPageText("RADIO WIP");
                want = page_scr_;
            } else if (m == MODE_SPECTRUM) {
                SetPageText("SPECTRUM WIP");
                want = page_scr_;
            } else if (state == kDeviceStateIdle) {
                idle_ms_ += 500;
                if (idle_ms_ >= HOME_IDLE_MS) want = home_scr_;
            } else {
                idle_ms_ = 0;
            }
        }

        if (want != nullptr && want != cur_scr_) {
            if (lvgl_port_lock(0)) {
                lv_screen_load(want);
                lv_obj_invalidate(want);
                lvgl_port_unlock();
                cur_scr_ = want;
                ESP_LOGI(TAG, "screen switched");
            }
        }

        if (cur_scr_ == home_scr_) RefreshHome();

        int64_t now_us = esp_timer_get_time();
        int64_t gap = (w_code_ >= 0) ? WEATHER_OK_US : WEATHER_RETRY_US;
        if (now_us - w_last_us_ > gap) {
            w_last_us_ = now_us;
            FetchWeather();
            if (cur_scr_ == home_scr_) RefreshHome();
        }
    }

    static void UiTask(void* arg) {
        auto* self = static_cast<JmS3DiyBoard*>(arg);
        while (true) {
            self->UiTick();
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }

    // ==================== 面板自检（不经过 LVGL，定稿时删掉本函数与调用） ====================
    // 这一版只做一件事：把"行/列映射"变成能用眼睛数出来的条纹，
    // 每种图案都打日志，跑完约 30 秒自动进正常界面。
    void RunPanelSelfTest() {
        uint8_t* buf = (uint8_t*)heap_caps_malloc(128 * 8, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (buf == nullptr) {
            ESP_LOGE(TAG, "selftest oom");
            return;
        }

        // 0 = 点亮（驱动约定的反极性），所以先把整帧填 0xFF = 全灭，再逐位清 0
        auto set_row = [&](int y, bool lit) {
            uint8_t mask = (uint8_t)(1 << (y & 7));
            uint8_t* row = buf + (y >> 3) * 128;
            for (int x = 0; x < 128; x++) {
                if (lit) row[x] &= (uint8_t)~mask; else row[x] |= mask;
            }
        };
        auto push = [&](const char* name, int hold_ms) {
            esp_lcd_panel_draw_bitmap(panel_, 0, 0, 128, 64, buf);
            ESP_LOGI(TAG, "selftest %s", name);
            vTaskDelay(pdMS_TO_TICKS(hold_ms));
        };

        // F0 / F1：整屏同色，确认整帧写入是否生效（应该整块亮、整块灭）
        memset(buf, 0xFF, 1024);
        push("F0 all-FF", 4000);
        memset(buf, 0x00, 1024);
        push("F1 all-00", 4000);

        // F2：8 条横纹（每条 4 行亮 / 4 行暗）。正常屏应数到 8 条
        memset(buf, 0xFF, 1024);
        for (int y = 0; y < 64; y++) {
            if ((y / 4) % 2 == 0) set_row(y, true);
        }
        push("F2 hbands4 (expect 8)", 6000);

        // F3：16 条横纹（每条 2 行亮 / 2 行暗）。正常屏应数到 16 条
        memset(buf, 0xFF, 1024);
        for (int y = 0; y < 64; y++) {
            if ((y / 2) % 2 == 0) set_row(y, true);
        }
        push("F3 hbands2 (expect 16)", 6000);

        // F4：8 条竖纹（每条 8 列亮 / 8 列暗）。正常屏应数到 8 条
        memset(buf, 0xFF, 1024);
        for (int pg = 0; pg < 8; pg++) {
            for (int x = 0; x < 128; x++) {
                if ((x / 8) % 2 == 0) buf[pg * 128 + x] = 0x00;
            }
        }
        push("F4 vbands8 (expect 8)", 6000);

        // F5 / F6：最上一行 / 最下一行单独点亮，看边界行能不能点亮
        memset(buf, 0xFF, 1024);
        set_row(0, true);
        push("F5 row0", 4000);
        memset(buf, 0xFF, 1024);
        set_row(63, true);
        push("F6 row63", 4000);

        // 收尾清屏
        memset(buf, 0xFF, 1024);
        esp_lcd_panel_draw_bitmap(panel_, 0, 0, 128, 64, buf);
        free(buf);
        ESP_LOGI(TAG, "selftest done");
    }

    // ==================== 显示初始化 ====================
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

        // 面板自检：约 32 秒，跑完自动进入 LVGL 正常界面
        RunPanelSelfTest();

        display_ = new OledDisplay(panel_io_, panel_,
                                   DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                   DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
        ESP_LOGI(TAG, "SH1106 SPI ready %dx%d mirror=%d,%d",
                 DISPLAY_WIDTH, DISPLAY_HEIGHT, (int)DISPLAY_MIRROR_X, (int)DISPLAY_MIRROR_Y);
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
        InitUi();
        InitializeModeSwitch();
        xTaskCreate(ModePollTask, "mode_poll", 3072, this, 3, nullptr);
        xTaskCreate(UiTask, "home_ui", 8192, this, 2, nullptr);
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
