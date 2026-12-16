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

    // ==================== 映射自检（诊断版，定稿时整段删除） ====================
    // 4 个变体轮流刷，每个 6 秒，两个循环后进入正常界面（可通过复位重看）
    static void DiagDrawVariant(esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel, int variant) {
        uint8_t p;

        // 变体 1/3: 0xDA=0x12(备用 COM 引脚)，变体 2/4: 0xDA=0x02(顺序 COM 引脚)
        p = (variant == 2 || variant == 4) ? 0x02 : 0x12;
        esp_lcd_panel_io_tx_param(io, 0xDA, &p, 1);
        // 变体 1/2: 0xD3=0，变体 3/4: 0xD3=2
        p = (variant >= 3) ? 0x02 : 0x00;
        esp_lcd_panel_io_tx_param(io, 0xD3, &p, 1);
        // 复用率固定 64 行
        p = 0x3F;
        esp_lcd_panel_io_tx_param(io, 0xA8, &p, 1);

        const int W = 128;
        const int H = 64;
        uint8_t* buf = (uint8_t*)heap_caps_malloc(W * (H / 8), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (buf == nullptr) {
            ESP_LOGE(TAG, "diag oom");
            return;
        }
        memset(buf, 0xFF, W * (H / 8));          // bit=1 熄灭，bit=0 点亮

        auto px = [&](int x, int y) {
            if (x < 0 || x >= W || y < 0 || y >= H) return;
            buf[(y >> 3) * W + x] &= (uint8_t)~(1 << (y & 7));
        };

        // 1) 外框：上/中/下三条横线 + 左右两条竖线（缺哪条就说明哪边被裁）
        for (int x = 0; x < W; x++) { px(x, 0); px(x, 32); px(x, H - 1); }
        for (int y = 0; y < H; y++) { px(0, y); px(W - 1, y); }

        // 2) 变体编号：左上角画 variant 条 4 行高实心短条（1~4 条）
        for (int i = 0; i < variant; i++) {
            int y0 = 2 + i * 7;
            for (int y = y0; y < y0 + 4; y++) {
                for (int x = 4; x <= 28; x++) px(x, y);
            }
        }

        // 3) 页标记尺：x=100..111 每 8 行一条 1 像素短横线（共 8 条），用来数行有没有被复制或错位
        for (int k = 0; k < 8; k++) {
            int y = 4 + k * 8;
            for (int x = 100; x <= 111; x++) px(x, y);
        }

        // 4) 右下角 32x12 实心块（判断右下角是否被吃掉）
        for (int y = 52; y <= 63; y++) {
            for (int x = 96; x <= 127; x++) px(x, y);
        }

        esp_lcd_panel_draw_bitmap(panel, 0, 0, W, H, buf);
        free(buf);
        ESP_LOGI(TAG, "diag variant %d (0xDA=%02x 0xD3=%02x)", variant,
                 (variant == 2 || variant == 4) ? 0x02 : 0x12, (variant >= 3) ? 0x02 : 0x00);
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

        // 方向：0xA0 + 0xC0（撤销驱动默认的 0xA1 + 0xC8）
        // 与 config.h 里的 DISPLAY_MIRROR_X/Y = true 等价，这里写死一份，保证自检图与 UI 同向
        esp_lcd_panel_mirror(panel_, true, true);

        // 诊断版：上电轮流试 4 组映射参数，每组 6 秒，画两个循环（共 48 秒）后进正常界面
        for (int round = 0; round < 2; round++) {
            for (int v = 1; v <= 4; v++) {
                DiagDrawVariant(panel_io_, panel_, v);
                vTaskDelay(pdMS_TO_TICKS(6000));
            }
        }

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
//（注：内容由AI生成）
