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
#include <freertos/queue.h>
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
#include <vector>
#include <cmath>
#include "audio_codec.h"
#include "esp_ae_rate_cvt.h"
#include "esp_audio_dec.h"
#include "esp_aac_dec.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);

#define TAG "JmS3Diy"

#define MODE_SW_A  GPIO_NUM_21
#define MODE_SW_B  GPIO_NUM_47

#define MODE_XIAOZHI  1
#define MODE_RADIO    2
#define MODE_SPECTRUM 3

#define WEATHER_HOST "api.open-meteo.com"
#define WEATHER_PATH "/v1/forecast?latitude=22.58&longitude=113.08&current=temperature_2m,relative_humidity_2m,weather_code&daily=temperature_2m_max,temperature_2m_min&timezone=Asia%2FShanghai&forecast_days=1"

// 网络收音机：默认中国之声（CNR-1，HLS/TS/AAC）。想换台只改这一行。
// 其它可用：http://ngcdn002.cnr.cn/live/jjzs/index.m3u8 （经济之声）
//           http://ngcdn003.cnr.cn/live/yyzs/index.m3u8 （音乐之声）
#define RADIO_URL RADIO_URLS[0]

static const char* RADIO_URLS[3] = {
    "http://ngcdn001.cnr.cn/live/zgzs/index.m3u8",   // 中国之声
    "http://ngcdn002.cnr.cn/live/jjzs/index.m3u8",   // 经济之声
    "http://ngcdn003.cnr.cn/live/yyzs/index.m3u8",   // 音乐之声
};
static const char* RADIO_NAMES[3] = {"CNR1 ZGZS", "CNR2 JJZS", "CNR3 YYZS"};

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

    AudioCodec* codec_ = nullptr;
    int audio_mode_ = MODE_XIAOZHI;

    // 频谱仪
    lv_obj_t* spec_scr_ = nullptr;
    lv_obj_t* spec_bar_[32] = {};
    float spec_re_[512] = {};
    float spec_im_[512] = {};
    float spec_win_[512] = {};
    float spec_peak_[32] = {};
    float gain_top_ = -45.0f;

    // 网络收音机
    lv_obj_t* radio_scr_ = nullptr;
    lv_obj_t* radio_lbl_ = nullptr;
    lv_obj_t* radio_sub_ = nullptr;
    volatile bool radio_run_ = false;
    volatile int radio_idx_ = 0;
    volatile bool radio_retune_ = false;
    lv_obj_t* spec_peak_lbl_ = nullptr;
    void* radio_q_ = nullptr;
    void* aac_dec_ = nullptr;
    void* resampler_ = nullptr;
    uint32_t res_in_rate_ = 0;

    struct Seg { uint8_t* data; int len; };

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

        spec_scr_ = MakeScreen();
        for (int b = 0; b < 32; b++) {
            lv_obj_t* o = lv_obj_create(spec_scr_);
            lv_obj_set_style_radius(o, 0, 0);
            lv_obj_set_style_border_width(o, 0, 0);
            lv_obj_set_style_pad_all(o, 0, 0);
            lv_obj_set_style_bg_color(o, lv_color_white(), 0);
            lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
            lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_pos(o, (int16_t)(b * 4), 56);
            lv_obj_set_size(o, 3, 8);
            spec_bar_[b] = o;
        }

        spec_peak_lbl_ = MakeLabel(spec_scr_, 0, "P 0");
        lv_obj_set_pos(spec_peak_lbl_, 96, 20);

        radio_scr_ = MakeScreen();
        radio_lbl_ = MakeLabel(radio_scr_, 0, "RADIO");
        radio_sub_ = MakeLabel(radio_scr_, 26, "TUNING...");

        cur_scr_ = orig_scr_;
        lvgl_port_unlock();
        ESP_LOGI(TAG, "home ui ready");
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

    // ==================== 模式音频开关 ====================
    // 只动 codec 的输入/输出，不碰 AudioService 内部状态机
    // （上一版动 EnableVoiceProcessing 把小智的 TTS 输出搞坏了）。
    void ApplyModeAudio(int m) {
        auto& app = Application::GetInstance();
        auto& as = app.GetAudioService();
        // 切出小智时如果它正在通话/监听，先强行打断回 idle，
        // 否则 AFE 会一直抓着麦克风，频谱拿不到样本、收音机还会被插嘴。
        if (m != MODE_XIAOZHI) {
            auto st = app.GetDeviceState();
            if (st != kDeviceStateIdle && st != kDeviceStateStarting && st != kDeviceStateWifiConfiguring) {
                ESP_LOGW(TAG, "abort xiaozhi state %d before mode %d", (int)st, m);
                app.AbortSpeaking(kAbortReasonNone);
                app.SetDeviceState(kDeviceStateIdle);
            }
        }
        if (m == MODE_RADIO) {
            // 只关唤醒词：喇叭里的声音不会被它自己听见，也就不会插嘴。
            as.EnableWakeWordDetection(false);
            if (codec_ != nullptr) codec_->EnableOutput(true);
        } else if (m == MODE_SPECTRUM) {
            // 频谱必须独占麦克风：AFE 一旦还在读，我们这边就一直超时拿到 0。
            as.EnableWakeWordDetection(false);
            as.EnableVoiceProcessing(false);
            if (codec_ != nullptr) {
                codec_->EnableInput(true);
                codec_->EnableOutput(true);
            }
        } else {
            as.EnableWakeWordDetection(true);
            if (codec_ != nullptr) {
                codec_->EnableInput(true);
                codec_->EnableOutput(true);
            }
        }
        ESP_LOGI(TAG, "mode %d audio ready", m);
    }

    // ==================== 频谱仪 ====================
    void InitSpectrumWindow() {
        for (int i = 0; i < 512; i++) {
            spec_win_[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float)i / 511.0f);
        }
    }

    // 512 点基 2 FFT（原地）
    static void Fft(float* re, float* im, int n) {
        for (int i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                float t = re[i]; re[i] = re[j]; re[j] = t;
                t = im[i]; im[i] = im[j]; im[j] = t;
            }
        }
        for (int len = 2; len <= n; len <<= 1) {
            double ang = -2.0 * M_PI / (double)len;
            double wr = cos(ang), wi = sin(ang);
            for (int i = 0; i < n; i += len) {
                double cr = 1.0, ci = 0.0;
                for (int k = 0; k < len / 2; k++) {
                    int a = i + k, b = a + len / 2;
                    float vr = (float)(re[b] * cr - im[b] * ci);
                    float vi = (float)(re[b] * ci + im[b] * cr);
                    float ur = re[a], ui = im[a];
                    re[a] = ur + vr; im[a] = ui + vi;
                    re[b] = ur - vr; im[b] = ui - vi;
                    double ncr = cr * wr - ci * wi;
                    ci = cr * wi + ci * wr;
                    cr = ncr;
                }
            }
        }
    }

    void DrawSpectrum(const float* h) {
        if (spec_scr_ == nullptr || !lvgl_port_lock(100)) return;
        for (int b = 0; b < 32; b++) {
            int hh = (int)(h[b] + 0.5f);
            if (hh > 56) hh = 56;
            if (hh < 1) hh = 1;
            lv_obj_set_size(spec_bar_[b], 3, (int16_t)hh);
            lv_obj_set_pos(spec_bar_[b], (int16_t)(b * 4), (int16_t)(64 - hh));
        }
        lvgl_port_unlock();
    }

    static void SpecTaskEntry(void* arg) {
        static_cast<JmS3DiyBoard*>(arg)->SpecLoop();
    }

    void SpecLoop() {
        std::vector<int16_t> buf(512);
        bool input_on = false;
        float bars[32] = {};
        float dbs[32] = {};
        int fail_cnt = 0;
        int log_cnt = 0;
        while (true) {
            if (mode_ != MODE_SPECTRUM) {
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }
            if (codec_ == nullptr) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
            if (!input_on) { codec_->EnableInput(true); input_on = true; }
            if (!codec_->input_enabled()) codec_->EnableInput(true);

            if (!codec_->InputData(buf)) {
                if (fail_cnt++ % 50 == 0) ESP_LOGW(TAG, "spectrum: mic read empty");
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            // 去直流：INMP441 有固定偏置，不去掉的话左边几根柱子会被常数能量顶住不动
            float mean = 0.0f;
            for (int i = 0; i < 512; i++) mean += (float)buf[i];
            mean /= 512.0f;
            for (int i = 0; i < 512; i++) {
                spec_re_[i] = ((float)buf[i] - mean) * spec_win_[i];
                spec_im_[i] = 0.0f;
            }
            Fft(spec_re_, spec_im_, 512);
            for (int b = 0; b < 32; b++) {
                int k0 = (int)powf(256.0f, (float)b / 32.0f);
                int k1 = (int)powf(256.0f, (float)(b + 1) / 32.0f);
                if (k0 < 1) k0 = 1;
                if (k1 <= k0) k1 = k0 + 1;
                if (k1 > 255) k1 = 255;
                float m = 0.0f;
                for (int k = k0; k <= k1; k++) {
                    float v = spec_re_[k] * spec_re_[k] + spec_im_[k] * spec_im_[k];
                    if (v > m) m = v;
                }
                float mag = sqrtf(m) / 128.0f / 32768.0f;   // 归一化到 0~1
                dbs[b] = 20.0f * log10f(mag + 1e-6f);
            }
            // 自动增益：跟踪本帧最大分贝，往上立刻跟、往下慢慢落
            float mmax = -120.0f;
            for (int b = 0; b < 32; b++) if (dbs[b] > mmax) mmax = dbs[b];
            if (mmax > gain_top_) gain_top_ = mmax;
            else gain_top_ -= 0.25f;
            if (gain_top_ < -75.0f) gain_top_ = -75.0f;
            float top = gain_top_ - 2.0f;
            float bot = top - 32.0f;
            for (int b = 0; b < 32; b++) {
                float h = (dbs[b] - bot) / (top - bot) * 54.0f;
                if (h < 0.0f) h = 0.0f;
                if (h > 56.0f) h = 56.0f;
                spec_peak_[b] = (h > spec_peak_[b]) ? h : spec_peak_[b] * 0.78f;
                bars[b] = spec_peak_[b];
            }
            DrawSpectrum(bars);
            if (++log_cnt >= 30) {
                log_cnt = 0;
                int peak = 0;
                for (int i = 0; i < 512; i++) {
                    int v = buf[i] < 0 ? -buf[i] : buf[i];
                    if (v > peak) peak = v;
                }
                ESP_LOGI(TAG, "spectrum: peak=%d top=%.0f bar0=%d bar8=%d bar16=%d bar24=%d",
                         peak, gain_top_, (int)bars[0], (int)bars[8], (int)bars[16], (int)bars[24]);
                if (spec_peak_lbl_ != nullptr && lvgl_port_lock(50)) {
                    char txt[24];
                    snprintf(txt, sizeof(txt), "P %d", peak);
                    lv_label_set_text(spec_peak_lbl_, txt);
                    lvgl_port_unlock();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }

    // ==================== 网络收音机 ====================
    static bool ParseUrl(const char* url, char* host, size_t hn, int* port, char* path, size_t pn) {
        if (strncmp(url, "http://", 7) != 0) return false;
        const char* p = url + 7;
        const char* slash = strchr(p, '/');
        if (slash == nullptr) return false;
        size_t hl = (size_t)(slash - p);
        if (hl + 1 >= hn) return false;
        memcpy(host, p, hl);
        host[hl] = '\0';
        *port = 80;
        char* colon = strchr(host, ':');
        if (colon != nullptr) {
            *port = atoi(colon + 1);
            *colon = '\0';
        }
        strncpy(path, slash, pn - 1);
        path[pn - 1] = '\0';
        return true;
    }

    // 一次性抓取 URL 正文（返回需要 free 的缓冲区，长度写 out_len）
    static uint8_t* HttpGet(const char* url, int* out_len, int cap, int timeout_s) {
        *out_len = 0;
        char host[128];
        char path[256];
        int port = 80;
        if (!ParseUrl(url, host, sizeof(host), &port, path, sizeof(path))) {
            ESP_LOGW(TAG, "url not supported: %s", url);
            return nullptr;
        }
        struct addrinfo hints = {};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        struct addrinfo* res = nullptr;
        char port_str[12];
        snprintf(port_str, sizeof(port_str), "%d", port);
        if (getaddrinfo(host, port_str, &hints, &res) != 0 || res == nullptr) {
            ESP_LOGW(TAG, "radio dns fail %s", host);
            return nullptr;
        }
        int sock = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
        if (sock < 0) {
            freeaddrinfo(res);
            return nullptr;
        }
        struct timeval tv = {};
        tv.tv_sec = timeout_s;
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        uint8_t* buf = (uint8_t*)heap_caps_malloc(cap + 2048, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (buf == nullptr) buf = (uint8_t*)malloc(cap + 2048);
        if (buf == nullptr) {
            close(sock);
            freeaddrinfo(res);
            return nullptr;
        }
        int total = 0;
        if (connect(sock, res->ai_addr, res->ai_addrlen) == 0) {
            char req[560];
            int n = snprintf(req, sizeof(req),
                             "GET %s HTTP/1.0\r\nHost: %s\r\nUser-Agent: xiaozhi-radio\r\n"
                             "Accept: */*\r\nConnection: close\r\n\r\n",
                             path, host);
            if (send(sock, req, n, 0) > 0) {
                while (total < cap + 2000) {
                    int r = recv(sock, buf + total, cap + 2000 - total, 0);
                    if (r <= 0) break;
                    total += r;
                }
            }
        }
        close(sock);
        freeaddrinfo(res);

        int hs = -1;
        for (int i = 0; i + 3 < total; i++) {
            if (buf[i] == '\r' && buf[i + 1] == '\n' && buf[i + 2] == '\r' && buf[i + 3] == '\n') {
                hs = i + 4;
                break;
            }
        }
        if (hs < 0 || total <= hs) {
            free(buf);
            return nullptr;
        }
        int body = total - hs;
        memmove(buf, buf + hs, body);
        *out_len = body;
        return buf;
    }

    static void BuildSegUrl(char* out, size_t on, const char* base, const char* name) {
        const char* slash = strrchr(base, '/');
        size_t keep = (slash != nullptr) ? (size_t)(slash - base + 1) : 0;
        if (keep >= on) keep = on - 1;
        memcpy(out, base, keep);
        out[keep] = '\0';
        strncat(out, name, on - keep - 1);
    }

    // 从 PAT/PMT 里找 AAC 音频 PID（只处理单包节，够用）
    static int FindAudioPid(const uint8_t* d, int len) {
        int pmt_pid = -1;
        for (int i = 0; i + 188 <= len; i += 188) {
            if (d[i] != 0x47) continue;
            int pid = ((d[i + 1] & 0x1f) << 8) | d[i + 2];
            if (pid != 0) continue;
            int afc = (d[i + 3] >> 4) & 3;
            int off = i + 4;
            if (afc & 2) off = i + 5 + d[i + 4];
            if (!(afc & 1)) continue;
            if (!((d[i + 1] >> 6) & 1)) continue;
            const uint8_t* sec = d + off + 1 + d[off];
            int sl = ((sec[1] & 0x0f) << 8) | sec[2];
            if (sl < 12) continue;
            for (int k = 8; k + 3 < 3 + sl - 4; k += 4) {
                int prog = (sec[k] << 8) | sec[k + 1];
                if (prog == 0) continue;
                pmt_pid = ((sec[k + 2] & 0x1f) << 8) | sec[k + 3];
                break;
            }
            break;
        }
        if (pmt_pid < 0) return -1;
        for (int i = 0; i + 188 <= len; i += 188) {
            if (d[i] != 0x47) continue;
            int pid = ((d[i + 1] & 0x1f) << 8) | d[i + 2];
            if (pid != pmt_pid) continue;
            int afc = (d[i + 3] >> 4) & 3;
            int off = i + 4;
            if (afc & 2) off = i + 5 + d[i + 4];
            if (!(afc & 1)) continue;
            if (!((d[i + 1] >> 6) & 1)) continue;
            const uint8_t* sec = d + off + 1 + d[off];
            int sl = ((sec[1] & 0x0f) << 8) | sec[2];
            if (sl < 16) continue;
            int pil = ((sec[10] & 0x0f) << 8) | sec[11];
            int end = 3 + sl - 4;
            for (int k = 12 + pil; k + 4 < end; k += 5) {
                int st = sec[k];
                int ep = ((sec[k + 1] & 0x1f) << 8) | sec[k + 2];
                if (st == 0x0f || st == 0x11 || st == 0x03) return ep;
            }
        }
        return -1;
    }

    // TS → 裸 ADTS/AAC 码流
    static void TsToAdts(const uint8_t* d, int len, int pid, std::vector<uint8_t>& out) {
        out.clear();
        out.reserve((size_t)len);
        for (int i = 0; i + 188 <= len; i += 188) {
            if (d[i] != 0x47) continue;
            int p = ((d[i + 1] & 0x1f) << 8) | d[i + 2];
            if (p != pid) continue;
            int afc = (d[i + 3] >> 4) & 3;
            int off = i + 4;
            if (afc & 2) off = i + 5 + d[i + 4];
            if (!(afc & 1)) continue;
            if (off >= i + 188) continue;
            const uint8_t* pl = d + off;
            int plen = i + 188 - off;
            int pusi = (d[i + 1] >> 6) & 1;
            if (pusi) {
                if (plen < 9) continue;
                if (pl[0] != 0 || pl[1] != 0 || pl[2] != 1) continue;
                int hl = 9 + (((pl[8] << 8) | pl[9]));
                if (hl >= plen) continue;
                pl += hl;
                plen -= hl;
            }
            out.insert(out.end(), pl, pl + plen);
        }
    }

    void RadioLabel(const char* sub) {
        if (radio_sub_ == nullptr || !lvgl_port_lock(100)) return;
        lv_label_set_text(radio_sub_, sub);
        lv_obj_invalidate(radio_scr_);
        lvgl_port_unlock();
    }

    void PlaySegment(Seg* s) {
        int pid = FindAudioPid(s->data, s->len);
        if (pid < 0) {
            ESP_LOGW(TAG, "radio: no audio pid");
            return;
        }
        std::vector<uint8_t> adts;
        TsToAdts(s->data, s->len, pid, adts);
        int pos = 0;
        int frames = 0;
        std::vector<int16_t> pcm(4096);
        std::vector<int16_t> mono;
        const int out_rate = (codec_ != nullptr) ? codec_->output_sample_rate() : 24000;
        while (pos + 7 < (int)adts.size()) {
            if (adts[pos] != 0xFF || (adts[pos + 1] & 0xF6) != 0xF0) { pos++; continue; }
            int fl = ((adts[pos + 3] & 0x03) << 11) | (adts[pos + 4] << 3) | (adts[pos + 5] >> 5);
            int sfi = (adts[pos + 2] >> 2) & 0x0f;
            if (fl < 7 || fl > 8191 || sfi >= 13 || pos + fl > (int)adts.size()) { pos++; continue; }

            esp_audio_dec_in_raw_t raw = {};
            raw.buffer = &adts[pos];
            raw.len = (uint32_t)fl;
            raw.consumed = 0;
            raw.frame_recover = ESP_AUDIO_DEC_RECOVERY_NONE;
            esp_audio_dec_out_frame_t out = {};
            out.buffer = (uint8_t*)pcm.data();
            out.len = (uint32_t)(pcm.size() * sizeof(int16_t));
            out.needed_size = 0;
            out.decoded_size = 0;
            esp_audio_dec_info_t info = {};
            if (aac_dec_ == nullptr) {
                if (esp_aac_dec_open(nullptr, 0, &aac_dec_) != ESP_AUDIO_ERR_OK) {
                    ESP_LOGE(TAG, "aac open failed");
                    return;
                }
            }
            auto ret = esp_aac_dec_decode(aac_dec_, &raw, &out, &info);
            if (ret == ESP_AUDIO_ERR_BUFF_NOT_ENOUGH && out.needed_size > 0) {
                pcm.resize(out.needed_size / sizeof(int16_t) + 16);
                pos += (raw.consumed > 0) ? (int)raw.consumed : fl;
                continue;
            }
            pos += (raw.consumed > 0) ? (int)raw.consumed : fl;
            if (ret != ESP_AUDIO_ERR_OK || out.decoded_size == 0) continue;

            int ch = info.channel > 0 ? info.channel : 1;
            int rate = info.sample_rate > 0 ? info.sample_rate : 48000;
            int n = (int)(out.decoded_size / sizeof(int16_t));
            int nframe = n / ch;
            mono.resize(nframe);
            if (ch == 1) {
                memcpy(mono.data(), pcm.data(), (size_t)nframe * sizeof(int16_t));
            } else {
                for (int i = 0; i < nframe; i++) {
                    int acc = 0;
                    for (int c = 0; c < ch; c++) acc += pcm[i * ch + c];
                    mono[i] = (int16_t)(acc / ch);
                }
            }

            if (!codec_->output_enabled()) {
                codec_->EnableOutput(true);
                ESP_LOGW(TAG, "radio: output was off, reopened");
            }
            if (rate != (uint32_t)out_rate) {
                if (resampler_ == nullptr || res_in_rate_ != (uint32_t)rate) {
                    if (resampler_ != nullptr) {
                        esp_ae_rate_cvt_close((esp_ae_rate_cvt_handle_t)resampler_);
                        resampler_ = nullptr;
                    }
                    esp_ae_rate_cvt_cfg_t cfg = {};
                    cfg.src_rate = (uint32_t)rate;
                    cfg.dest_rate = (uint32_t)out_rate;
                    cfg.channel = 1;
                    cfg.bits_per_sample = ESP_AUDIO_BIT16;
                    cfg.complexity = 2;
                    cfg.perf_type = ESP_AE_RATE_CVT_PERF_TYPE_SPEED;
                    esp_ae_rate_cvt_handle_t rh = nullptr;
                    esp_ae_rate_cvt_open(&cfg, &rh);
                    resampler_ = (void*)rh;
                    if (resampler_ == nullptr) {
                        ESP_LOGE(TAG, "resampler open failed");
                        continue;
                    }
                    res_in_rate_ = (uint32_t)rate;
                }
                uint32_t need = 0;
                esp_ae_rate_cvt_get_max_out_sample_num((esp_ae_rate_cvt_handle_t)resampler_, mono.size(), &need);
                if (need == 0) need = mono.size() / 2 + 64;
                std::vector<int16_t> rs(need);
                uint32_t actual = need;
                esp_ae_rate_cvt_process((esp_ae_rate_cvt_handle_t)resampler_,
                                        (esp_ae_sample_t)mono.data(), mono.size(),
                                        (esp_ae_sample_t)rs.data(), &actual);
                rs.resize(actual);
                if (!rs.empty()) codec_->OutputData(rs);
            } else {
                codec_->OutputData(mono);
            }
            frames++;
        }
        ESP_LOGI(TAG, "radio: seg %d bytes pid=%d frames=%d", s->len, pid, frames);
    }

    static void RadioProducerEntry(void* arg) {
        static_cast<JmS3DiyBoard*>(arg)->RadioProducerLoop();
    }

    void RadioProducerLoop() {
        char last[96] = "";
        while (radio_run_) {
            if (radio_retune_) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }   // 换台时让位
            int plen = 0;
            uint8_t* pl = HttpGet(RADIO_URLS[radio_idx_], &plen, 16384, 6);
            if (pl == nullptr) {
                if (radio_q_ != nullptr && uxQueueSpacesAvailable((QueueHandle_t)radio_q_) > 0) {
                    // 只在前台没有缓冲时才提示，避免刷屏
                }
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            typedef char NameBuf[96];
            NameBuf* names = (NameBuf*)malloc(12 * sizeof(NameBuf));
            if (names == nullptr) { free(pl); vTaskDelay(pdMS_TO_TICKS(300)); continue; }
            int n = 0;
            int i = 0;
            while (i < plen && n < 12) {
                int j = i;
                while (j < plen && pl[j] != '\n') j++;
                int len = j - i;
                if (len > 3 && pl[i] != '#') {
                    char line[96];
                    int cp = len < 95 ? len : 95;
                    memcpy(line, pl + i, cp);
                    line[cp] = '\0';
                    if (cp > 0 && line[cp - 1] == '\r') line[cp - 1] = '\0';
                    int l2 = (int)strlen(line);
                    if (l2 > 3 && strcmp(line + l2 - 3, ".ts") == 0) {
                        strncpy(names[n], line, sizeof(names[n]) - 1);
                        names[n][sizeof(names[n]) - 1] = '\0';
                        n++;
                    }
                }
                i = j + 1;
            }
            free(pl);
            if (n == 0) { free(names); vTaskDelay(pdMS_TO_TICKS(500)); continue; }

            // 找到上次已入队的位置，之后的全是新分段，一次预取多段填满队列
            int start = 0;
            if (last[0] != '\0') {
                for (int k = 0; k < n; k++) {
                    if (strcmp(names[k], last) == 0) { start = k + 1; break; }
                }
            }
            bool got_any = false;
            for (int k = start; k < n; k++) {
                if (radio_q_ == nullptr) break;
                if (uxQueueSpacesAvailable((QueueHandle_t)radio_q_) < 2) break;   // 留余量给播放侧
                char seg_url[160];
                BuildSegUrl(seg_url, sizeof(seg_url), RADIO_URLS[radio_idx_], names[k]);
                int slen = 0;
                uint8_t* data = HttpGet(seg_url, &slen, 700 * 1024, 12);
                if (data == nullptr || slen < 1000) {
                    if (data != nullptr) free(data);
                    break;
                }
                Seg* s2 = (Seg*)malloc(sizeof(Seg));
                if (s2 == nullptr) { free(data); break; }
                s2->data = data;
                s2->len = slen;
                if (xQueueSend((QueueHandle_t)radio_q_, &s2, pdMS_TO_TICKS(2000)) != pdTRUE) {
                    free(data);
                    free(s2);
                    break;
                }
                strncpy(last, names[k], sizeof(last) - 1);
                last[sizeof(last) - 1] = '\0';
                got_any = true;
                ESP_LOGI(TAG, "radio: queued %s (%d bytes, free=%d)", names[k], slen,
                         (int)uxQueueSpacesAvailable((QueueHandle_t)radio_q_));
            }
            free(names);
            vTaskDelay(pdMS_TO_TICKS(got_any ? 120 : 250));
        }
        vTaskDelete(nullptr);
    }

    static void RadioTaskEntry(void* arg) {
        static_cast<JmS3DiyBoard*>(arg)->RadioLoop();
    }

    void RadioLoop() {
        bool inited = false;
        while (true) {
            if (mode_ != MODE_RADIO) {
                if (inited) {
                    radio_run_ = false;
                    vTaskDelay(pdMS_TO_TICKS(300));
                    Seg* drop = nullptr;
                    while (xQueueReceive((QueueHandle_t)radio_q_, &drop, 0) == pdTRUE) {
                        if (drop != nullptr) { free(drop->data); free(drop); }
                    }
                    if (aac_dec_ != nullptr) { esp_aac_dec_close(aac_dec_); aac_dec_ = nullptr; }
                    if (resampler_ != nullptr) {
                        esp_ae_rate_cvt_close((esp_ae_rate_cvt_handle_t)resampler_);
                        resampler_ = nullptr;
                    }
                    res_in_rate_ = 0;
                    inited = false;
                    ESP_LOGI(TAG, "radio stopped");
                }
                vTaskDelay(pdMS_TO_TICKS(300));
                continue;
            }
            if (inited && radio_retune_) {
                radio_retune_ = false;
                radio_run_ = false;
                vTaskDelay(pdMS_TO_TICKS(400));
                Seg* drop = nullptr;
                while (xQueueReceive((QueueHandle_t)radio_q_, &drop, 0) == pdTRUE) {
                    if (drop != nullptr) { free(drop->data); free(drop); }
                }
                if (aac_dec_ != nullptr) { esp_aac_dec_close(aac_dec_); aac_dec_ = nullptr; }
                if (resampler_ != nullptr) {
                    esp_ae_rate_cvt_close((esp_ae_rate_cvt_handle_t)resampler_);
                    resampler_ = nullptr;
                }
                res_in_rate_ = 0;
                inited = false;
                ESP_LOGI(TAG, "retune -> %s", RADIO_NAMES[radio_idx_]);
            }
            if (!inited) {
                if (codec_ == nullptr) { vTaskDelay(pdMS_TO_TICKS(300)); continue; }
                codec_->EnableOutput(true);
                if (radio_q_ == nullptr) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
                radio_run_ = true;
                RadioLabel("TUNING...");
                xTaskCreate(RadioProducerEntry, "radio_fetch", 8192, this, 4, nullptr);
                inited = true;
                ESP_LOGI(TAG, "radio started: %s", RADIO_NAMES[radio_idx_]);
                RadioLabel(RADIO_NAMES[radio_idx_]);
            }
            Seg* s = nullptr;
            if (xQueueReceive((QueueHandle_t)radio_q_, &s, pdMS_TO_TICKS(500)) != pdTRUE) continue;
            if (s == nullptr) continue;
            RadioLabel("PLAYING");
            PlaySegment(s);
            free(s->data);
            free(s);
        }
    }

    // ==================== 页面调度 ====================
    void UiTick() {
        int m = mode_;
        if (m != audio_mode_) {
            audio_mode_ = m;
            ApplyModeAudio(m);
        }
        auto state = Application::GetInstance().GetDeviceState();
        bool ui_ready = (display_ != nullptr) && display_->IsSetupUICalled();

        lv_obj_t* want = orig_scr_;
        if (ui_ready && orig_scr_ != nullptr) {
            if (m == MODE_RADIO) {
                want = radio_scr_;
            } else if (m == MODE_SPECTRUM) {
                want = spec_scr_;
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
            if (mode_ == MODE_RADIO) {          // 收音机模式：BOOT 键 = 换台
                radio_idx_ = (radio_idx_ + 1) % 3;
                radio_retune_ = true;
                ESP_LOGI(TAG, "next station -> %s", RADIO_NAMES[radio_idx_]);
                return;
            }
            app.ToggleChatState();
        });
    }

public:
    JmS3DiyBoard() : boot_button_(BOOT_BUTTON_GPIO) {
        codec_ = GetAudioCodec();
        InitializeDisplaySpi();
        InitUi();
        InitializeModeSwitch();
        xTaskCreate(ModePollTask, "mode_poll", 3072, this, 3, nullptr);
        xTaskCreate(UiTask, "home_ui", 8192, this, 2, nullptr);
        radio_q_ = xQueueCreate(4, sizeof(Seg*));
        InitSpectrumWindow();
        xTaskCreate(SpecTaskEntry, "spectrum", 8192, this, 4, nullptr);
        xTaskCreate(RadioTaskEntry, "radio", 8192, this, 4, nullptr);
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
