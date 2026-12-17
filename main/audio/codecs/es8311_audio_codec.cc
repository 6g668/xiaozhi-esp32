#include "es8311_audio_codec.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "Es8311AudioCodec"

Es8311AudioCodec::Es8311AudioCodec(void* i2c_master_handle, i2c_port_t i2c_port, int input_sample_rate, int output_sample_rate,
    gpio_num_t mclk, gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout, gpio_num_t din,
    gpio_num_t pa_pin, uint8_t es8311_addr, bool use_mclk, bool pa_inverted) {
    duplex_ = true; // 是否双工
    // 单麦 + ES8311 内部数字回采：把 DACL 播放信号作为参考通道送给 AEC，实现设备端回声消除（打断）。
    // ES8311 0x44=0x48 时 I2S 左槽(L)=DACL 播放参考、右槽(R)=ADC 麦克风。
    input_reference_ = true; // 是否使用参考输入，实现回声消除
    input_channels_ = 2; // 输入通道数：1 麦 + 1 参考（交织）
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;
    pa_pin_ = pa_pin;
    pa_inverted_ = pa_inverted;
    input_gain_ = 30;

    assert(input_sample_rate_ == output_sample_rate_);
    CreateDuplexChannels(mclk, bclk, ws, dout, din);

    // Do initialize of related interface: data_if, ctrl_if and gpio_if
    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = I2S_NUM_0,
        .rx_handle = rx_handle_,
        .tx_handle = tx_handle_,
    };
    data_if_ = audio_codec_new_i2s_data(&i2s_cfg);
    assert(data_if_ != NULL);

    // Output
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = i2c_port,
        .addr = es8311_addr,
        .bus_handle = i2c_master_handle,
    };
    ctrl_if_ = audio_codec_new_i2c_ctrl(&i2c_cfg);
    assert(ctrl_if_ != NULL);
    ResetCodec();

    gpio_if_ = audio_codec_new_gpio();
    assert(gpio_if_ != NULL);

    es8311_codec_cfg_t es8311_cfg = {};
    es8311_cfg.ctrl_if = ctrl_if_;
    es8311_cfg.gpio_if = gpio_if_;
    es8311_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH;
    es8311_cfg.pa_pin = pa_pin;
    es8311_cfg.use_mclk = use_mclk;
    es8311_cfg.hw_gain.pa_voltage = 5.0;
    es8311_cfg.hw_gain.codec_dac_voltage = 3.3;
    es8311_cfg.pa_reverted = pa_inverted_;
    codec_if_ = es8311_codec_new(&es8311_cfg);

    if (codec_if_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create Es8311AudioCodec");
        return;
    }

    // 关键：输入/输出拆成两个独立设备句柄（与 es8388 方案一致）。
    // 播放保持单声道(channel=1)，仅录音用 2 声道(麦+回采)，避免播放缓冲按 2 声道解释而崩溃。
    esp_codec_dev_cfg_t outdev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = codec_if_,
        .data_if = data_if_,
    };
    output_dev_ = esp_codec_dev_new(&outdev_cfg);
    assert(output_dev_ != NULL);

    esp_codec_dev_cfg_t indev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN,
        .codec_if = codec_if_,
        .data_if = data_if_,
    };
    input_dev_ = esp_codec_dev_new(&indev_cfg);
    assert(input_dev_ != NULL);

    esp_codec_set_disable_when_closed(output_dev_, false);
    esp_codec_set_disable_when_closed(input_dev_, false);

    ESP_LOGI(TAG, "Es8311AudioCodec initialized (split in/out, ref input)");
}

void Es8311AudioCodec::ResetCodec() {
    // Hold the ES8311 digital blocks in reset for several milliseconds, as
    // recommended by the initialization guide. Normal codec initialization
    // releases the reset and starts the state machine.
    uint8_t reset_value = 0x1F;
    ESP_ERROR_CHECK_WITHOUT_ABORT(static_cast<esp_err_t>(
        ctrl_if_->write_reg(ctrl_if_, 0x00, 1, &reset_value, 1)));
    vTaskDelay(pdMS_TO_TICKS(5));
    ESP_LOGI(TAG, "ES8311 software reset complete");
}

Es8311AudioCodec::~Es8311AudioCodec() {
    if (output_dev_ != nullptr) {
        esp_codec_dev_close(output_dev_);
        esp_codec_dev_delete(output_dev_);
        output_dev_ = nullptr;
    }
    if (input_dev_ != nullptr) {
        esp_codec_dev_close(input_dev_);
        esp_codec_dev_delete(input_dev_);
        input_dev_ = nullptr;
    }

    audio_codec_delete_codec_if(codec_if_);
    audio_codec_delete_ctrl_if(ctrl_if_);
    audio_codec_delete_gpio_if(gpio_if_);
    audio_codec_delete_data_if(data_if_);
}

void Es8311AudioCodec::CreateDuplexChannels(gpio_num_t mclk, gpio_num_t bclk, gpio_num_t ws, gpio_num_t dout, gpio_num_t din) {
    assert(input_sample_rate_ == output_sample_rate_);

    i2s_chan_config_t chan_cfg = {
        .id = I2S_NUM_0,
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
        .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
        .auto_clear_after_cb = true,
        .auto_clear_before_cb = false,
        .intr_priority = 0,
    };
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle_, &rx_handle_));

    i2s_std_config_t std_cfg = {
        .clk_cfg = {
            .sample_rate_hz = (uint32_t)output_sample_rate_,
            .clk_src = I2S_CLK_SRC_DEFAULT,
#if SOC_I2S_HW_VERSION_2
            .ext_clk_freq_hz = 0,
#endif
            .mclk_multiple = I2S_MCLK_MULTIPLE_256,
        },
        .slot_cfg = {
            .data_bit_width = I2S_DATA_BIT_WIDTH_16BIT,
            .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
            .slot_mode = I2S_SLOT_MODE_STEREO,
            .slot_mask = I2S_STD_SLOT_BOTH,
            .ws_width = I2S_DATA_BIT_WIDTH_16BIT,
            .ws_pol = false,
            .bit_shift = true,
#if SOC_I2S_HW_VERSION_2
            .left_align = true,
            .big_endian = false,
            .bit_order_lsb = false
#endif
        },
        .gpio_cfg = {
            .mclk = mclk,
            .bclk = bclk,
            .ws = ws,
            .dout = dout,
            .din = din,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_handle_, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle_));
    ESP_LOGI(TAG, "Duplex channels created");
}

void Es8311AudioCodec::SetOutputVolume(int volume) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (output_dev_ != nullptr) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_codec_dev_set_out_vol(output_dev_, volume));
    }
    AudioCodec::SetOutputVolume(volume);
}

void Es8311AudioCodec::EnableInput(bool enable) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (codec_if_ == nullptr || input_dev_ == nullptr) {
        return;
    }
    if (enable == input_enabled_) {
        return;
    }
    if (enable) {
        esp_codec_dev_sample_info_t fs = {
            .bits_per_sample = 16,
            .channel = (uint8_t)input_channels_,
            .channel_mask = ESP_CODEC_DEV_MAKE_CHANNEL_MASK(0),
            .sample_rate = (uint32_t)input_sample_rate_,
            .mclk_multiple = 0,
        };
        if (input_reference_) {
            fs.channel_mask |= ESP_CODEC_DEV_MAKE_CHANNEL_MASK(1);
        }
        if (esp_codec_dev_open(input_dev_, &fs) != ESP_CODEC_DEV_OK) {
            ESP_LOGE(TAG, "Failed to open input device");
            return;
        }
        if (input_reference_) {
            // esp_codec_dev 的 es8311_open 默认把 0x44 写成 0x58（ADCDAT_SEL=ADCL+DACR），
            // 必须在 open 返回之后用 ctrl_if 覆盖为 0x48（L=DACL loopback 播放参考，R=ADC 麦）。
            uint8_t reg44 = 0x48;
            if (ctrl_if_->write_reg(ctrl_if_, 0x44, 1, &reg44, 1) != 0) {
                ESP_LOGW(TAG, "Failed to set ES8311 reg0x44=0x48, AEC reference may be wrong");
            } else {
                ESP_LOGI(TAG, "ES8311 reg0x44 set to 0x48 (DACL ref + ADC mic) for device AEC");
            }
        }
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_codec_dev_set_in_gain(input_dev_, input_gain_));
    } else {
        esp_codec_dev_close(input_dev_);
    }
    AudioCodec::EnableInput(enable);
}

void Es8311AudioCodec::EnableOutput(bool enable) {
    std::lock_guard<std::mutex> lock(data_if_mutex_);
    if (codec_if_ == nullptr || output_dev_ == nullptr) {
        return;
    }
    if (enable == output_enabled_) {
        return;
    }
    if (enable) {
        if (!output_device_opened_) {
            esp_codec_dev_sample_info_t fs = {
                .bits_per_sample = 16,
                .channel = 1,   // 播放单声道
                .channel_mask = 0,
                .sample_rate = (uint32_t)output_sample_rate_,
                .mclk_multiple = 0,
            };
            if (esp_codec_dev_open(output_dev_, &fs) != ESP_CODEC_DEV_OK) {
                ESP_LOGE(TAG, "Failed to open output device");
                return;
            }
            output_device_opened_ = true;
        }
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_codec_dev_set_out_vol(output_dev_, output_volume_));
    } else if (output_device_opened_) {
        esp_codec_dev_close(output_dev_);
        output_device_opened_ = false;
    }

    if (pa_pin_ != GPIO_NUM_NC) {
        int level = enable ? 1 : 0;
        gpio_set_level(pa_pin_, pa_inverted_ ? !level : level);
    }
    AudioCodec::EnableOutput(enable);
}

int Es8311AudioCodec::Read(int16_t* dest, int samples) {
    if (input_enabled_ && input_dev_ != nullptr) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_codec_dev_read(input_dev_, (void*)dest, samples * sizeof(int16_t)));
        // ES8311 0x44=0x48 原始交织为 [参考(L), 麦(R)]，而 AFE input_format="MR" 要求 [麦, 参考]。
        // samples 是 int16 总数（每帧 2 个），这里把每帧的两个槽位交换：ref,mic -> mic,ref。
        if (input_reference_ && input_channels_ == 2) {
            int frames = samples / 2;
            for (int i = 0; i < frames; ++i) {
                int16_t ref = dest[2 * i];       // 左槽：DACL 播放参考
                int16_t mic = dest[2 * i + 1];    // 右槽：ADC 麦克风
                dest[2 * i] = mic;                // AFE 第 1 通道 = 麦
                dest[2 * i + 1] = ref;            // AFE 第 2 通道 = 参考
            }
        }
    }
    return samples;
}

int Es8311AudioCodec::Write(const int16_t* data, int samples) {
    if (output_enabled_ && output_dev_ != nullptr) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_codec_dev_write(output_dev_, (void*)data, samples * sizeof(int16_t)));
    }
    return samples;
}
