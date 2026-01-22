#include "esp_idf_version.h"

#include "driver/i2s_std.h"
#include "driver/i2s_tdm.h"
#include "soc/soc_caps.h"

#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"

#include "driver/i2c_master.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_heap_caps.h"
#include "bsp_i2c.h"
#include "esp_log.h"
#include <math.h>
#include <stdint.h>

#define USE_IDF_I2C_MASTER

#define I2S_MCK_PIN 44  // MCLK 引脚
#define I2S_BCK_PIN 13  // BCLK 引脚
#define I2S_LRCK_PIN 15 // LRCLK 引脚
#define I2S_DOUT_PIN 16 // 数据输出（录制）
#define I2S_DIN_PIN 14  // 数据输入（播放）

i2s_chan_handle_t tx_handle = NULL;
i2s_chan_handle_t rx_handle = NULL;
esp_codec_dev_handle_t output_dev = NULL;
esp_codec_dev_handle_t input_dev = NULL;
static bool es8311_initialized = false;
static TaskHandle_t alarm_task_handle = NULL; // 警報播放任務句柄
static bool alarm_playing = false; // 警報播放狀態

static esp_err_t es8311_i2s_init(void)
{
    esp_err_t esp_err;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    i2s_std_config_t std_cfg = {};
    std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    std_cfg.clk_cfg.sample_rate_hz = 16000;
    std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_DEFAULT;

    std_cfg.slot_cfg.data_bit_width = 16;
    std_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO;
    std_cfg.slot_cfg.slot_mode = I2S_SLOT_MODE_STEREO;
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_BOTH;
    std_cfg.slot_cfg.ws_width = 16;
    std_cfg.slot_cfg.ws_pol = false;
    std_cfg.slot_cfg.bit_shift = true;
    std_cfg.slot_cfg.left_align = true;
    std_cfg.slot_cfg.big_endian = false;
    std_cfg.slot_cfg.bit_order_lsb = false;

    std_cfg.gpio_cfg.mclk = (gpio_num_t)I2S_MCK_PIN;
    std_cfg.gpio_cfg.bclk = (gpio_num_t)I2S_BCK_PIN;
    std_cfg.gpio_cfg.ws = (gpio_num_t)I2S_LRCK_PIN;
    std_cfg.gpio_cfg.dout = (gpio_num_t)I2S_DOUT_PIN;
    std_cfg.gpio_cfg.din = (gpio_num_t)I2S_DIN_PIN;

    esp_err = i2s_new_channel(&chan_cfg, &tx_handle, &rx_handle);
    if (esp_err != ESP_OK) return esp_err;

    esp_err = i2s_channel_init_std_mode(tx_handle, &std_cfg);
    if (esp_err != ESP_OK) return esp_err;

    esp_err = i2s_channel_init_std_mode(rx_handle, &std_cfg);
    if (esp_err != ESP_OK) return esp_err;
    
    // For tx master using duplex mode
    i2s_channel_enable(tx_handle);
    i2s_channel_enable(rx_handle);

    return esp_err;
}

void bsp_es8311_init(i2c_master_bus_handle_t bus_handle)
{
    if (es8311_initialized) {
        return;
    }
    
    esp_err_t err = es8311_i2s_init();
    if (err != ESP_OK) {
        ESP_LOGE("bsp_es8311", "Failed to initialize I2S: %s", esp_err_to_name(err));
        return;
    }
    
    audio_codec_i2s_cfg_t i2s_cfg = {
        .rx_handle = rx_handle,
        .tx_handle = tx_handle,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);

    static audio_codec_i2c_cfg_t i2c_cfg = {};
    i2c_cfg.addr = ES8311_CODEC_DEFAULT_ADDR;
    i2c_cfg.bus_handle = bus_handle;

    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);

    const audio_codec_gpio_if_t *gpio_if = audio_codec_new_gpio();
    // New output codec interface
    es8311_codec_cfg_t es8311_cfg = {};
    es8311_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH;
    es8311_cfg.ctrl_if = ctrl_if;
    es8311_cfg.gpio_if = gpio_if;
    es8311_cfg.pa_pin = GPIO_NUM_NC;
    es8311_cfg.use_mclk = true;
    es8311_cfg.hw_gain.pa_voltage = 5.0;
    es8311_cfg.hw_gain.codec_dac_voltage = 3.3;

    const audio_codec_if_t *codec_if = es8311_codec_new(&es8311_cfg);

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = codec_if,
        .data_if = data_if,
    };
    output_dev = esp_codec_dev_new(&dev_cfg);
    if (output_dev == NULL) {
        ESP_LOGE("bsp_es8311", "Failed to create output codec device");
        return;
    }

    dev_cfg.dev_type = ESP_CODEC_DEV_TYPE_IN;
    input_dev = esp_codec_dev_new(&dev_cfg);
    if (input_dev == NULL) {
        ESP_LOGE("bsp_es8311", "Failed to create input codec device");
        return;
    }
    
    esp_codec_set_disable_when_closed(output_dev, false);
    esp_codec_set_disable_when_closed(input_dev, false);

    esp_codec_dev_sample_info_t fs = {};
    fs.sample_rate = 48000;
    fs.channel = 1;
    fs.bits_per_sample = 16;
    fs.channel_mask = 0;
    fs.mclk_multiple = 0;

    esp_codec_dev_open(output_dev, &fs);
    esp_codec_dev_open(input_dev, &fs);
    
    es8311_initialized = true;
    ESP_LOGI("bsp_es8311", "ES8311 initialized successfully");
}

void bsp_es8311_recording(uint8_t *data, size_t limit_size)
{
    if (!es8311_initialized || input_dev == NULL) {
        return;
    }
    
    int err = 0;
    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_in_gain(input_dev, 40.0);
        bsp_i2c_unlock();
    }
    err = esp_codec_dev_read(input_dev, data, limit_size);
    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_in_gain(input_dev, 0.0);
        bsp_i2c_unlock();
    }

    if (err == ESP_CODEC_DEV_OK)
        ESP_LOGI("bsp_es8311", "Read %d bytes", limit_size);
    else
        ESP_LOGE("bsp_es8311", "Read error %d", err);
}

void bsp_es8311_playing(uint8_t *data, size_t limit_size)
{
    if (!es8311_initialized || output_dev == NULL) {
        return;
    }
    
    int err = 0;
    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_out_vol(output_dev, 70.0);
        bsp_i2c_unlock();
    }
    err = esp_codec_dev_write(output_dev, data, limit_size);
    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_out_vol(output_dev, 0.0);
        bsp_i2c_unlock();
    }
    if (err == ESP_CODEC_DEV_OK)
        ESP_LOGI("bsp_es8311", "Write %d bytes", limit_size);
    else
        ESP_LOGE("bsp_es8311", "Write error %d", err);
}

// 警報播放任務（輕量級，帶間隔防止speaker過熱，古式BEEP音，官方安全功率）
static void alarm_play_task(void *pvParameters)
{
    if (!es8311_initialized || output_dev == NULL) {
        ESP_LOGW("bsp_es8311", "ES8311 not initialized, cannot play alarm");
        alarm_task_handle = NULL;
        alarm_playing = false;
        vTaskDelete(NULL);
        return;
    }
    
    // 生成短音頻片段（0.3秒，古式BEEP音 - 方波）
    const int sample_rate = 48000;
    const float beep_duration = 0.3f; // 每次蜂鳴0.3秒（更短，防止過熱）
    const float silence_duration = 0.2f; // 間隔0.2秒（防止過熱）
    const int base_frequency = 800; // 基礎頻率800Hz（高頻但安全）
    const int frequency_variation = 150; // 頻率抖動範圍±150Hz
    const int beep_samples = (int)(sample_rate * beep_duration);
    const int beep_buffer_size = beep_samples * 2; // 16-bit = 2 bytes per sample
    
    // 生成古式BEEP音頻片段（方波，更高效）
    uint8_t *beep_data = (uint8_t *)heap_caps_malloc(beep_buffer_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (beep_data == NULL) {
        ESP_LOGE("bsp_es8311", "Failed to allocate memory for alarm beep");
        alarm_task_handle = NULL;
        alarm_playing = false;
        vTaskDelete(NULL);
        return;
    }
    
    // 播放30秒（帶間隔）
    const int total_duration_sec = 30;
    int elapsed_sec = 0;
    int beep_count = 0;
    
    ESP_LOGI("bsp_es8311", "Starting classic BEEP alarm playback (safe power, max volume)");
    
    // 設置官方安全功率下的最大音量（參考項目使用70.0，我們使用75.0作為安全最大值）
    const float safe_max_volume = 75.0f; // 官方安全功率下的最大音量
    
    if (bsp_i2c_lock(0)) {
        esp_codec_dev_set_out_vol(output_dev, safe_max_volume);
        bsp_i2c_unlock();
    }
    
    while (alarm_playing && elapsed_sec < total_duration_sec) {
        // 生成現代音效BEEP音（方波基礎 + 現代音效處理）
        int16_t *samples_ptr = (int16_t *)beep_data;
        for (int i = 0; i < beep_samples; i++) {
            double t = (double)i / sample_rate;
            double sample_pos = (double)i / beep_samples; // 0.0 到 1.0
            
            // 1. 頻率抖動（顫音效果）- 在基礎頻率±150Hz範圍內變化
            double vibrato = sin(2.0 * M_PI * 8.0 * t); // 8Hz的顫音速度
            int current_freq = base_frequency + (int)(frequency_variation * vibrato);
            
            // 2. 包絡（Envelope）- 淡入淡出效果，防止爆音
            double envelope;
            if (sample_pos < 0.1) {
                // 淡入（前10%）
                envelope = sample_pos / 0.1;
            } else if (sample_pos > 0.9) {
                // 淡出（後10%）
                envelope = (1.0 - sample_pos) / 0.1;
            } else {
                // 中間保持最大音量
                envelope = 1.0;
            }
            
            // 3. 生成方波（古式BEEP音基礎）
            double phase = fmod(2.0 * M_PI * current_freq * t, 2.0 * M_PI);
            double square_wave;
            if (phase < M_PI) {
                square_wave = 1.0; // 方波正半週期
            } else {
                square_wave = -1.0; // 方波負半週期
            }
            
            // 4. 添加諧波（Harmonics）- 現代音效晶片特性
            // 添加三次諧波（3倍頻）和五次諧波（5倍頻），增強音質
            double harmonic3 = sin(2.0 * M_PI * current_freq * 3.0 * t) * 0.15; // 15%強度
            double harmonic5 = sin(2.0 * M_PI * current_freq * 5.0 * t) * 0.1;   // 10%強度
            
            // 5. 音調彎曲（Pitch Bend）- 在每個蜂鳴開始時有輕微的音調上升
            double pitch_bend = 1.0;
            if (sample_pos < 0.2) {
                // 前20%有音調上升效果
                pitch_bend = 1.0 + 0.1 * (1.0 - sample_pos / 0.2); // 最高+10%音調
            }
            
            // 6. 組合所有效果
            double combined_wave = square_wave * 0.75 + harmonic3 + harmonic5;
            combined_wave *= envelope; // 應用包絡
            combined_wave *= pitch_bend; // 應用音調彎曲（通過調整相位實現）
            
            // 7. 轉換為16-bit整數（約75%振幅，安全功率）
            int16_t value = (int16_t)(combined_wave * 24576);
            samples_ptr[i] = value;
        }
        
        // 播放蜂鳴音
        int err = 0;
        if (bsp_i2c_lock(0)) {
            esp_codec_dev_set_out_vol(output_dev, safe_max_volume); // 確保安全最大音量
            bsp_i2c_unlock();
        }
        err = esp_codec_dev_write(output_dev, beep_data, beep_buffer_size);
        if (err != ESP_CODEC_DEV_OK) {
            ESP_LOGE("bsp_es8311", "Write error %d", err);
        }
        
        beep_count++;
        
        // 等待間隔（防止speaker過熱）
        vTaskDelay(pdMS_TO_TICKS((int)(silence_duration * 1000)));
        
        elapsed_sec += (int)(beep_duration + silence_duration);
    }
    
    // 恢復音量
    if (bsp_i2c_lock(0)) {
        esp_codec_dev_set_out_vol(output_dev, 0.0);
        bsp_i2c_unlock();
    }
    
    heap_caps_free(beep_data);
    alarm_task_handle = NULL;
    alarm_playing = false;
    ESP_LOGI("bsp_es8311", "Alarm playback completed (%d beeps)", beep_count);
    vTaskDelete(NULL);
}

void bsp_es8311_play_alarm(void)
{
    // 如果已經在播放，不重複啟動
    if (alarm_playing || alarm_task_handle != NULL) {
        ESP_LOGW("bsp_es8311", "Alarm already playing");
        return;
    }
    
    if (!es8311_initialized || output_dev == NULL) {
        ESP_LOGW("bsp_es8311", "ES8311 not initialized, cannot play alarm");
        return;
    }
    
    // 啟動警報播放任務
    alarm_playing = true;
    BaseType_t ret = xTaskCreate(alarm_play_task, "alarm_play", 4096, NULL, 5, &alarm_task_handle);
    if (ret != pdPASS) {
        ESP_LOGE("bsp_es8311", "Failed to create alarm play task");
        alarm_playing = false;
        alarm_task_handle = NULL;
    }
}

void bsp_es8311_stop_alarm(void)
{
    if (alarm_playing) {
        alarm_playing = false;
        // 等待任務結束（最多等待1秒）
        if (alarm_task_handle != NULL) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            if (alarm_task_handle != NULL) {
                // 如果任務還在運行，強制刪除（不推薦，但為了確保停止）
                vTaskDelete(alarm_task_handle);
                alarm_task_handle = NULL;
            }
        }
        ESP_LOGI("bsp_es8311", "Alarm stopped");
    }
}

void bsp_es8311_test(void)
{
    if (!es8311_initialized) {
        ESP_LOGW("bsp_es8311", "ES8311 not initialized");
        return;
    }
    
    int err = 0;
    // 2 Sec
    const int limit_size = 5 * 48000 * 1 * (16 >> 3);

    uint8_t *data = (uint8_t *)heap_caps_malloc(limit_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_in_gain(input_dev, 40.0);
        bsp_i2c_unlock();
    }

    err = esp_codec_dev_read(input_dev, data, limit_size);

    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_in_gain(input_dev, 0.0);
        bsp_i2c_unlock();
    }

    if (err == ESP_CODEC_DEV_OK)
        ESP_LOGI("bsp_es8311", "Read %d bytes", limit_size);
    else
        ESP_LOGE("bsp_es8311", "Read error %d", err);

    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_out_vol(output_dev, 70.0);
        bsp_i2c_unlock();
    }

    err = esp_codec_dev_write(output_dev, data, limit_size);

    if (bsp_i2c_lock(0))
    {
        esp_codec_dev_set_out_vol(output_dev, 0.0);
        bsp_i2c_unlock();
    }
    if (err == ESP_CODEC_DEV_OK)
        ESP_LOGI("bsp_es8311", "Write %d bytes", limit_size);
    else
        ESP_LOGE("bsp_es8311", "Write error %d", err);

    heap_caps_free(data);
}

