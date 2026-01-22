#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_chip_info.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/queue.h"

#include "bsp_i2c.h"
#include "bsp_display.h"
#include "bsp_touch.h"
#include "bsp_sdcard.h"
#include "bsp_es8311.h"
#include "lv_port.h"
#include "esp_lcd_panel_ops.h"
#include <sys/stat.h>
#include <sys/unistd.h>
#include <dirent.h>
#include <time.h>
#include "ff.h"  // FatFS API for file system operations

// 圖片解碼器頭文件已移除（媒體功能已刪除）

#define EXAMPLE_DISPLAY_ROTATION LV_DISP_ROT_NONE
#define EXAMPLE_LCD_H_RES 320
#define EXAMPLE_LCD_V_RES 480
#define LCD_BUFFER_SIZE EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES

#define DEFAULT_PASSWORD "123456"
#define MIN_PASSWORD_LEN 4
#define MAX_PASSWORD_LEN 20
#define NVS_NAMESPACE "neon_access"
#define NVS_KEY_PASSWORD "password"
#define NVS_KEY_GPIO "gpio_pin"
#define NVS_KEY_DURATION "low_duration"
#define NVS_KEY_GPIO_MODE "gpio_mode"
#define NVS_KEY_GPIO_FORWARD_ENABLED "gpio_fwd_en"
#define NVS_KEY_GPIO_FORWARD_IN "gpio_fwd_in"
#define NVS_KEY_GPIO_FORWARD_OUT "gpio_fwd_out"
#define NVS_KEY_GPIO_FORWARD_MODE "gpio_fwd_mode"

#define DOOR_OPEN_DURATION_MS 1000
#define DOOR_IDLE_TIMEOUT_MS 20000
#define MIN_LOW_DURATION_SEC 1
#define MAX_LOW_DURATION_SEC 40
#define DEFAULT_LOW_DURATION_SEC 1

static const char *TAG = "NeonAccess";

esp_lcd_panel_io_handle_t io_handle = NULL;
esp_lcd_panel_handle_t panel_handle = NULL;

// 系統狀態
typedef enum {
    STATE_LOCKED,
    STATE_DOOR_CONTROL,
    STATE_TERMINAL_SETTINGS,
    STATE_SECURITY_OVERRIDE  // 安全Override警報專頁
} system_state_t;

// GPIO模式選項
typedef enum {
    GPIO_MODE_PULLUP = 0,      // 上拉模式（默認高電平，適合低電平觸發繼電器）
    GPIO_MODE_OPEN_DRAIN = 1,  // 開漏輸出（需要外部上拉，更安全，適合驅動繼電器模組）
    GPIO_MODE_FLOATING = 2     // 浮空模式（無上拉下拉，完全由外部電路控制）
} gpio_mode_type_t;

// GPIO Forward轉發模式（實用繼電器與傳感器場景）
typedef enum {
    GPIO_FORWARD_MODE_SAME = 0,        // 一致轉發（高->高，低->低）- 標準繼電器
    GPIO_FORWARD_MODE_INVERSE = 1,     // 反相轉發（高->低，低->高）- 常閉繼電器
    GPIO_FORWARD_MODE_ALWAYS_HIGH = 2, // 始終高電平 - 強制開啟
    GPIO_FORWARD_MODE_ALWAYS_LOW = 3,  // 始終低電平 - 強制關閉
    GPIO_FORWARD_MODE_TOGGLE = 4,      // 切換模式 - 輸入上升沿時切換輸出狀態（開關控制）
    GPIO_FORWARD_MODE_LATCH_HIGH = 5,  // 鎖存高 - 輸入高時輸出高並保持，輸入低時輸出低（保持繼電器）
    GPIO_FORWARD_MODE_LATCH_LOW = 6,   // 鎖存低 - 輸入低時輸出低並保持，輸入高時輸出高
    GPIO_FORWARD_MODE_EDGE_PULSE = 7   // 邊緣脈衝 - 輸入上升沿時輸出短暫高電平（單次觸發）
} gpio_forward_mode_t;

// GPIO Forward實例配置和狀態（支持多實例）
#define GPIO_FORWARD_MAX_INSTANCES 8  // 最大實例數（可根據需要調整，建議8-16）
#define GPIO_FORWARD_MAIN_GPIO_COOLDOWN_BUFFER_MS 500  // 主GPIO觸發冷卻緩衝時間（500ms），在door_open_task完成後額外等待時間
typedef struct {
    bool enabled;                      // 是否啟用
    gpio_num_t gpio_in;                // 輸入GPIO
    gpio_num_t gpio_out;               // 輸出GPIO
    gpio_forward_mode_t mode;          // 轉發模式
    // 狀態變量（用於Toggle和Latch模式）
    int output_state;                  // 當前輸出狀態
    int last_input;                    // 上次輸入狀態（-1表示未初始化）
    TickType_t edge_pulse_end;         // 邊緣脈衝結束時間
    TickType_t last_main_gpio_trigger; // 上次觸發主GPIO的時間（用於冷卻）
} gpio_forward_instance_t;

// 事件中心已移除（媒體功能已刪除）

static system_state_t current_state = STATE_LOCKED;
static char stored_password[MAX_PASSWORD_LEN + 1] = DEFAULT_PASSWORD;
static gpio_num_t gpio_pin = GPIO_NUM_40; // 預設GPIO (Waveshare官方建議)
static int low_duration_sec = DEFAULT_LOW_DURATION_SEC; // 低電平持續時間(秒)
static gpio_mode_type_t gpio_mode = GPIO_MODE_PULLUP; // GPIO模式
static TimerHandle_t door_idle_timer = NULL;
static TimerHandle_t gpio_status_timer = NULL; // GPIO狀態更新定時器
static TimerHandle_t screen_off_timer = NULL; // 20秒無輸入後黑屏的定時器
static bool screen_off = false; // 屏幕是否已黑屏

// GPIO Forward多實例支持（全局背景任務）
static gpio_forward_instance_t gpio_forward_instances[GPIO_FORWARD_MAX_INSTANCES]; // 所有實例
static int gpio_forward_instance_count = 0; // 當前實例數量
static TaskHandle_t gpio_forward_task_handle = NULL; // GPIO Forward背景任務句柄
static bool gpio_forward_reinit_pending = false; // 標誌：需要重新初始化（在非LVGL任務中執行）
static bool main_gpio_output_enabled = true; // 主GPIO是否具備輸出能力
static volatile bool main_gpio_switching = false;
 
static TimerHandle_t nvs_commit_timer = NULL; // NVS延遲提交定時器（獨立於Forward任務）
static volatile bool nvs_dirty_main_gpio = false;
static volatile bool nvs_dirty_forward = false;
static TickType_t nvs_main_last_change_tick = 0;
static TickType_t nvs_forward_last_change_tick = 0;
static const uint32_t NVS_STABILITY_DELAY_MS = 2000;  // 減少到2秒，避免關機時配置丟失

// 向後兼容：保留單實例變量（映射到實例0）
#define gpio_forward_enabled (gpio_forward_instances[0].enabled)
#define gpio_forward_in (gpio_forward_instances[0].gpio_in)
#define gpio_forward_out (gpio_forward_instances[0].gpio_out)
#define gpio_forward_mode (gpio_forward_instances[0].mode)
#define gpio_forward_output_state (gpio_forward_instances[0].output_state)
#define gpio_forward_last_input (gpio_forward_instances[0].last_input)
#define gpio_forward_edge_pulse_end (gpio_forward_instances[0].edge_pulse_end)

// 事件中心已移除（媒體功能已刪除）

// UI對象
static lv_obj_t *lock_screen = NULL;
static lv_obj_t *door_screen = NULL;
static lv_obj_t *settings_screen = NULL;
static lv_obj_t *security_override_screen = NULL; // 安全Override警報專頁
static lv_obj_t *security_override_title = NULL; // 安全Override標題
static lv_obj_t *security_override_countdown_label = NULL; // 倒計時顯示
static TimerHandle_t security_override_timer = NULL; // 安全Override倒計時定時器
static int security_override_countdown = 30; // 倒計時（秒）
static char sd_password[MAX_PASSWORD_LEN + 1] = {0}; // SD卡中的密碼

// 光標閃爍顯示模式
typedef enum {
    CURSOR_DISPLAY_MODE_PLAINTEXT,  // 明文顯示
    CURSOR_DISPLAY_MODE_MASKED      // 星號遮罩顯示
} cursor_display_mode_t;

// 光標閃爍上下文（公共化，支持多個實例）
typedef struct {
    lv_obj_t *textarea;           // 輸入框對象
    lv_obj_t *display_label;       // 顯示標籤（用於顯示光標位置）
    lv_obj_t *keyboard;            // 鍵盤對象（用於檢測左右箭頭）
    cursor_display_mode_t mode;    // 顯示模式（明文/星號）
    TimerHandle_t blink_timer;     // 閃爍定時器
    bool cursor_visible;           // 光標可見性
    bool active;                   // 是否激活
} cursor_blink_ctx_t;

// 鎖屏UI
static lv_obj_t *lock_status_label = NULL;
static lv_obj_t *lock_textarea = NULL; // 鎖屏輸入框（隱藏）
static lv_obj_t *lock_keyboard = NULL; // 鎖屏鍵盤
static char lock_input_buffer[MAX_PASSWORD_LEN + 1] = {0};
static int lock_input_len = 0;
static cursor_blink_ctx_t lock_cursor_ctx = {0}; // 鎖屏光標上下文

// 黑屏功能已移除媒體相關變量
static bool keyboard_visible = true; // 鍵盤是否可見

// 門控制UI
static lv_obj_t *door_open_btn = NULL;
static lv_obj_t *door_hold_btn = NULL;
static lv_obj_t *door_tml_btn = NULL;
static lv_obj_t *door_gpio_status_label = NULL; // GPIO狀態顯示
static bool door_hold_active = false;
static TaskHandle_t door_open_task_handle = NULL;

// 設定UI
static lv_obj_t *gpio_selector = NULL;
static lv_obj_t *gpio_mode_selector = NULL; // GPIO模式選擇器
static lv_obj_t *duration_selector = NULL; // 低電平持續時間選擇器
static lv_obj_t *pwd_input = NULL;
static lv_obj_t *info_label = NULL;

// GPIO Forward UI對象（多卡片支持）
static lv_obj_t *gpio_forward_container = NULL; // GPIO Forward卡片容器（可滾動）
static lv_obj_t *gpio_forward_add_btn = NULL; // 添加卡片按鈕
// 每個實例的UI對象結構
typedef struct {
    lv_obj_t *card;              // 卡片容器
    lv_obj_t *enable_switch;     // 啟用開關
    lv_obj_t *in_selector;       // 輸入GPIO選擇器
    lv_obj_t *out_selector;      // 輸出GPIO選擇器
    lv_obj_t *mode_selector;     // 轉發模式選擇器
    lv_obj_t *delete_btn;        // 刪除按鈕
    int instance_index;          // 實例索引
} gpio_forward_ui_t;
static gpio_forward_ui_t gpio_forward_ui_list[GPIO_FORWARD_MAX_INSTANCES];

// 全屏輸入模態界面（仿手機輸入法解決方案）
static lv_obj_t *input_modal_screen = NULL; // 全屏輸入模態界面
static lv_obj_t *input_modal_textarea = NULL; // 模態界面的輸入框
static lv_obj_t *input_modal_display_label = NULL; // 模態界面的顯示標籤（用於顯示光標位置）
static lv_obj_t *input_modal_keyboard = NULL; // 模態界面的鍵盤
static lv_obj_t *input_modal_title = NULL; // 模態界面標題
static void (*input_modal_confirm_cb)(const char* text) = NULL; // 確認回調
static void (*input_modal_cancel_cb)(void) = NULL; // 取消回調
static cursor_blink_ctx_t input_modal_cursor_ctx = {0}; // 模態界面光標上下文

// 自定義數字鍵盤映射（只包含數字和必要功能鍵，隱藏負數和小數點）
static const char *kb_map_num_custom[] = {
    "1", "2", "3", "\n",
    "4", "5", "6", "\n",
    "7", "8", "9", "\n",
    LV_SYMBOL_LEFT, "0", LV_SYMBOL_RIGHT, "\n",
    LV_SYMBOL_BACKSPACE, LV_SYMBOL_NEW_LINE, ""
};

static const lv_btnmatrix_ctrl_t kb_ctrl_num_custom[] = {
    LV_KEYBOARD_CTRL_BTN_FLAGS | 5, LV_KEYBOARD_CTRL_BTN_FLAGS | 5, LV_KEYBOARD_CTRL_BTN_FLAGS | 5,
    LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2,
    LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2,
    LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2, LV_KEYBOARD_CTRL_BTN_FLAGS | 2,
    LV_KEYBOARD_CTRL_BTN_FLAGS | 7, LV_KEYBOARD_CTRL_BTN_FLAGS | 5  // 刪除鍵用7，確認鍵用5（觸發READY事件）
};

// 觸摸驗證：存儲按下時的元件（低複雜性實現）
static lv_obj_t *touch_pressed_obj = NULL;

// 簡單的觸控釋放位置驗證（低複雜性實現）
// 檢查觸控釋放位置是否在元件範圍內
static bool is_touch_release_in_obj(lv_obj_t *obj)
{
    if (!obj) return false;
    
    // 獲取當前輸入設備
    lv_indev_t *indev = lv_indev_get_act();
    if (!indev) return false;
    
    // 獲取觸控釋放位置
    lv_point_t point;
    lv_indev_get_point(indev, &point);
    
    // 獲取元件位置和大小
    lv_area_t obj_area;
    lv_obj_get_coords(obj, &obj_area);
    
    // 簡單檢查點是否在元件範圍內（低複雜性）
    return (point.x >= obj_area.x1 && point.x <= obj_area.x2 &&
            point.y >= obj_area.y1 && point.y <= obj_area.y2);
}

// 通用按鈕按下事件處理（記錄按下的元件）
static void button_pressed_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) {
        touch_pressed_obj = lv_event_get_target(e);
    }
}

// 通用按鈕點擊驗證（在CLICKED事件中驗證，低複雜性）
static bool button_click_validate(lv_obj_t *target)
{
    // 檢查是否在按下時的元件上
    if (touch_pressed_obj != target) {
        return false;
    }
    // 檢查釋放位置是否在元件範圍內
    if (!is_touch_release_in_obj(target)) {
        return false;
    }
    // 驗證通過，清除標記
    touch_pressed_obj = NULL;
    return true;
}

// 觸控讀取回調
static void touchpad_read(lv_indev_drv_t *indev_drv, lv_indev_data_t *data)
{
    static lv_coord_t last_x = 0;
    static lv_coord_t last_y = 0;
    touch_data_t touch_data;
    
    // 嘗試讀取觸控數據（使用較短超時避免死鎖）
    bsp_touch_read();
    if (bsp_touch_get_coordinates(&touch_data))
    {
        last_x = touch_data.coords[0].x;
        last_y = touch_data.coords[0].y;
        data->state = LV_INDEV_STATE_PR;
    }
    else
    {
        data->state = LV_INDEV_STATE_REL;
    }
    data->point.x = last_x;
    data->point.y = last_y;
}

// NVS存儲函數
static esp_err_t nvs_save_password(const char *password)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) return err;
    
    err = nvs_set_str(nvs_handle, NVS_KEY_PASSWORD, password);
    if (err == ESP_OK) {
        err = nvs_commit(nvs_handle);
        strncpy(stored_password, password, MAX_PASSWORD_LEN);
        stored_password[MAX_PASSWORD_LEN] = '\0';
    }
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_load_password(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) return err;
    
    size_t required_size = MAX_PASSWORD_LEN + 1;
    err = nvs_get_str(nvs_handle, NVS_KEY_PASSWORD, stored_password, &required_size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        strcpy(stored_password, DEFAULT_PASSWORD);
        err = ESP_OK;
    }
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_save_gpio(gpio_num_t pin)
{
    nvs_handle_t nvs_handle;
    if (!(pin == GPIO_NUM_17 || pin == GPIO_NUM_18 || pin == GPIO_NUM_21 ||
          pin == GPIO_NUM_33 || pin == GPIO_NUM_40 || pin == GPIO_NUM_41 || pin == GPIO_NUM_42 || pin == GPIO_NUM_43 ||
          pin == GPIO_NUM_47 || pin == GPIO_NUM_48)) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) return err;
    
    err = nvs_set_i32(nvs_handle, NVS_KEY_GPIO, (int32_t)pin);
    if (err == ESP_OK) {
        err = nvs_commit(nvs_handle);
        gpio_pin = pin;
    }
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_load_gpio(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) return err;
    
    int32_t pin_value;
    err = nvs_get_i32(nvs_handle, NVS_KEY_GPIO, &pin_value);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        gpio_pin = GPIO_NUM_40;
        err = ESP_OK;
    } else if (err == ESP_OK) {
        gpio_num_t loaded = (gpio_num_t)pin_value;
        if (loaded == GPIO_NUM_17 || loaded == GPIO_NUM_18 || loaded == GPIO_NUM_21 ||
            loaded == GPIO_NUM_33 || loaded == GPIO_NUM_40 || loaded == GPIO_NUM_41 || loaded == GPIO_NUM_42 || loaded == GPIO_NUM_43 ||
            loaded == GPIO_NUM_47 || loaded == GPIO_NUM_48) {
            gpio_pin = loaded;
        } else {
            gpio_pin = GPIO_NUM_40;
            nvs_close(nvs_handle);
            nvs_handle_t nvs_write;
            if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_write) == ESP_OK) {
                nvs_set_i32(nvs_write, NVS_KEY_GPIO, (int32_t)gpio_pin);
                nvs_commit(nvs_write);
                nvs_close(nvs_write);
            }
            return ESP_OK;
        }
    }
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_save_duration(int duration_sec)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) return err;
    
    err = nvs_set_i32(nvs_handle, NVS_KEY_DURATION, duration_sec);
    if (err == ESP_OK) {
        err = nvs_commit(nvs_handle);
        low_duration_sec = duration_sec;
    }
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_load_duration(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) return err;
    
    int32_t duration_value;
    err = nvs_get_i32(nvs_handle, NVS_KEY_DURATION, &duration_value);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        low_duration_sec = DEFAULT_LOW_DURATION_SEC;
        err = ESP_OK;
    } else if (err == ESP_OK) {
        if (duration_value >= MIN_LOW_DURATION_SEC && duration_value <= MAX_LOW_DURATION_SEC) {
            low_duration_sec = duration_value;
        } else {
            low_duration_sec = DEFAULT_LOW_DURATION_SEC;
        }
    }
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_save_gpio_mode(gpio_mode_type_t mode)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) return err;
    
    err = nvs_set_i32(nvs_handle, NVS_KEY_GPIO_MODE, (int32_t)mode);
    if (err == ESP_OK) {
        err = nvs_commit(nvs_handle);
        gpio_mode = mode;
    }
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_load_gpio_mode(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) return err;
    
    int32_t mode_value;
    err = nvs_get_i32(nvs_handle, NVS_KEY_GPIO_MODE, &mode_value);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        gpio_mode = GPIO_MODE_PULLUP; // 默認上拉模式
        err = ESP_OK;
    } else if (err == ESP_OK) {
        if (mode_value >= GPIO_MODE_PULLUP && mode_value <= GPIO_MODE_FLOATING) {
            gpio_mode = (gpio_mode_type_t)mode_value;
        } else {
            gpio_mode = GPIO_MODE_PULLUP;
        }
    }
    nvs_close(nvs_handle);
    return err;
}

// GPIO Forward NVS載入（向後兼容：載入舊版單實例配置）
static void nvs_load_gpio_forward_legacy(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) return;
    
    // 載入實例0的配置（向後兼容）
    int8_t enabled_value = 0;
    int32_t pin_in = GPIO_NUM_MAX;
    int32_t pin_out = GPIO_NUM_MAX;
    int32_t mode_value = GPIO_FORWARD_MODE_SAME;
    
    nvs_get_i8(nvs_handle, NVS_KEY_GPIO_FORWARD_ENABLED, &enabled_value);
    nvs_get_i32(nvs_handle, NVS_KEY_GPIO_FORWARD_IN, &pin_in);
    nvs_get_i32(nvs_handle, NVS_KEY_GPIO_FORWARD_OUT, &pin_out);
    nvs_get_i32(nvs_handle, NVS_KEY_GPIO_FORWARD_MODE, &mode_value);
    
    nvs_close(nvs_handle);
    
    // 如果實例0已配置，設置實例數量為1
    if (enabled_value != 0 && pin_in < GPIO_NUM_MAX && pin_out < GPIO_NUM_MAX) {
        gpio_forward_instance_count = 1;
        gpio_forward_instances[0].enabled = (enabled_value != 0);
        gpio_forward_instances[0].gpio_in = (gpio_num_t)pin_in;
        gpio_forward_instances[0].gpio_out = (gpio_num_t)pin_out;
        if (mode_value >= GPIO_FORWARD_MODE_SAME && mode_value <= GPIO_FORWARD_MODE_EDGE_PULSE) {
            gpio_forward_instances[0].mode = (gpio_forward_mode_t)mode_value;
        } else {
            gpio_forward_instances[0].mode = GPIO_FORWARD_MODE_SAME;
        }
        gpio_forward_instances[0].output_state = 0;
        gpio_forward_instances[0].last_input = -1;
        gpio_forward_instances[0].edge_pulse_end = 0;
        gpio_forward_instances[0].last_main_gpio_trigger = 0;
    }
}

// 驗證GPIO Forward實例數據的有效性
static bool gpio_forward_validate_instance(int instance_idx)
{
    if (instance_idx < 0 || instance_idx >= GPIO_FORWARD_MAX_INSTANCES) {
        return false;
    }
    
    gpio_forward_instance_t *inst = &gpio_forward_instances[instance_idx];
    
    // 驗證GPIO編號範圍
    if (inst->gpio_in >= GPIO_NUM_MAX && inst->gpio_in != GPIO_NUM_MAX) {
        return false;
    }
    if (inst->gpio_out >= GPIO_NUM_MAX && inst->gpio_out != GPIO_NUM_MAX) {
        return false;
    }
    
    // 驗證模式範圍
    if (inst->mode < GPIO_FORWARD_MODE_SAME || inst->mode > GPIO_FORWARD_MODE_EDGE_PULSE) {
        return false;
    }
    
    auto is_input_whitelisted = [](gpio_num_t p) {
        return p == GPIO_NUM_17 || p == GPIO_NUM_18 || p == GPIO_NUM_21 ||
               p == GPIO_NUM_33 || p == GPIO_NUM_34 || p == GPIO_NUM_35 || p == GPIO_NUM_36 || p == GPIO_NUM_37 || p == GPIO_NUM_38 || p == GPIO_NUM_39 ||
               p == GPIO_NUM_40 || p == GPIO_NUM_41 || p == GPIO_NUM_42 || p == GPIO_NUM_43 ||
               p == GPIO_NUM_47 || p == GPIO_NUM_48;
    };
    auto is_output_whitelisted = [](gpio_num_t p) {
        return p == GPIO_NUM_17 || p == GPIO_NUM_18 || p == GPIO_NUM_21 ||
               p == GPIO_NUM_33 || p == GPIO_NUM_40 || p == GPIO_NUM_41 || p == GPIO_NUM_42 || p == GPIO_NUM_43 ||
               p == GPIO_NUM_47 || p == GPIO_NUM_48;
    };

    if (inst->enabled) {
        if (!(inst->gpio_in == GPIO_NUM_MAX || is_input_whitelisted(inst->gpio_in))) return false;
        if (!(inst->gpio_out != GPIO_NUM_MAX && is_output_whitelisted(inst->gpio_out))) return false;
    } else {
        if (!(inst->gpio_in == GPIO_NUM_MAX || is_input_whitelisted(inst->gpio_in))) return false;
        if (!(inst->gpio_out == GPIO_NUM_MAX || is_output_whitelisted(inst->gpio_out))) return false;
    }
    
    return true;
}

// GPIO Forward多實例NVS保存/載入函數（關鍵安全系統級別保護）
static esp_err_t nvs_save_gpio_forward_all(void)
{
    // ========== 第一層防護：輸入驗證 ==========
    if (gpio_forward_instance_count < 0 || gpio_forward_instance_count > GPIO_FORWARD_MAX_INSTANCES) {
        ESP_LOGE(TAG, "GPIO Forward: Invalid instance count %d, resetting to 0", (int)gpio_forward_instance_count);
        gpio_forward_instance_count = 0;
        return ESP_ERR_INVALID_ARG;
    }
    
    // ========== 第二層防護：預驗證所有數據 ==========
    // 在寫入前驗證所有實例數據，確保沒有無效數據
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        if (!gpio_forward_validate_instance(i)) {
            ESP_LOGE(TAG, "GPIO Forward: Instance %d data invalid, cannot save", i);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to open NVS for save: %s", esp_err_to_name(err));
        return err;
    }
    
    // ========== 第三層防護：事務性寫入（先寫臨時，驗證後再提交）==========
    // 先保存到臨時鍵，驗證成功後再移動到正式鍵
    // 保存實例數量（臨時）
    err = nvs_set_i32(nvs_handle, "gpio_fwd_cnt_tmp", gpio_forward_instance_count);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to save instance count (temp): %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // 保存每個實例的配置（臨時）
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        char key_enabled[32], key_in[32], key_out[32], key_mode[32];
        snprintf(key_enabled, sizeof(key_enabled), "gpio_fwd%d_en_tmp", i);
        snprintf(key_in, sizeof(key_in), "gpio_fwd%d_in_tmp", i);
        snprintf(key_out, sizeof(key_out), "gpio_fwd%d_out_tmp", i);
        snprintf(key_mode, sizeof(key_mode), "gpio_fwd%d_mode_tmp", i);
        
        // 確保GPIO值在有效範圍內（如果無效，保存為GPIO_NUM_MAX）
        int32_t gpio_in_val = (gpio_forward_instances[i].gpio_in < GPIO_NUM_MAX) ? 
                              (int32_t)gpio_forward_instances[i].gpio_in : GPIO_NUM_MAX;
        int32_t gpio_out_val = (gpio_forward_instances[i].gpio_out < GPIO_NUM_MAX) ? 
                               (int32_t)gpio_forward_instances[i].gpio_out : GPIO_NUM_MAX;
        
        err = nvs_set_i8(nvs_handle, key_enabled, gpio_forward_instances[i].enabled ? 1 : 0);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d enabled (temp): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_in, gpio_in_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d gpio_in (temp): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_out, gpio_out_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d gpio_out (temp): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_mode, (int32_t)gpio_forward_instances[i].mode);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d mode (temp): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
    }
    
    // ========== 第四層防護：提交臨時數據 ==========
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to commit temp data: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // ========== 第五層防護：驗證寫入的數據 ==========
    // 重新打開NVS讀取臨時數據，驗證寫入是否成功
    nvs_close(nvs_handle);
    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to reopen NVS for verification: %s", esp_err_to_name(err));
        return err;
    }
    
    int32_t verify_count = 0;
    err = nvs_get_i32(nvs_handle, "gpio_fwd_cnt_tmp", &verify_count);
    if (err != ESP_OK || verify_count != gpio_forward_instance_count) {
        ESP_LOGE(TAG, "GPIO Forward: Verification failed - count mismatch (expected %d, got %ld)", 
                 gpio_forward_instance_count, (long)verify_count);
        nvs_close(nvs_handle);
        return ESP_ERR_INVALID_STATE;
    }
    
    // 驗證每個實例的數據
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        char key_enabled[32], key_in[32], key_out[32], key_mode[32];
        snprintf(key_enabled, sizeof(key_enabled), "gpio_fwd%d_en_tmp", i);
        snprintf(key_in, sizeof(key_in), "gpio_fwd%d_in_tmp", i);
        snprintf(key_out, sizeof(key_out), "gpio_fwd%d_out_tmp", i);
        snprintf(key_mode, sizeof(key_mode), "gpio_fwd%d_mode_tmp", i);
        
        int8_t verify_enabled = 0;
        int32_t verify_in = GPIO_NUM_MAX;
        int32_t verify_out = GPIO_NUM_MAX;
        int32_t verify_mode = GPIO_FORWARD_MODE_SAME;
        
        // 檢查讀取是否成功
        err = nvs_get_i8(nvs_handle, key_enabled, &verify_enabled);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Verification failed - cannot read instance %d enabled: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return ESP_ERR_INVALID_STATE;
        }
        
        err = nvs_get_i32(nvs_handle, key_in, &verify_in);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Verification failed - cannot read instance %d gpio_in: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return ESP_ERR_INVALID_STATE;
        }
        
        err = nvs_get_i32(nvs_handle, key_out, &verify_out);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Verification failed - cannot read instance %d gpio_out: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return ESP_ERR_INVALID_STATE;
        }
        
        err = nvs_get_i32(nvs_handle, key_mode, &verify_mode);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Verification failed - cannot read instance %d mode: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return ESP_ERR_INVALID_STATE;
        }
        
        int8_t expected_enabled = gpio_forward_instances[i].enabled ? 1 : 0;
        int32_t expected_in = (gpio_forward_instances[i].gpio_in < GPIO_NUM_MAX) ? 
                              (int32_t)gpio_forward_instances[i].gpio_in : GPIO_NUM_MAX;
        int32_t expected_out = (gpio_forward_instances[i].gpio_out < GPIO_NUM_MAX) ? 
                               (int32_t)gpio_forward_instances[i].gpio_out : GPIO_NUM_MAX;
        
        if (verify_enabled != expected_enabled || verify_in != expected_in || 
            verify_out != expected_out || verify_mode != (int32_t)gpio_forward_instances[i].mode) {
            ESP_LOGE(TAG, "GPIO Forward: Verification failed - instance %d data mismatch (enabled: %d/%d, in: %ld/%ld, out: %ld/%ld, mode: %ld/%ld)", 
                     i, verify_enabled, expected_enabled, (long)verify_in, (long)expected_in, 
                     (long)verify_out, (long)expected_out, (long)verify_mode, (long)gpio_forward_instances[i].mode);
            nvs_close(nvs_handle);
            return ESP_ERR_INVALID_STATE;
        }
    }
    nvs_close(nvs_handle);
    
    // ========== 第六層防護：原子性替換（直接覆寫最終鍵，避免先擦除舊數據）==========
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to reopen NVS for final write: %s", esp_err_to_name(err));
        return err;
    }
    
    // 將臨時數據複製到正式位置
    err = nvs_set_i32(nvs_handle, "gpio_fwd_cnt", gpio_forward_instance_count);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to save instance count (final): %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        char key_enabled_tmp[32], key_in_tmp[32], key_out_tmp[32], key_mode_tmp[32];
        char key_enabled[32], key_in[32], key_out[32], key_mode[32];
        snprintf(key_enabled_tmp, sizeof(key_enabled_tmp), "gpio_fwd%d_en_tmp", i);
        snprintf(key_in_tmp, sizeof(key_in_tmp), "gpio_fwd%d_in_tmp", i);
        snprintf(key_out_tmp, sizeof(key_out_tmp), "gpio_fwd%d_out_tmp", i);
        snprintf(key_mode_tmp, sizeof(key_mode_tmp), "gpio_fwd%d_mode_tmp", i);
        snprintf(key_enabled, sizeof(key_enabled), "gpio_fwd%d_en", i);
        snprintf(key_in, sizeof(key_in), "gpio_fwd%d_in", i);
        snprintf(key_out, sizeof(key_out), "gpio_fwd%d_out", i);
        snprintf(key_mode, sizeof(key_mode), "gpio_fwd%d_mode", i);
        
        int8_t enabled_val = 0;
        int32_t gpio_in_val = GPIO_NUM_MAX;
        int32_t gpio_out_val = GPIO_NUM_MAX;
        int32_t mode_val = GPIO_FORWARD_MODE_SAME;
        
        // 從臨時數據讀取（必須成功，因為已經驗證過）
        err = nvs_get_i8(nvs_handle, key_enabled_tmp, &enabled_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to read instance %d enabled from temp: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_get_i32(nvs_handle, key_in_tmp, &gpio_in_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to read instance %d gpio_in from temp: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_get_i32(nvs_handle, key_out_tmp, &gpio_out_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to read instance %d gpio_out from temp: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_get_i32(nvs_handle, key_mode_tmp, &mode_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to read instance %d mode from temp: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        // 寫入正式位置（覆寫舊值，不先擦除，降低斷電風險）
        err = nvs_set_i8(nvs_handle, key_enabled, enabled_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d enabled (final): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_in, gpio_in_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d gpio_in (final): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_out, gpio_out_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d gpio_out (final): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_mode, mode_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d mode (final): %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        // 刪除臨時數據
        nvs_erase_key(nvs_handle, key_enabled_tmp);
        nvs_erase_key(nvs_handle, key_in_tmp);
        nvs_erase_key(nvs_handle, key_out_tmp);
        nvs_erase_key(nvs_handle, key_mode_tmp);
    }
    
    // ========== 第七層防護：最終提交 ==========
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to commit final data: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    nvs_close(nvs_handle);
    
    // 清理臨時鍵（另開一個會話，避免影響已提交的最終數據）
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle) == ESP_OK) {
        nvs_erase_key(nvs_handle, "gpio_fwd_cnt_tmp");
        for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
            char key_enabled_tmp[32], key_in_tmp[32], key_out_tmp[32], key_mode_tmp[32];
            snprintf(key_enabled_tmp, sizeof(key_enabled_tmp), "gpio_fwd%d_en_tmp", i);
            snprintf(key_in_tmp, sizeof(key_in_tmp), "gpio_fwd%d_in_tmp", i);
            snprintf(key_out_tmp, sizeof(key_out_tmp), "gpio_fwd%d_out_tmp", i);
            snprintf(key_mode_tmp, sizeof(key_mode_tmp), "gpio_fwd%d_mode_tmp", i);
            nvs_erase_key(nvs_handle, key_enabled_tmp);
            nvs_erase_key(nvs_handle, key_in_tmp);
            nvs_erase_key(nvs_handle, key_out_tmp);
            nvs_erase_key(nvs_handle, key_mode_tmp);
        }
        nvs_commit(nvs_handle);
        nvs_close(nvs_handle);
    }
    ESP_LOGI(TAG, "GPIO Forward: Successfully saved %d instance(s) to NVS (verified)", gpio_forward_instance_count);
    return ESP_OK;
}

// GPIO Forward多實例NVS保存函數（簡化版，移除過度複雜的臨時鍵機制）
static esp_err_t nvs_save_gpio_forward_all_simple(void)
{
    // 輸入驗證
    if (gpio_forward_instance_count < 0 || gpio_forward_instance_count > GPIO_FORWARD_MAX_INSTANCES) {
        ESP_LOGE(TAG, "GPIO Forward: Invalid instance count %d, resetting to 0", (int)gpio_forward_instance_count);
        gpio_forward_instance_count = 0;
        return ESP_ERR_INVALID_ARG;
    }
    
    // 驗證所有實例數據
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        if (!gpio_forward_validate_instance(i)) {
            ESP_LOGE(TAG, "GPIO Forward: Instance %d data invalid, cannot save", i);
            return ESP_ERR_INVALID_ARG;
        }
    }
    
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to open NVS for save: %s", esp_err_to_name(err));
        return err;
    }
    
    // 直接保存實例數量
    err = nvs_set_i32(nvs_handle, "gpio_fwd_cnt", gpio_forward_instance_count);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to save instance count: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    // 保存每個實例的配置
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        char key_enabled[32], key_in[32], key_out[32], key_mode[32];
        snprintf(key_enabled, sizeof(key_enabled), "gpio_fwd%d_en", i);
        snprintf(key_in, sizeof(key_in), "gpio_fwd%d_in", i);
        snprintf(key_out, sizeof(key_out), "gpio_fwd%d_out", i);
        snprintf(key_mode, sizeof(key_mode), "gpio_fwd%d_mode", i);
        
        // 確保GPIO值在有效範圍內
        int32_t gpio_in_val = (gpio_forward_instances[i].gpio_in < GPIO_NUM_MAX) ? 
                              (int32_t)gpio_forward_instances[i].gpio_in : (int32_t)GPIO_NUM_MAX;
        int32_t gpio_out_val = (gpio_forward_instances[i].gpio_out < GPIO_NUM_MAX) ? 
                               (int32_t)gpio_forward_instances[i].gpio_out : (int32_t)GPIO_NUM_MAX;
        
        err = nvs_set_i8(nvs_handle, key_enabled, gpio_forward_instances[i].enabled ? 1 : 0);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d enabled: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_in, gpio_in_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d gpio_in: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_out, gpio_out_val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d gpio_out: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
        
        err = nvs_set_i32(nvs_handle, key_mode, (int32_t)gpio_forward_instances[i].mode);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "GPIO Forward: Failed to save instance %d mode: %s", i, esp_err_to_name(err));
            nvs_close(nvs_handle);
            return err;
        }
    }
    
    // 提交所有更改
    err = nvs_commit(nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to commit: %s", esp_err_to_name(err));
        nvs_close(nvs_handle);
        return err;
    }
    
    nvs_close(nvs_handle);
    ESP_LOGI(TAG, "GPIO Forward: Successfully saved %d instance(s) to NVS (simple)", gpio_forward_instance_count);
    return ESP_OK;
}

// 清除所有GPIO Forward的NVS數據（用於恢復出廠設置）
static esp_err_t nvs_clear_gpio_forward_all(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK) {
        return err;
    }
    
    // 刪除實例數量
    nvs_erase_key(nvs_handle, "gpio_fwd_cnt");
    
    // 刪除所有實例的配置
    for (int i = 0; i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        char key_enabled[32], key_in[32], key_out[32], key_mode[32];
        snprintf(key_enabled, sizeof(key_enabled), "gpio_fwd%d_en", i);
        snprintf(key_in, sizeof(key_in), "gpio_fwd%d_in", i);
        snprintf(key_out, sizeof(key_out), "gpio_fwd%d_out", i);
        snprintf(key_mode, sizeof(key_mode), "gpio_fwd%d_mode", i);
        
        nvs_erase_key(nvs_handle, key_enabled);
        nvs_erase_key(nvs_handle, key_in);
        nvs_erase_key(nvs_handle, key_out);
        nvs_erase_key(nvs_handle, key_mode);
    }
    
    err = nvs_commit(nvs_handle);
    nvs_close(nvs_handle);
    return err;
}

static esp_err_t nvs_load_gpio_forward_all(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to open NVS for load: %s", esp_err_to_name(err));
        return err;
    }
    
    int32_t count = 0;
    bool use_tmp_keys = false;
    err = nvs_get_i32(nvs_handle, "gpio_fwd_cnt", &count);
    if (err != ESP_OK) {
        int32_t tmp_count = 0;
        esp_err_t tmp_err = nvs_get_i32(nvs_handle, "gpio_fwd_cnt_tmp", &tmp_count);
        if (tmp_err == ESP_OK && tmp_count >= 0 && tmp_count <= GPIO_FORWARD_MAX_INSTANCES) {
            count = tmp_count;
            use_tmp_keys = true;
        } else if (err == ESP_ERR_NVS_NOT_FOUND) {
            nvs_close(nvs_handle);
            gpio_forward_instance_count = 0;
            return ESP_ERR_NVS_NOT_FOUND;
        } else {
            nvs_close(nvs_handle);
            return err;
        }
    }
    
    // 驗證實例數量範圍
    if (count < 0 || count > GPIO_FORWARD_MAX_INSTANCES) {
        int32_t tmp_count = 0;
        esp_err_t tmp_err = nvs_get_i32(nvs_handle, "gpio_fwd_cnt_tmp", &tmp_count);
        if (tmp_err == ESP_OK && tmp_count >= 0 && tmp_count <= GPIO_FORWARD_MAX_INSTANCES) {
            count = tmp_count;
        } else {
            nvs_close(nvs_handle);
            gpio_forward_instance_count = 0;
            return ESP_OK;
        }
    }
    
    gpio_forward_instance_count = count;
    
    // 載入每個實例的配置，並驗證數據有效性
    bool data_corrupted = false;
    for (int i = 0; i < count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        char key_enabled[32], key_in[32], key_out[32], key_mode[32];
        if (use_tmp_keys) {
            snprintf(key_enabled, sizeof(key_enabled), "gpio_fwd%d_en_tmp", i);
            snprintf(key_in, sizeof(key_in), "gpio_fwd%d_in_tmp", i);
            snprintf(key_out, sizeof(key_out), "gpio_fwd%d_out_tmp", i);
            snprintf(key_mode, sizeof(key_mode), "gpio_fwd%d_mode_tmp", i);
        } else {
            snprintf(key_enabled, sizeof(key_enabled), "gpio_fwd%d_en", i);
            snprintf(key_in, sizeof(key_in), "gpio_fwd%d_in", i);
            snprintf(key_out, sizeof(key_out), "gpio_fwd%d_out", i);
            snprintf(key_mode, sizeof(key_mode), "gpio_fwd%d_mode", i);
        }
        
        int8_t enabled = 0;
        int32_t gpio_in = GPIO_NUM_MAX;
        int32_t gpio_out = GPIO_NUM_MAX;
        int32_t mode = GPIO_FORWARD_MODE_SAME;
        
        // 載入數據（如果某個鍵不存在，使用默認值）
        nvs_get_i8(nvs_handle, key_enabled, &enabled);
        nvs_get_i32(nvs_handle, key_in, &gpio_in);
        nvs_get_i32(nvs_handle, key_out, &gpio_out);
        nvs_get_i32(nvs_handle, key_mode, &mode);
        
        if (gpio_in < 0 || (gpio_in >= GPIO_NUM_MAX && gpio_in != GPIO_NUM_MAX)) {
            ESP_LOGW(TAG, "GPIO Forward: Instance %d invalid gpio_in %ld, resetting to GPIO_NUM_MAX", i, (long)gpio_in);
            gpio_in = GPIO_NUM_MAX;
            data_corrupted = true;
        }
        if (gpio_out < 0 || (gpio_out >= GPIO_NUM_MAX && gpio_out != GPIO_NUM_MAX)) {
            ESP_LOGW(TAG, "GPIO Forward: Instance %d invalid gpio_out %ld, resetting to GPIO_NUM_MAX", i, (long)gpio_out);
            gpio_out = GPIO_NUM_MAX;
            data_corrupted = true;
        }
        auto is_input_whitelisted = [](int32_t p) {
            return p == GPIO_NUM_MAX || p == GPIO_NUM_17 || p == GPIO_NUM_18 || p == GPIO_NUM_21 ||
                   p == GPIO_NUM_33 || p == GPIO_NUM_34 || p == GPIO_NUM_35 || p == GPIO_NUM_36 || p == GPIO_NUM_37 || p == GPIO_NUM_38 || p == GPIO_NUM_39 ||
                   p == GPIO_NUM_40 || p == GPIO_NUM_41 || p == GPIO_NUM_42 || p == GPIO_NUM_43 ||
                   p == GPIO_NUM_47 || p == GPIO_NUM_48;
        };
        auto is_output_whitelisted = [](int32_t p) {
            return p == GPIO_NUM_17 || p == GPIO_NUM_18 || p == GPIO_NUM_21 ||
                   p == GPIO_NUM_33 || p == GPIO_NUM_40 || p == GPIO_NUM_41 || p == GPIO_NUM_42 || p == GPIO_NUM_43 ||
                   p == GPIO_NUM_47 || p == GPIO_NUM_48;
        };
        if (!is_input_whitelisted(gpio_in)) {
            ESP_LOGW(TAG, "GPIO Forward: Instance %d gpio_in %ld not allowed, resetting", i, (long)gpio_in);
            gpio_in = GPIO_NUM_MAX;
            data_corrupted = true;
        }
        if (!(gpio_out == GPIO_NUM_MAX || is_output_whitelisted(gpio_out))) {
            ESP_LOGW(TAG, "GPIO Forward: Instance %d gpio_out %ld not allowed, resetting", i, (long)gpio_out);
            gpio_out = GPIO_NUM_MAX;
            data_corrupted = true;
        }
        
        // 驗證模式範圍
        if (mode < GPIO_FORWARD_MODE_SAME || mode > GPIO_FORWARD_MODE_EDGE_PULSE) {
            ESP_LOGW(TAG, "GPIO Forward: Instance %d invalid mode %ld, resetting to SAME", i, (long)mode);
            mode = GPIO_FORWARD_MODE_SAME;
            data_corrupted = true;
        }
        
        gpio_forward_instances[i].enabled = (enabled != 0);
        gpio_forward_instances[i].gpio_in = (gpio_num_t)gpio_in;
        gpio_forward_instances[i].gpio_out = (gpio_num_t)gpio_out;
        gpio_forward_instances[i].mode = (gpio_forward_mode_t)mode;
        gpio_forward_instances[i].output_state = 0;
        gpio_forward_instances[i].last_input = -1;
        gpio_forward_instances[i].edge_pulse_end = 0;
        gpio_forward_instances[i].last_main_gpio_trigger = 0;
    }
    
    nvs_close(nvs_handle);
    
    // 如果數據損壞，保存修正後的數據
    if (data_corrupted || use_tmp_keys) {
        nvs_save_gpio_forward_all_simple();
    }
    
    ESP_LOGI(TAG, "GPIO Forward: Loaded %d instance(s) from NVS", gpio_forward_instance_count);
    return ESP_OK;
}

// GPIO控制函數
static void gpio_control_init(void)
{
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << gpio_pin);
    io_conf.intr_type = GPIO_INTR_DISABLE;
    
    // 根據選擇的模式配置GPIO
    switch (gpio_mode) {
        case GPIO_MODE_PULLUP:
            // 上拉模式：默認高電平，適合低電平觸發繼電器
            io_conf.mode = GPIO_MODE_INPUT_OUTPUT;
            io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
            io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            break;
            
        case GPIO_MODE_OPEN_DRAIN:
            io_conf.mode = GPIO_MODE_OUTPUT_OD;
            io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
            io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            break;
            
        case GPIO_MODE_FLOATING:
            io_conf.mode = GPIO_MODE_INPUT_OUTPUT;
            io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
            io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            break;
            
        default:
            io_conf.mode = GPIO_MODE_INPUT_OUTPUT;
            io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
            io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            break;
    }
    
    esp_err_t err = gpio_config(&io_conf);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "GPIO %d not output-capable for selected mode, falling back to input-only: %s", gpio_pin, esp_err_to_name(err));
        gpio_config_t in_conf = {};
        in_conf.pin_bit_mask = (1ULL << gpio_pin);
        in_conf.mode = GPIO_MODE_INPUT;
        in_conf.pull_up_en = GPIO_PULLUP_ENABLE;
        in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        in_conf.intr_type = GPIO_INTR_DISABLE;
        if (gpio_config(&in_conf) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to configure GPIO %d as input", gpio_pin);
        }
        main_gpio_output_enabled = false;
        return;
    }
    main_gpio_output_enabled = true;
    gpio_set_level(gpio_pin, 1);
}

static esp_err_t main_gpio_switch_to(gpio_num_t new_pin)
{
    if (new_pin == gpio_pin) {
        return ESP_OK;
    }
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        if (gpio_forward_instances[i].enabled && gpio_forward_instances[i].gpio_in == new_pin) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    if (door_open_task_handle != NULL || door_hold_active) {
        return ESP_ERR_INVALID_STATE;
    }
    main_gpio_switching = true;
    gpio_pin = new_pin;
    gpio_control_init();
    gpio_forward_reinit_pending = true;
    nvs_dirty_main_gpio = true;
    nvs_main_last_change_tick = xTaskGetTickCount();
    esp_err_t err = ESP_OK;
    main_gpio_switching = false;
    return err;
}

// 讀取GPIO電平（帶異常處理，支持多端操作，防止外部電路變化導致死機）
static int gpio_read_level(void)
{
    // 多端操作線路：外部電壓改變是正常行為，靜默處理異常值
    // 當外部繼電器斷電時，GPIO讀取可能異常，需要保護
    int level;
    // 使用try-catch機制保護GPIO讀取（ESP32的gpio_get_level是安全的，但外部電路變化可能導致異常）
    // 如果讀取失敗或異常，返回默認高電平，確保系統不會死機
    level = gpio_get_level(gpio_pin);
    // 驗證讀取結果是否有效（0或1），異常時返回默認高電平
    // 這可以防止外部電路突然斷電時導致系統死機
    if (level != 0 && level != 1) {
        return 1; // 靜默返回默認高電平，不記錄警告
    }
    return level;
}

// 前向聲明
static bool read_config_from_sd(char *password_out, size_t password_size);
static void lock_screen_touch_cb(lv_event_t *e);
static void cursor_blink_stop(cursor_blink_ctx_t *ctx);
static void gpio_set_low(void);
static void gpio_set_high(void);
static void door_open_task(void *pvParameters);
static void gpio_forward_task(void *pvParameters);
static inline void mark_forward_dirty(void)
{
    nvs_dirty_forward = true;
    nvs_forward_last_change_tick = xTaskGetTickCount();
}
static void nvs_commit_timer_cb(TimerHandle_t xTimer)
{
    TickType_t now_tick = xTaskGetTickCount();
    if (nvs_dirty_main_gpio) {
        uint32_t elapsed_ms = (now_tick - nvs_main_last_change_tick) * portTICK_PERIOD_MS;
        if (elapsed_ms >= NVS_STABILITY_DELAY_MS) {
            esp_err_t err = nvs_save_gpio(gpio_pin);
            if (err == ESP_OK) {
                nvs_dirty_main_gpio = false;
                ESP_LOGI(TAG, "Main GPIO config saved to NVS");
            } else {
                ESP_LOGE(TAG, "Failed to save main GPIO config: %s", esp_err_to_name(err));
            }
        }
    }
    if (nvs_dirty_forward) {
        uint32_t elapsed_ms = (now_tick - nvs_forward_last_change_tick) * portTICK_PERIOD_MS;
        if (elapsed_ms >= NVS_STABILITY_DELAY_MS) {
            esp_err_t err = nvs_save_gpio_forward_all_simple();
            if (err == ESP_OK) {
                nvs_dirty_forward = false;
                ESP_LOGI(TAG, "Forward config saved to NVS");
            } else {
                ESP_LOGE(TAG, "Failed to save forward config: %s", esp_err_to_name(err));
            }
        }
    }
}

// 強制保存所有待提交的 NVS 數據（關機前調用）
static void nvs_force_commit_all(void)
{
    if (nvs_dirty_main_gpio) {
        esp_err_t err = nvs_save_gpio(gpio_pin);
        if (err == ESP_OK) {
            nvs_dirty_main_gpio = false;
            ESP_LOGI(TAG, "Force saved main GPIO config to NVS");
        } else {
            ESP_LOGE(TAG, "Failed to force save main GPIO config: %s", esp_err_to_name(err));
        }
    }
    if (nvs_dirty_forward) {
        esp_err_t err = nvs_save_gpio_forward_all_simple();
        if (err == ESP_OK) {
            nvs_dirty_forward = false;
            ESP_LOGI(TAG, "Force saved forward config to NVS");
        } else {
            ESP_LOGE(TAG, "Failed to force save forward config: %s", esp_err_to_name(err));
        }
    }
}
static void gpio_forward_init(void);
static void gpio_forward_process_instance(gpio_forward_instance_t *inst);
static void update_gpio_status_display(void); // 立即更新GPIO狀態顯示
static void gpio_forward_init_instance_gpio(gpio_forward_instance_t *inst, int instance_idx);
static void gpio_forward_reconfig_gpio(void);
static int gpio_forward_read_level(gpio_num_t pin);
static void gpio_forward_set_level(gpio_num_t pin, int level);
static void gpio_forward_create_card_ui(int instance_idx);
static void gpio_forward_add_card_cb(lv_event_t *e);
static void gpio_forward_delete_card_cb(lv_event_t *e);
static void gpio_forward_instance_enable_cb(lv_event_t *e);
static void gpio_forward_instance_in_changed_cb(lv_event_t *e);
static void gpio_forward_instance_out_changed_cb(lv_event_t *e);
static void gpio_forward_instance_mode_changed_cb(lv_event_t *e);

// 20秒無輸入後黑屏的定時器回調
static void screen_off_timer_cb(TimerHandle_t xTimer)
{
    // 使用 ISR 安全的方式檢查狀態
    if (current_state != STATE_LOCKED) {
        return;
    }
    
    // 如果屏幕已經黑屏，不需要再次觸發
    if (screen_off) {
        return;
    }
    
    // 安全的黑屏：直接調用函數
    bsp_display_set_brightness(0);
    screen_off = true;
    ESP_LOGI(TAG, "Screen turned off after 20 seconds of inactivity");
}

// 全屏觸控事件回調（觸摸鎖屏時喚醒屏幕）
static void lock_screen_touch_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED || code == LV_EVENT_PRESSED) {
        // 如果屏幕已黑屏，喚醒屏幕
        if (screen_off) {
            bsp_display_set_brightness(100);
            screen_off = false;
            ESP_LOGI(TAG, "Screen woken up by touch");
        }
        
        // 重置黑屏定時器（20秒後再次黑屏）
        if (screen_off_timer) {
            xTimerReset(screen_off_timer, 0);
        }
    }
}

// 讀取SD卡config.txt並解析password
static bool read_config_from_sd(char *password_out, size_t password_size)
{
    if (!bsp_sdcard_is_mounted()) {
        return false;
    }
    
    const char *config_path = "/sdcard/config.txt";
    FILE *f = fopen(config_path, "r");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open config.txt");
        return false;
    }
    
    char line[256];
    bool found_password = false;
    
    while (fgets(line, sizeof(line), f) != NULL) {
        // 移除換行符
        size_t len = strlen(line);
        if (len > 0 && line[len - 1] == '\n') {
            line[len - 1] = '\0';
        }
        
        // 查找password=開頭的行
        if (strncmp(line, "password=", 9) == 0) {
            const char *pwd_value = line + 9;
            size_t pwd_len = strlen(pwd_value);
            
            // 驗證密碼長度
            if (pwd_len >= MIN_PASSWORD_LEN && pwd_len <= MAX_PASSWORD_LEN) {
                strncpy(password_out, pwd_value, password_size - 1);
                password_out[password_size - 1] = '\0';
                found_password = true;
                break;
            }
        }
    }
    
    fclose(f);
    return found_password;
}

// 安全Override倒計時定時器回調
static void security_override_timer_cb(TimerHandle_t xTimer)
{
    security_override_countdown--;
    
    if (security_override_countdown <= 0) {
        // 30秒倒計時結束，執行密碼override
        xTimerStop(security_override_timer, 0);
        
        // 停止音頻播放
        bsp_es8311_stop_alarm();
        
        // 將SD卡密碼override至裝置記憶
        if (strlen(sd_password) > 0) {
            nvs_save_password(sd_password);
            
            // 更新設定界面的密碼輸入框顯示（如果存在）
            if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
                if (pwd_input) {
                    lv_textarea_set_text(pwd_input, stored_password);
                }
                lvgl_port_unlock();
            }
        }
        
        // 返回鎖屏
        if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
            current_state = STATE_LOCKED;
            lv_scr_load(lock_screen);
            lvgl_port_unlock();
        }
    } else {
        // 更新倒計時顯示
        if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
            if (security_override_countdown_label) {
                char countdown_text[64];
                snprintf(countdown_text, sizeof(countdown_text), 
                        "Override in %d seconds", security_override_countdown);
                lv_label_set_text(security_override_countdown_label, countdown_text);
            }
            lvgl_port_unlock();
        }
    }
}

// GPIO Forward輔助函數：讀取GPIO電平（帶異常處理）
// GPIO Forward輔助函數：讀取GPIO電平（帶錯誤處理和主系統保護）
static int gpio_forward_read_level(gpio_num_t pin)
{
    if (pin >= GPIO_NUM_MAX) {
        return 1; // 默認高電平
    }
    
    // 主系統保護：如果讀取的是主系統GPIO，使用主系統的讀取方式（不改變GPIO配置）
    if (pin == gpio_pin) {
        // 使用主系統的讀取函數，確保不會干擾主系統的GPIO配置
        return gpio_read_level();
    }
    
    // 讀取 GPIO 電平（帶異常處理）
    int level = gpio_get_level(pin);
    
    // 驗證讀取結果（防止異常值）
    if (level != 0 && level != 1) {
        ESP_LOGW(TAG, "GPIO Forward: Invalid level %d from GPIO%d, returning default HIGH", level, pin);
        return 1; // 返回默認高電平
    }
    
    return level;
}

// GPIO Forward輔助函數：設置GPIO電平（帶優先度檢查和主系統保護）
static void gpio_forward_set_level(gpio_num_t pin, int level)
{
    if (pin >= GPIO_NUM_MAX) {
        return;
    }
    
    // 特殊處理：如果輸出GPIO是主系統GPIO，需要檢查主系統狀態
    if (pin == gpio_pin) {
        if (main_gpio_switching) {
            return;
        }
        // 檢查主系統是否在操作中（door_open_task運行中或door_hold_active）
        bool main_system_active = (door_open_task_handle != NULL) || door_hold_active;
        
        if (main_system_active) {
            // 主系統正在操作，禁止Forward控制主GPIO（主系統優先）
            ESP_LOGD(TAG, "GPIO Forward: Main system GPIO%d is active, blocking Forward control", pin);
            return;
        }
        
        // 主系統閒置，檢查主GPIO當前狀態
        int current_level = gpio_read_level();
        if (current_level != 1) {
            // 主GPIO不是high（閒置狀態），禁止Forward控制
            ESP_LOGD(TAG, "GPIO Forward: Main system GPIO%d is not idle (current=%d), blocking Forward control", pin, current_level);
            return;
        }
        
        // 只允許Forward將主GPIO設置為low（觸發主系統open）
        // 不允許設置為high（主系統會自動恢復為high）
        if (level != 0) {
            ESP_LOGD(TAG, "GPIO Forward: Only low level allowed for main system GPIO%d (idle control)", pin);
            return;
        }
        
        // 允許設置主GPIO為low（觸發主系統open）
        // 使用原子操作檢查並設置，避免競爭條件
        TaskHandle_t current_handle = door_open_task_handle;
        if (current_handle != NULL || door_hold_active) {
            // 主系統已經在操作，不應該到達這裡（前面的檢查應該已經阻止）
            ESP_LOGW(TAG, "GPIO Forward: Main system already active, should not reach here");
            return;
        }
        
        if (!main_gpio_output_enabled) {
            ESP_LOGW(TAG, "GPIO Forward: Main system GPIO%d is input-only, block LOW trigger", pin);
            return;
        }
        ESP_LOGI(TAG, "GPIO Forward: Setting main system GPIO%d to LOW (idle state, triggering open)", pin);
        gpio_set_level(pin, 0);
        
        // 注意：不在 Forward 任務中直接更新顯示，避免死鎖
        // GPIO 狀態會由定時器自動更新（500ms 間隔）
        
        // 觸發主系統的door_open_task（模擬按鈕點擊）
        // 再次檢查確保沒有競爭條件（在設置GPIO和創建任務之間）
        if (door_open_task_handle == NULL && !door_hold_active) {
            // 創建door_open_task，讓主系統接管GPIO控制
            BaseType_t result = xTaskCreate(door_open_task, "door_open", 2048, NULL, 3, &door_open_task_handle);
            if (result != pdPASS) {
                ESP_LOGE(TAG, "GPIO Forward: Failed to create door_open_task after Forward trigger");
                door_open_task_handle = NULL;
                // 如果創建任務失敗，恢復GPIO為high，避免卡死
                gpio_set_high();
                // 注意：不在 Forward 任務中直接更新顯示，避免死鎖
            } else {
                ESP_LOGI(TAG, "GPIO Forward: Triggered main system door_open_task");
            }
        } else {
            // 在設置GPIO和創建任務之間，主系統已經被其他任務啟動
            // 恢復GPIO為high，讓主系統正常控制
            ESP_LOGW(TAG, "GPIO Forward: Main system started by another task, restoring GPIO to high");
            gpio_set_high();
            // 注意：不在 Forward 任務中直接更新顯示，避免死鎖
        }
        return;
    }
    
    // 普通GPIO設置
    gpio_set_level(pin, level);
}

// GPIO Forward處理單個實例（內部函數）
static void gpio_forward_process_instance(gpio_forward_instance_t *inst)
{
    if (!inst || !inst->enabled || inst->gpio_in >= GPIO_NUM_MAX || inst->gpio_out >= GPIO_NUM_MAX) {
        return;
    }
    
    // 讀取輸入GPIO電平（帶錯誤處理，防止讀取異常導致卡死）
    int input_level = gpio_forward_read_level(inst->gpio_in);
    
    // 驗證讀取結果（防止異常值導致邏輯錯誤）
    if (input_level != 0 && input_level != 1) {
        ESP_LOGW(TAG, "GPIO Forward: Invalid input level %d from GPIO%d, using last known value", 
                 input_level, inst->gpio_in);
        // 使用上次的值，避免邏輯錯誤
        if (inst->last_input == -1) {
            inst->last_input = 1; // 默認高電平
        }
        input_level = inst->last_input;
    }
    
    // 檢測輸入變化（在更新 last_input 之前計算，用於邊緣檢測）
    bool input_changed = (inst->last_input != -1) && (input_level != inst->last_input);
    bool rising_edge = input_changed && (inst->last_input == 0) && (input_level == 1);
    bool falling_edge = input_changed && (inst->last_input == 1) && (input_level == 0);
    bool is_initializing = (inst->last_input == -1);
    
    // 更新上次輸入狀態
    if (inst->last_input == -1) {
        inst->last_input = input_level; // 初始化
    } else if (input_changed) {
        inst->last_input = input_level;
    }
    
    // 根據轉發模式計算輸出電平
    int output_level = 0;
    bool need_update = false;
    
    switch (inst->mode) {
        case GPIO_FORWARD_MODE_SAME:
            // 一致轉發（標準繼電器）
            // 每次輸入變化或初始化時都需要更新輸出，確保輸出與輸入同步
            output_level = input_level;
            need_update = input_changed || is_initializing;
            break;
            
        case GPIO_FORWARD_MODE_INVERSE:
            // 反相轉發（常閉繼電器）
            // 每次輸入變化或初始化時都需要更新輸出，確保輸出與輸入同步
            output_level = input_level ? 0 : 1;
            need_update = input_changed || is_initializing;
            break;
            
        case GPIO_FORWARD_MODE_ALWAYS_HIGH:
            // 始終高電平（強制開啟）
            output_level = 1;
            need_update = (inst->last_input == -1); // 只在初始化時更新
            break;
            
        case GPIO_FORWARD_MODE_ALWAYS_LOW:
            // 始終低電平（強制關閉）
            output_level = 0;
            need_update = (inst->last_input == -1); // 只在初始化時更新
            break;
            
        case GPIO_FORWARD_MODE_TOGGLE:
            // 切換模式（開關控制）- 輸入上升沿時切換輸出狀態
            if (rising_edge) {
                inst->output_state = inst->output_state ? 0 : 1; // 切換狀態
                output_level = inst->output_state;
                need_update = true;
            } else {
                output_level = inst->output_state; // 保持當前狀態
                need_update = false; // 不需要更新，保持當前輸出
            }
            break;
            
        case GPIO_FORWARD_MODE_LATCH_HIGH:
            // 鎖存高（保持繼電器）- 輸入高時輸出高並保持，輸入低時輸出低
            if (input_level == 1) {
                inst->output_state = 1; // 鎖存高
                output_level = 1;
                need_update = input_changed && (inst->last_input == 0);
            } else {
                inst->output_state = 0; // 釋放
                output_level = 0;
                need_update = input_changed && (inst->last_input == 1);
            }
            break;
            
        case GPIO_FORWARD_MODE_LATCH_LOW:
            // 鎖存低 - 輸入低時輸出低並保持，輸入高時輸出高
            if (input_level == 0) {
                inst->output_state = 0; // 鎖存低
                output_level = 0;
                need_update = input_changed && (inst->last_input == 1);
            } else {
                inst->output_state = 1; // 釋放
                output_level = 1;
                need_update = input_changed && (inst->last_input == 0);
            }
            break;
            
        case GPIO_FORWARD_MODE_EDGE_PULSE:
            // 邊緣脈衝（單次觸發）- 輸入上升沿時輸出短暫高電平（100ms）
            if (rising_edge) {
                inst->output_state = 1; // 觸發脈衝
                output_level = 1;
                inst->edge_pulse_end = xTaskGetTickCount() + pdMS_TO_TICKS(100); // 100ms脈衝
                need_update = true;
            } else if (inst->output_state == 1) {
                // 檢查脈衝是否結束
                if (xTaskGetTickCount() >= inst->edge_pulse_end) {
                    inst->output_state = 0; // 脈衝結束
                    output_level = 0;
                    need_update = true;
                } else {
                    output_level = 1; // 脈衝持續中
                    need_update = false; // 不需要更新，保持高電平
                }
            } else {
                output_level = 0;
                need_update = false;
            }
            break;
            
        default:
            output_level = input_level;
            need_update = input_changed;
            break;
    }
    
    // 更新輸出（只在需要時更新）
    // 注意：need_update 已經包含了初始化檢查（last_input == -1），所以這裡只需要檢查 need_update
    if (need_update) {
        // 特殊處理：如果輸出是主GPIO，需要根據模式決定何時觸發主系統open
        if (inst->gpio_out == gpio_pin) {
            // 主GPIO轉發邏輯：
            // - 主系統有操作時，完全禁止Forward控制（在gpio_forward_set_level中處理）
            // - 只允許將主GPIO設置為low來觸發open（不能設置為high）
            // - 根據轉發模式決定何時觸發：
            //   * SAME: 輸入low時觸發（感應器低電平觸發open）
            //   * INVERSE: 輸入high時觸發（感應器高電平觸發open）
            //   * LATCH_LOW: 輸入low時觸發（鎖存低電平觸發open）
            //   * LATCH_HIGH: 輸入high時觸發（鎖存高電平觸發open）
            //   * TOGGLE: 切換到low時觸發
            //   * ALWAYS_LOW: 持續觸發（不建議用於主GPIO）
            //   * ALWAYS_HIGH/EDGE_PULSE: 不適用於主GPIO（主GPIO不能設置為high）
            
            // 檢查主系統是否在操作中
            bool main_system_active = (door_open_task_handle != NULL) || door_hold_active;
            
            // 如果主系統正在操作，不觸發（讓主系統完成操作）
            if (main_system_active) {
                ESP_LOGD(TAG, "GPIO Forward: Main system active, skipping forward to main GPIO%d", inst->gpio_out);
                return;
            }
            
            // 根據模式決定是否觸發（只允許output_level為0時觸發）
            // 重要：使用邊緣觸發，避免持續低電平時重複觸發
            bool should_trigger = false;
            if (output_level == 0) {
                switch (inst->mode) {
                    case GPIO_FORWARD_MODE_SAME:
                        // 一致轉發：輸入low時觸發（感應器低電平觸發open）
                        // 只在下降沿觸發，避免持續低電平時重複觸發導致系統過載
                        // 如果輸入持續為低電平，只觸發一次，等待輸入變為高電平後再觸發
                        should_trigger = (input_level == 0) && falling_edge;
                        // 初始化時不立即觸發，等待第一次下降沿，避免系統啟動時立即觸發
                        break;
                        
                    case GPIO_FORWARD_MODE_INVERSE:
                        // 反相轉發：輸入high時觸發（感應器高電平觸發open）
                        // 只在上升沿觸發，避免持續高電平時重複觸發
                        should_trigger = (input_level == 1) && rising_edge;
                        // 初始化時不立即觸發，等待第一次上升沿，避免系統啟動時立即觸發
                        break;
                        
                    case GPIO_FORWARD_MODE_LATCH_LOW:
                        // 鎖存低：輸入low時觸發
                        // 只在下降沿觸發，避免持續低電平時重複觸發
                        should_trigger = (input_level == 0) && falling_edge;
                        // 初始化時不立即觸發，等待第一次下降沿，避免系統啟動時立即觸發
                        break;
                        
                    case GPIO_FORWARD_MODE_LATCH_HIGH:
                        // 鎖存高：輸入high時觸發（但輸出為low，所以是反相邏輯）
                        // 只在上升沿觸發，避免持續高電平時重複觸發
                        should_trigger = (input_level == 1) && rising_edge;
                        // 初始化時不立即觸發，等待第一次上升沿，避免系統啟動時立即觸發
                        break;
                        
                    case GPIO_FORWARD_MODE_TOGGLE:
                        // 切換模式：切換到low時觸發
                        // 只在上升沿時切換，且切換後狀態為low時觸發
                        should_trigger = rising_edge && (inst->output_state == 0);
                        // 初始化時不觸發（等待第一次上升沿）
                        break;
                        
                    case GPIO_FORWARD_MODE_ALWAYS_LOW:
                        // 始終低：持續觸發（只在初始化時觸發一次，避免重複觸發）
                        // 但對於主GPIO，不應該在初始化時立即觸發，避免系統啟動時立即觸發
                        should_trigger = false;
                        break;
                        
                    case GPIO_FORWARD_MODE_ALWAYS_HIGH:
                    case GPIO_FORWARD_MODE_EDGE_PULSE:
                        // 這些模式不適用於主GPIO（主GPIO不能設置為high）
                        should_trigger = false;
                        ESP_LOGW(TAG, "GPIO Forward: Mode %d not suitable for main GPIO (cannot set high)", inst->mode);
                        break;
                        
                    default:
                        should_trigger = false;
                        break;
                }
            }
            
            if (should_trigger) {
                // 再次檢查主系統狀態（在決定觸發和實際觸發之間可能已經改變）
                bool main_system_active_now = (door_open_task_handle != NULL) || door_hold_active;
                
                // 檢查冷卻時間（防止重複觸發主GPIO）
                // 冷卻時間 = door_open_task持續時間 + 緩衝時間（確保門有足夠時間完成動作）
                TickType_t current_time = xTaskGetTickCount();
                bool in_cooldown = false;
                if (inst->last_main_gpio_trigger > 0) {
                    // 動態計算冷卻時間：基於low_duration_sec + 緩衝時間
                    uint32_t cooldown_ms = (low_duration_sec * 1000) + GPIO_FORWARD_MAIN_GPIO_COOLDOWN_BUFFER_MS;
                    TickType_t time_since_last = current_time - inst->last_main_gpio_trigger;
                    if (time_since_last < pdMS_TO_TICKS(cooldown_ms)) {
                        in_cooldown = true;
                        uint32_t remaining_ms = cooldown_ms - (time_since_last * portTICK_PERIOD_MS);
                        ESP_LOGD(TAG, "GPIO Forward: Main GPIO trigger in cooldown (%lu ms remaining, total cooldown=%lu ms)", 
                                remaining_ms, cooldown_ms);
                    }
                }
                
                if (!main_system_active_now && !in_cooldown) {
                    ESP_LOGI(TAG, "GPIO Forward: Triggering main GPIO%d from GPIO%d (mode=%d, input=%d)", 
                             inst->gpio_out, inst->gpio_in, inst->mode, input_level);
                    gpio_forward_set_level(inst->gpio_out, 0);
                    // 記錄觸發時間
                    inst->last_main_gpio_trigger = current_time;
                } else {
                    if (main_system_active_now) {
                        ESP_LOGD(TAG, "GPIO Forward: Main system became active, skipping trigger");
                    }
                    if (in_cooldown) {
                        ESP_LOGD(TAG, "GPIO Forward: Main GPIO trigger in cooldown, skipping");
                    }
                }
            }
            // 如果不需要觸發，不控制主GPIO（讓主系統保持或自動恢復為high）
        } else {
            // 普通GPIO轉發
            gpio_forward_set_level(inst->gpio_out, output_level);
        }
    }
}

// GPIO Forward背景任務（全局運行，鎖屏和黑屏時也工作，支持多實例）
static void gpio_forward_task(void *pvParameters)
{
    ESP_LOGI(TAG, "GPIO Forward task started");
    
    while (1) {
        if (main_gpio_switching) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        // 檢查是否需要重新配置GPIO（從UI回調中觸發）
        if (gpio_forward_reinit_pending) {
            gpio_forward_reinit_pending = false;
            // 在非LVGL任務中執行重新配置，避免死鎖
            // 注意：只重新配置GPIO，不刪除任務（任務繼續運行）
            // 如果任務不存在，gpio_forward_reconfig_gpio 會創建任務
            gpio_forward_reconfig_gpio();
        }
        
        // 檢查任務是否應該退出（gpio_forward_init 設置 handle 為 NULL）
        if (gpio_forward_task_handle == NULL) {
            ESP_LOGI(TAG, "GPIO Forward task exiting");
            vTaskDelete(NULL);
            return;
        }
        
        // 處理所有啟用的實例
        int active_count = 0;
        for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
            // 再次檢查任務是否應該退出
            if (gpio_forward_task_handle == NULL) {
                ESP_LOGI(TAG, "GPIO Forward task exiting during processing");
                vTaskDelete(NULL);
                return;
            }
            
            if (gpio_forward_instances[i].enabled) {
                // 處理實例（帶錯誤保護，防止單個實例錯誤導致整個任務崩潰）
                // 檢查實例配置是否有效
                if (gpio_forward_instances[i].gpio_in < GPIO_NUM_MAX && 
                    gpio_forward_instances[i].gpio_out < GPIO_NUM_MAX) {
                    gpio_forward_process_instance(&gpio_forward_instances[i]);
                    active_count++;
                } else {
                    // 配置無效，禁用實例
                    ESP_LOGW(TAG, "GPIO Forward: Instance %d has invalid GPIO config, disabling", i);
                    gpio_forward_instances[i].enabled = false;
                }
            }
        }
        
        TickType_t now_tick = xTaskGetTickCount();
        if (nvs_dirty_main_gpio) {
            uint32_t elapsed_ms = (now_tick - nvs_main_last_change_tick) * portTICK_PERIOD_MS;
            if (elapsed_ms >= NVS_STABILITY_DELAY_MS) {
                if (nvs_save_gpio(gpio_pin) == ESP_OK) {
                    nvs_dirty_main_gpio = false;
                }
            }
        }
        if (nvs_dirty_forward) {
            uint32_t elapsed_ms = (now_tick - nvs_forward_last_change_tick) * portTICK_PERIOD_MS;
            if (elapsed_ms >= NVS_STABILITY_DELAY_MS) {
                if (nvs_save_gpio_forward_all_simple() == ESP_OK) {
                    nvs_dirty_forward = false;
                }
            }
        }
        if (active_count == 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

// GPIO Forward衝突檢測函數（檢查GPIO是否與其他實例或主系統衝突）
static bool gpio_forward_check_conflict(int instance_idx, gpio_num_t gpio_in, gpio_num_t gpio_out, const char **conflict_reason)
{
    if (conflict_reason) *conflict_reason = NULL;
    
    // 檢查1：輸入和輸出GPIO不能相同
    if (gpio_in == gpio_out && gpio_in < GPIO_NUM_MAX) {
        if (conflict_reason) *conflict_reason = "Input and output GPIO cannot be the same";
        return true;
    }
    
    // 檢查2：輸入GPIO不能是主系統GPIO（主系統GPIO只能作為輸出，由主系統控制讀取）
    if (gpio_in == gpio_pin) {
        if (conflict_reason) *conflict_reason = "Input GPIO is main system GPIO (main system controls reading)";
        return true;
    }
    // 允許主系統GPIO作為輸出（但需要特殊處理：只有主系統閒置時才能控制，且只能設置為low觸發open）
    // 不檢查gpio_out == gpio_pin，允許轉發至主GPIO
    
    // 檢查3：檢查與其他實例的衝突
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        if (i == instance_idx) continue; // 跳過自己
        if (!gpio_forward_instances[i].enabled) continue; // 跳過未啟用的實例
        
        gpio_forward_instance_t *other = &gpio_forward_instances[i];
        
        // 檢查輸入GPIO衝突：多個實例不能使用相同的輸入GPIO（會互相干擾讀取）
        if (gpio_in < GPIO_NUM_MAX && other->gpio_in == gpio_in) {
            if (conflict_reason) *conflict_reason = "Input GPIO already used by another Forward instance";
            return true;
        }
        
        // 檢查輸出GPIO衝突：多個實例不能使用相同的輸出GPIO（會互相干擾寫入）
        if (gpio_out < GPIO_NUM_MAX && other->gpio_out == gpio_out) {
            if (conflict_reason) *conflict_reason = "Output GPIO already used by another Forward instance";
            return true;
        }
        
        // 檢查交叉衝突：一個實例的輸入不能是另一個實例的輸出（會造成邏輯衝突）
        if (gpio_in < GPIO_NUM_MAX && other->gpio_out == gpio_in) {
            if (conflict_reason) *conflict_reason = "Input GPIO is output of another Forward instance";
            return true;
        }
        if (gpio_out < GPIO_NUM_MAX && other->gpio_in == gpio_out) {
            if (conflict_reason) *conflict_reason = "Output GPIO is input of another Forward instance";
            return true;
        }
    }
    
    return false; // 無衝突
}

// GPIO Forward初始化單個實例的GPIO配置（帶主系統保護和衝突檢測）
static void gpio_forward_init_instance_gpio(gpio_forward_instance_t *inst, int instance_idx)
{
    if (!inst || inst->gpio_in >= GPIO_NUM_MAX || inst->gpio_out >= GPIO_NUM_MAX) {
        return;
    }
    
    // 衝突檢測
    const char *conflict_reason = NULL;
    if (gpio_forward_check_conflict(instance_idx, inst->gpio_in, inst->gpio_out, &conflict_reason)) {
        ESP_LOGW(TAG, "GPIO Forward instance %d: GPIO conflict detected - %s (GPIO%d -> GPIO%d)", 
                 instance_idx, conflict_reason ? conflict_reason : "Unknown", inst->gpio_in, inst->gpio_out);
        // 禁用此實例，避免GPIO衝突
        inst->enabled = false;
        return;
    }
    
    // 檢查輸出是否為主GPIO（需要特殊處理）
    bool output_is_main_gpio = (inst->gpio_out == gpio_pin);
    
    // 配置輸入GPIO（只讀）
    // 注意：如果輸入GPIO是主系統GPIO，跳過配置（主系統已經配置）
    if (inst->gpio_in != gpio_pin) {
        gpio_config_t in_conf = {};
        in_conf.pin_bit_mask = (1ULL << inst->gpio_in);
        in_conf.mode = GPIO_MODE_INPUT;
        in_conf.pull_up_en = GPIO_PULLUP_ENABLE; // 默認上拉
        in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        in_conf.intr_type = GPIO_INTR_DISABLE;
        esp_err_t err = gpio_config(&in_conf);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to configure GPIO Forward input pin %d: %s", inst->gpio_in, esp_err_to_name(err));
            inst->enabled = false; // 配置失敗，禁用實例
            return;
        }
    } else {
        ESP_LOGW(TAG, "GPIO Forward instance %d: Input GPIO%d is main system GPIO, skipping input config", 
                 instance_idx, inst->gpio_in);
    }
    
    // 如果輸出是主GPIO，跳過輸出GPIO配置（使用主系統的配置，只允許在閒置時控制）
    if (output_is_main_gpio) {
        ESP_LOGI(TAG, "GPIO Forward instance %d: Using main system GPIO%d as output (idle control only)", 
                 instance_idx, inst->gpio_out);
        return;
    }
    
    // 配置輸出GPIO（只寫，開漏輸出）
    gpio_config_t out_conf = {};
    out_conf.pin_bit_mask = (1ULL << inst->gpio_out);
    out_conf.mode = GPIO_MODE_OUTPUT_OD; // 開漏輸出
    out_conf.pull_up_en = GPIO_PULLUP_ENABLE; // 需要外部上拉
    out_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    out_conf.intr_type = GPIO_INTR_DISABLE;
    esp_err_t err = gpio_config(&out_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure GPIO Forward output pin %d: %s", inst->gpio_out, esp_err_to_name(err));
        // 配置失敗，禁用實例（與輸入配置失敗的處理一致）
        inst->enabled = false;
        return;
    }
    
    // 設置輸出GPIO初始狀態為高電平（開漏輸出時為高阻態）
    gpio_set_level(inst->gpio_out, 1);
}

// GPIO Forward重新配置GPIO（不刪除任務，用於運行時更新）
static void gpio_forward_reconfig_gpio(void)
{
    // 重新配置所有實例的GPIO配置
    int active_count = 0;
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        gpio_forward_instance_t *inst = &gpio_forward_instances[i];
        
        // 重置狀態（用於Toggle和Latch模式）
        inst->output_state = 0;
        inst->last_input = -1;
        inst->edge_pulse_end = 0;
        inst->last_main_gpio_trigger = 0; // 重置冷卻時間
        
        // 如果啟用且配置有效，初始化GPIO
        if (inst->enabled && inst->gpio_in < GPIO_NUM_MAX && inst->gpio_out < GPIO_NUM_MAX) {
            // 保存啟用狀態（gpio_forward_init_instance_gpio可能會禁用實例）
            bool was_enabled = inst->enabled;
            gpio_forward_init_instance_gpio(inst, i);
            
            if (inst->enabled) {
                active_count++;
                ESP_LOGI(TAG, "GPIO Forward instance %d: GPIO%d -> GPIO%d (mode=%d) reconfigured", 
                         i, inst->gpio_in, inst->gpio_out, inst->mode);
            } else if (was_enabled) {
                // 實例被衝突檢測機制禁用，保存配置並記錄警告
                mark_forward_dirty();
                ESP_LOGW(TAG, "GPIO Forward instance %d: Disabled due to GPIO conflict", i);
            }
        }
    }
    
    // 如果任務不存在但現在有啟用的實例，創建任務
    if (gpio_forward_task_handle == NULL && active_count > 0) {
        BaseType_t result = xTaskCreate(gpio_forward_task, "gpio_forward", 4096, NULL, 2, &gpio_forward_task_handle);
        if (result != pdPASS) {
            ESP_LOGE(TAG, "Failed to create gpio_forward_task (out of memory?)");
            gpio_forward_task_handle = NULL;
        } else {
            ESP_LOGI(TAG, "GPIO Forward task created after reconfig, %d active instance(s)", active_count);
        }
    }
}

// GPIO Forward初始化（配置所有實例並啟動背景任務，帶主系統保護）
static void gpio_forward_init(void)
{
    // 停止現有任務（安全刪除，等待任務完成當前操作）
    if (gpio_forward_task_handle != NULL) {
        TaskHandle_t old_handle = gpio_forward_task_handle;
        gpio_forward_task_handle = NULL; // 先設置為 NULL，讓任務知道要退出
        
        // 等待任務完成當前循環（最多等待 200ms，分多次檢查）
        // 使用短延遲多次檢查，避免長時間阻塞
        for (int i = 0; i < 20; i++) {
            if (old_handle == NULL) {
                // 任務已經退出
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10)); // 每次等待 10ms
        }
        
        // 如果任務還在運行，強制刪除
        if (old_handle != NULL) {
            ESP_LOGW(TAG, "GPIO Forward: Force deleting task (did not exit gracefully)");
            vTaskDelete(old_handle);
        }
    }
    
    // 初始化所有實例的GPIO配置
    int active_count = 0;
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        gpio_forward_instance_t *inst = &gpio_forward_instances[i];
        
        // 重置狀態（用於Toggle和Latch模式）
        inst->output_state = 0;
        inst->last_input = -1;
        inst->edge_pulse_end = 0;
        inst->last_main_gpio_trigger = 0; // 重置冷卻時間
        
        // 如果啟用且配置有效，初始化GPIO
        if (inst->enabled && inst->gpio_in < GPIO_NUM_MAX && inst->gpio_out < GPIO_NUM_MAX) {
            // 保存啟用狀態（gpio_forward_init_instance_gpio可能會禁用實例）
            bool was_enabled = inst->enabled;
            gpio_forward_init_instance_gpio(inst, i);
            
            // 如果實例仍然啟用（沒有被衝突檢測機制禁用），計入活動實例
            if (inst->enabled) {
                active_count++;
                ESP_LOGI(TAG, "GPIO Forward instance %d: GPIO%d -> GPIO%d (mode=%d)", 
                         i, inst->gpio_in, inst->gpio_out, inst->mode);
            } else if (was_enabled) {
                // 實例被衝突檢測機制禁用，保存配置並記錄警告
                mark_forward_dirty();
                ESP_LOGW(TAG, "GPIO Forward instance %d: Disabled due to GPIO conflict", i);
            }
        }
    }
    
    // 如果沒有啟用的實例，不創建任務
    if (active_count == 0) {
        ESP_LOGI(TAG, "GPIO Forward: No active instances, task not created");
        return;
    }
    
    // 創建背景任務（單個任務處理所有實例，更高效）
    // 任務堆棧：4096字節（增加堆棧大小，防止堆棧溢出）
    // 優先級：2（低於 LVGL 任務的 4，避免搶占 UI）
    BaseType_t result = xTaskCreate(gpio_forward_task, "gpio_forward", 4096, NULL, 2, &gpio_forward_task_handle);
    if (result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create gpio_forward_task (out of memory?)");
        gpio_forward_task_handle = NULL;
    } else {
        ESP_LOGI(TAG, "GPIO Forward task created, %d active instance(s)", active_count);
    }
}

// 創建安全Override警報專頁
static void create_security_override_screen(void)
{
    security_override_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(security_override_screen, lv_color_hex(0x0A0A0A), 0); // bg-dark (Neon風格)
    lv_obj_set_style_bg_opa(security_override_screen, LV_OPA_COVER, 0);
    lv_obj_clear_flag(security_override_screen, LV_OBJ_FLAG_SCROLLABLE);
    
    // 警告LOGO（紅色危險標誌，使用大號符號）
    lv_obj_t *warning_logo = lv_label_create(security_override_screen);
    lv_label_set_text(warning_logo, LV_SYMBOL_WARNING); // 使用LVGL內建的警告符號
    lv_obj_set_style_text_color(warning_logo, lv_color_hex(0xFF0040), 0); // neon-red (危險紅色)
    #if LV_FONT_MONTSERRAT_24
    lv_obj_set_style_text_font(warning_logo, &lv_font_montserrat_24, 0);
    #else
    lv_obj_set_style_text_font(warning_logo, &lv_font_montserrat_20, 0);
    #endif
    lv_obj_align(warning_logo, LV_ALIGN_TOP_MID, 0, 20);
    
    // 標題（Neon風格：紅色霓虹效果，表示警報）
    security_override_title = lv_label_create(security_override_screen);
    lv_label_set_text(security_override_title, "Security Override");
    lv_obj_set_style_text_color(security_override_title, lv_color_hex(0xFF0040), 0); // neon-red
    lv_obj_set_style_text_font(security_override_title, &lv_font_montserrat_20, 0);
    lv_obj_align(security_override_title, LV_ALIGN_TOP_MID, 0, 60);
    
    // 警告信息（Neon風格：黃色霓虹效果，使用較小字體並支持換行）
    lv_obj_t *warning_label = lv_label_create(security_override_screen);
    lv_label_set_text(warning_label, "Security Protocol 1:\nMain Device Password");
    lv_obj_set_style_text_color(warning_label, lv_color_hex(0xFFFF00), 0); // neon-yellow
    lv_obj_set_style_text_font(warning_label, &lv_font_montserrat_16, 0);
    lv_obj_set_width(warning_label, 280); // 限制寬度，支持換行
    lv_label_set_long_mode(warning_label, LV_LABEL_LONG_WRAP);
    lv_obj_align(warning_label, LV_ALIGN_CENTER, 0, -60);
    
    // 倒計時顯示（Neon風格：青色霓虹效果）
    security_override_countdown_label = lv_label_create(security_override_screen);
    char countdown_text[64];
    snprintf(countdown_text, sizeof(countdown_text), 
            "Override in %d seconds", security_override_countdown);
    lv_label_set_text(security_override_countdown_label, countdown_text);
    lv_obj_set_style_text_color(security_override_countdown_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_set_style_text_font(security_override_countdown_label, &lv_font_montserrat_20, 0);
    lv_obj_align(security_override_countdown_label, LV_ALIGN_CENTER, 0, -10);
    
    // 說明文字（Neon風格：綠色霓虹效果，使用較小字體）
    lv_obj_t *info_label = lv_label_create(security_override_screen);
    lv_label_set_text(info_label, "Password will be\noverridden from SD");
    lv_obj_set_style_text_color(info_label, lv_color_hex(0x00FF00), 0); // neon-green
    lv_obj_set_style_text_font(info_label, &lv_font_montserrat_16, 0);
    lv_obj_set_width(info_label, 280); // 限制寬度，支持換行
    lv_label_set_long_mode(info_label, LV_LABEL_LONG_WRAP);
    lv_obj_align(info_label, LV_ALIGN_CENTER, 0, 50);
}

static void gpio_set_low(void)
{
    // 多端操作線路：靜默處理，外部電壓改變是正常行為
    if (!main_gpio_output_enabled) {
        ESP_LOGW(TAG, "Main GPIO%d is input-only, skip set LOW", gpio_pin);
        return;
    }
    gpio_set_level(gpio_pin, 0);
}

static void gpio_set_high(void)
{
    // 多端操作線路：靜默處理，外部電壓改變是正常行為
    if (!main_gpio_output_enabled) {
        ESP_LOGW(TAG, "Main GPIO%d is input-only, skip set HIGH", gpio_pin);
        return;
    }
    gpio_set_level(gpio_pin, 1);
}

// 門控制任務（防止外部環境變化導致卡死）
// 檢查是否有GPIO Forward實例正在控制主GPIO（輸入為低電平）
static bool gpio_forward_is_controlling_main_gpio(void)
{
    for (int i = 0; i < gpio_forward_instance_count && i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        gpio_forward_instance_t *inst = &gpio_forward_instances[i];
        // 檢查是否有啟用的實例，輸出為主GPIO，且輸入為低電平
        if (inst->enabled && inst->gpio_out == gpio_pin && inst->gpio_in < GPIO_NUM_MAX) {
            int input_level = gpio_forward_read_level(inst->gpio_in);
            if (input_level == 0) {
                // 輸入為低電平，Forward正在控制主GPIO
                return true;
            }
        }
    }
    return false;
}

// 門控制任務（防止外部環境變化導致卡死）
static void door_open_task(void *pvParameters)
{
    gpio_set_low();
    // 記錄任務開始時間，用於計算實際運行時間
    TickType_t start_time = xTaskGetTickCount();
    TickType_t target_duration = pdMS_TO_TICKS(low_duration_sec * 1000);
    
    while (1) {
        // 檢查Hold狀態
        if (door_hold_active) {
            // Hold 已激活，保持低電平，任務結束
            door_open_task_handle = NULL;
            vTaskDelete(NULL);
            return;
        }
        
        // 檢查是否有GPIO Forward正在控制主GPIO（輸入持續為低電平）
        // 如果有，保持低電平，任務持續運行（不受時間限制）
        if (gpio_forward_is_controlling_main_gpio()) {
            // GPIO Forward正在控制主GPIO，保持低電平，任務繼續運行
            // 不受時間限制，直到Forward輸入變為高電平
            vTaskDelay(pdMS_TO_TICKS(100)); // 每100ms檢查一次
            continue;
        }
        
        // 沒有GPIO Forward控制，檢查是否達到設定的持續時間
        TickType_t elapsed_time = xTaskGetTickCount() - start_time;
        if (elapsed_time >= target_duration) {
            // 達到設定的持續時間，退出循環
            break;
        }
        
        // 注意：不設置絕對最大值限制，因為：
        // 1. Hold功能需要持續保持低電平，可能超過40秒
        // 2. GPIO Forward控制時也需要持續保持低電平，可能超過40秒
        // 3. 正常情況下，low_duration_sec已經限制了運行時間
        // 4. 如果用戶需要更長的時間，應該通過配置low_duration_sec來實現
        
        vTaskDelay(pdMS_TO_TICKS(100)); // 每100ms檢查一次
    }
    
    // 檢查復位前是否還有GPIO Forward正在控制主GPIO
    if (!door_hold_active && !gpio_forward_is_controlling_main_gpio()) {
        // 沒有Hold，也沒有GPIO Forward控制，才復位為高電平
        gpio_set_high();
    }
    door_open_task_handle = NULL;
    vTaskDelete(NULL);
}

// 門控制按鈕回調
static void door_open_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        // 觸摸驗證：檢查釋放位置是否在按鈕上
        if (!button_click_validate(lv_event_get_target(e))) {
            return;
        }
        if (door_open_task_handle != NULL) {
            // 如果任務正在運行，立即釋放（跳過延遲）
            gpio_set_high();
            if (door_open_task_handle != NULL) {
                vTaskDelete(door_open_task_handle);
                door_open_task_handle = NULL;
            }
        } else {
            // 創建新任務（優先級設為3，低於LVGL任務的4，避免搶占LVGL）
            BaseType_t result = xTaskCreate(door_open_task, "door_open", 2048, NULL, 3, &door_open_task_handle);
            if (result != pdPASS) {
                ESP_LOGE(TAG, "Failed to create door_open_task");
                door_open_task_handle = NULL;
            }
        }
        // 重置超時計時器
        if (door_idle_timer) {
            xTimerReset(door_idle_timer, 0);
        }
    }
}

static void door_hold_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        // 觸摸驗證：檢查釋放位置是否在按鈕上
        if (!button_click_validate(lv_event_get_target(e))) {
            return;
        }
        door_hold_active = !door_hold_active;
        if (door_hold_active) {
            gpio_set_low();
            lv_obj_set_style_bg_color(door_hold_btn, lv_color_hex(0xFF0040), 0); // neon-red (激活狀態)
            // 停止超時計時器（Hold 激活時不應該超時）
            if (door_idle_timer) {
                xTimerStop(door_idle_timer, 0);
            }
        } else {
            gpio_set_high();
            lv_obj_set_style_bg_color(door_hold_btn, lv_color_hex(0x1A1A1A), 0); // bg-card (未激活狀態)
            // 重新啟動超時計時器
            if (door_idle_timer) {
                xTimerStart(door_idle_timer, 0);
            }
        }
    }
}

static void door_tml_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        // 觸摸驗證：檢查釋放位置是否在按鈕上
        if (!button_click_validate(lv_event_get_target(e))) {
            return;
        }
        // 切換到終端設定界面（使用超時鎖定，防止死鎖）
        current_state = STATE_TERMINAL_SETTINGS;
        if (lvgl_port_lock(500)) {
            lv_scr_load(settings_screen);
            lvgl_port_unlock();
        }
        // 停止超時計時器和GPIO狀態更新
        if (door_idle_timer) {
            xTimerStop(door_idle_timer, 0);
        }
        if (gpio_status_timer) {
            xTimerStop(gpio_status_timer, 0);
        }
    }
}

// 門控制超時回調
static void door_idle_timer_cb(TimerHandle_t xTimer)
{
    if (current_state == STATE_DOOR_CONTROL) {
        door_hold_active = false;
        gpio_set_high();
        current_state = STATE_LOCKED;
        
        // 停止GPIO狀態更新定時器
        if (gpio_status_timer) {
            xTimerStop(gpio_status_timer, 0);
        }
        
        // 停止光標閃爍
        cursor_blink_stop(&lock_cursor_ctx);
        
        if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
            // 切換到鎖屏界面
            lv_scr_load(lock_screen);
            
            // 清除所有輸入狀態（防止狀態不一致導致當機）
            if (lock_textarea) {
                lv_textarea_set_text(lock_textarea, "");
            }
            if (lock_status_label) {
                lv_label_set_text(lock_status_label, "");
                lv_obj_set_style_text_color(lock_status_label, lv_color_hex(0x00FFFF), 0); // neon-cyan (重置顏色)
            }
            
            // 確保鍵盤可見
            if (lock_keyboard) {
                lv_obj_clear_flag(lock_keyboard, LV_OBJ_FLAG_HIDDEN);
            }
            keyboard_visible = true;
            
            lvgl_port_unlock();
        }
        
        // 清除輸入緩衝區（非LVGL操作，可以在鎖外執行）
        lock_input_len = 0;
        memset(lock_input_buffer, 0, sizeof(lock_input_buffer));
        
        // 重置黑屏定時器
        if (screen_off_timer) {
            xTimerReset(screen_off_timer, 0);
        }
        
        // 如果屏幕已黑屏，喚醒屏幕
        if (screen_off) {
            bsp_display_set_brightness(100);
            screen_off = false;
        }
    }
}

// GPIO狀態更新回調
// 立即更新GPIO狀態顯示（可在任何地方調用，用於即時反映GPIO變化）
static void update_gpio_status_display(void)
{
    if (current_state == STATE_DOOR_CONTROL && door_gpio_status_label) {
        // 使用超時鎖定（100ms），避免無限等待導致卡死
        if (lvgl_port_lock(500)) {
            // 在LVGL鎖定後讀取GPIO，確保操作安全
            int level = gpio_read_level();
            char status_text[64];
            snprintf(status_text, sizeof(status_text), "IO DOOR%d: %s", gpio_pin, level ? "HIGH" : "RELEASE");
            
            lv_label_set_text(door_gpio_status_label, status_text);
            lv_obj_set_style_text_color(door_gpio_status_label, level ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0000), 0);
            
            lvgl_port_unlock();
        }
        // 如果鎖定失敗，靜默跳過本次更新，避免影響系統穩定性
    }
}

static void gpio_status_timer_cb(TimerHandle_t xTimer)
{
    // 使用非阻塞鎖定，避免在定時器回調中長時間等待
    // 如果LVGL被鎖定（例如在鎖屏界面），跳過本次更新，避免死鎖
    update_gpio_status_display();
}

// 鎖屏密碼驗證函數（統一驗證邏輯）
static void lock_verify_password(void)
{
    // 只在鎖屏狀態下驗證，避免狀態不一致
    if (current_state != STATE_LOCKED) {
        return;
    }
    
    const char *text = lv_textarea_get_text(lock_textarea);
    if (!text) {
        return;
    }
    
    lock_input_len = strlen(text);
    strncpy(lock_input_buffer, text, MAX_PASSWORD_LEN);
    lock_input_buffer[MAX_PASSWORD_LEN] = '\0';
    
    // 驗證密碼
    if (lock_input_len >= MIN_PASSWORD_LEN && lock_input_len <= MAX_PASSWORD_LEN) {
        if (strcmp(lock_input_buffer, stored_password) == 0) {
            // 密碼正確，解鎖（使用超時鎖定，防止死鎖）
            current_state = STATE_DOOR_CONTROL;
            if (lvgl_port_lock(500)) {
                lv_scr_load(door_screen);
                // 清除輸入（必須在持有鎖的情況下操作LVGL對象）
                lv_textarea_set_text(lock_textarea, "");
                lv_label_set_text(lock_status_label, "");
                lvgl_port_unlock();
            }
            // 啟動超時計時器和GPIO狀態更新
            if (door_idle_timer) {
                xTimerStart(door_idle_timer, 0);
            }
            if (gpio_status_timer) {
                xTimerStart(gpio_status_timer, 0);
            }
            // 清除輸入緩衝區（非LVGL操作，可以在鎖外執行）
            lock_input_len = 0;
            memset(lock_input_buffer, 0, sizeof(lock_input_buffer));
            } else {
                // 密碼錯誤（Neon風格：紅色霓虹效果）
                if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
                lv_label_set_text(lock_status_label, "Wrong Password");
                lv_obj_set_style_text_color(lock_status_label, lv_color_hex(0xFF0040), 0); // neon-red
                lv_textarea_set_text(lock_textarea, "");
                    lvgl_port_unlock();
                }
                lock_input_len = 0;
                memset(lock_input_buffer, 0, sizeof(lock_input_buffer));
            }
        } else {
            // 長度無效（Neon風格：黃色霓虹效果）
            if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
            lv_label_set_text(lock_status_label, "Invalid Length");
            lv_obj_set_style_text_color(lock_status_label, lv_color_hex(0xFFFF00), 0); // neon-yellow
            lv_textarea_set_text(lock_textarea, "");
                lvgl_port_unlock();
            }
            lock_input_len = 0;
            memset(lock_input_buffer, 0, sizeof(lock_input_buffer));
        }
}

// 公共化光標閃爍系統：更新顯示（根據模式智能處理明文/星號）
static void cursor_blink_update_display(cursor_blink_ctx_t *ctx)
{
    if (!ctx || !ctx->textarea || !ctx->display_label) {
        return;
    }
    
    // 必須在持有LVGL鎖的情況下訪問LVGL對象
    // 使用超時鎖定（100ms），如果無法獲取鎖則跳過本次更新（避免死鎖）
    if (!lvgl_port_lock(500)) {
        return; // 無法獲取鎖，跳過本次更新（LVGL任務可能還沒準備好）
    }
    
    // 再次檢查對象有效性（在持有鎖後檢查，確保對象仍然有效）
    if (!ctx->textarea || !ctx->display_label) {
        lvgl_port_unlock();
        return;
    }
    
    // 檢查對象是否仍然有效（防止對象被刪除）
    if (!lv_obj_is_valid(ctx->textarea) || !lv_obj_is_valid(ctx->display_label)) {
        lvgl_port_unlock();
        return;
    }
    
    const char *text = lv_textarea_get_text(ctx->textarea);
    if (!text) {
        text = "";
    }
    
    int text_len = strlen(text);
    int cursor_pos = lv_textarea_get_cursor_pos(ctx->textarea);
    if (cursor_pos < 0) cursor_pos = 0;
    if (cursor_pos > text_len) cursor_pos = text_len;
    
    // 構建顯示字符串（根據模式：明文或星號）
    char display[MAX_PASSWORD_LEN + 2];
    int display_idx = 0;
    
    for (int i = 0; i < text_len; i++) {
        if (i == cursor_pos && ctx->cursor_visible) {
            // 在光標位置插入閃爍標記（在字符前）
            display[display_idx++] = '|';
        }
        // 根據模式顯示字符或星號
        if (ctx->mode == CURSOR_DISPLAY_MODE_PLAINTEXT) {
            display[display_idx++] = text[i];
        } else {
            display[display_idx++] = '*';
        }
    }
    
    // 如果光標在末尾，添加閃爍標記
    if (cursor_pos == text_len && ctx->cursor_visible) {
        display[display_idx++] = '|';
    }
    
    display[display_idx] = '\0';
    
    // 更新顯示
    lv_label_set_text(ctx->display_label, display);
    lv_obj_set_style_text_color(ctx->display_label, lv_color_hex(0x00FFFF), 0); // neon-cyan (正常狀態)
    
    lvgl_port_unlock();
}

// 公共化光標閃爍系統：定時器回調（支持多個實例）
static void cursor_blink_timer_cb(TimerHandle_t xTimer)
{
    // 從定時器ID獲取上下文指針
    cursor_blink_ctx_t *ctx = (cursor_blink_ctx_t *)pvTimerGetTimerID(xTimer);
    if (!ctx || !ctx->active) {
        return;
    }
    
    // 檢查對象是否有效（防止在對象還沒初始化時觸發）
    if (!ctx->textarea || !ctx->display_label) {
        return;
    }
    
    // 檢查當前屏幕是否是鎖屏（只允許在鎖屏時閃爍）
    // 這是一個安全檢查，防止在錯誤的屏幕時觸發
    if (ctx == &lock_cursor_ctx && current_state != STATE_LOCKED) {
        // 如果不在鎖屏狀態，停止定時器
        xTimerStop(xTimer, 0);
        return;
    }
    
    ctx->cursor_visible = !ctx->cursor_visible;
    cursor_blink_update_display(ctx);
}

// 公共化光標閃爍系統：啟動閃爍
static void cursor_blink_start(cursor_blink_ctx_t *ctx)
{
    if (!ctx || !ctx->active) {
        return;
    }
    
    if (ctx->blink_timer) {
        xTimerStart(ctx->blink_timer, 0);
    }
    ctx->cursor_visible = true;
    cursor_blink_update_display(ctx);
}

// 公共化光標閃爍系統：停止閃爍
static void cursor_blink_stop(cursor_blink_ctx_t *ctx)
{
    if (!ctx) {
        return;
    }
    
    if (ctx->blink_timer) {
        xTimerStop(ctx->blink_timer, 0);
    }
    ctx->cursor_visible = false;
    
    // 更新顯示（不顯示光標）
    if (ctx->textarea && ctx->display_label) {
        // 必須在持有LVGL鎖的情況下訪問LVGL對象
        if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
            const char *text = lv_textarea_get_text(ctx->textarea);
            if (!text) text = "";
            int text_len = strlen(text);
            
            char display[MAX_PASSWORD_LEN + 1];
            if (ctx->mode == CURSOR_DISPLAY_MODE_PLAINTEXT) {
                strncpy(display, text, MAX_PASSWORD_LEN);
                display[text_len] = '\0';
            } else {
                memset(display, '*', text_len);
                display[text_len] = '\0';
            }
            
            lv_label_set_text(ctx->display_label, display);
            lv_obj_set_style_text_color(ctx->display_label, lv_color_hex(0x00FFFF), 0);
            
            lvgl_port_unlock();
        }
    }
}

// 公共化光標閃爍系統：初始化上下文
static void cursor_blink_init(cursor_blink_ctx_t *ctx, lv_obj_t *textarea, lv_obj_t *display_label, 
                               lv_obj_t *keyboard, cursor_display_mode_t mode, const char *timer_name)
{
    if (!ctx || !textarea || !display_label || !keyboard) {
        return;
    }
    
    ctx->textarea = textarea;
    ctx->display_label = display_label;
    ctx->keyboard = keyboard;
    ctx->mode = mode;
    ctx->cursor_visible = false;
    ctx->active = true;
    
    // 創建閃爍定時器（每500ms閃爍一次）
    ctx->blink_timer = xTimerCreate(timer_name, pdMS_TO_TICKS(500),
                                    pdTRUE, (void *)ctx, cursor_blink_timer_cb);
    if (ctx->blink_timer == NULL) {
        ESP_LOGE(TAG, "Failed to create cursor blink timer: %s", timer_name);
        ctx->active = false;
    }
}

// 前向聲明
static void input_modal_keyboard_event_cb(lv_event_t *e);

// 公共化光標閃爍系統：鍵盤事件處理（檢測左右箭頭按鈕）
static void cursor_blink_keyboard_event_cb(lv_event_t *e, cursor_blink_ctx_t *ctx)
{
    if (!ctx || !ctx->active) {
        return;
    }
    
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t *target = lv_event_get_target(e);
    
    if (target != ctx->keyboard) {
        return;
    }
    
    if (code == LV_EVENT_VALUE_CHANGED) {
        // 鍵盤值改變，停止光標閃爍（輸入變化時不顯示光標）
        cursor_blink_stop(ctx);
    } else if (code == LV_EVENT_CLICKED) {
        // 監聽按鈕點擊事件，檢測左右箭頭
        uint16_t btn_id = lv_btnmatrix_get_selected_btn(target);
        if (btn_id != LV_BTNMATRIX_BTN_NONE) {
            // 鍵盤映射：0-2(第一行), 3-5(第二行), 6-8(第三行), 9-11(第四行), 12-13(第五行)
            // 左箭頭是索引9，右箭頭是索引11
            if (btn_id == 9 || btn_id == 11) {
                // 左右箭頭被點擊，等待光標位置更新後啟動光標閃爍
                vTaskDelay(pdMS_TO_TICKS(50));
                cursor_blink_start(ctx);
            } else {
                // 其他按鈕，停止光標閃爍
                cursor_blink_stop(ctx);
            }
        }
    }
}

// 鎖屏鍵盤事件回調（處理輸入變化和密碼驗證）
static void lock_keyboard_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    
    // 使用公共化光標閃爍系統處理鍵盤事件
    cursor_blink_keyboard_event_cb(e, &lock_cursor_ctx);
    
    // 重置黑屏定時器（用戶有輸入）
    if (screen_off_timer) {
        xTimerReset(screen_off_timer, 0);
    }
    
    // 如果屏幕已黑屏，喚醒屏幕
    if (screen_off) {
        bsp_display_set_brightness(100);
        screen_off = false;
    }
    
    if (code == LV_EVENT_VALUE_CHANGED) {
        // 鍵盤值改變，更新顯示（不顯示光標，因為是輸入變化）
        const char *text = lv_textarea_get_text(lock_textarea);
        if (!text) {
            return;
        }
        lock_input_len = strlen(text);
        strncpy(lock_input_buffer, text, MAX_PASSWORD_LEN);
        lock_input_buffer[MAX_PASSWORD_LEN] = '\0';
        
        // 更新顯示（星號）
        char display[MAX_PASSWORD_LEN + 1];
        memset(display, '*', lock_input_len);
        display[lock_input_len] = '\0';
        lv_label_set_text(lock_status_label, display);
        lv_obj_set_style_text_color(lock_status_label, lv_color_hex(0x00FFFF), 0); // neon-cyan (正常狀態)
        
        // 如果密碼大於3位，且輸入長度等於設定密碼長度，自動驗證
        // 只在鎖屏狀態下自動驗證，避免狀態不一致
        if (current_state == STATE_LOCKED) {
            size_t stored_pwd_len = strlen(stored_password);
            if (stored_pwd_len > 3 && lock_input_len == stored_pwd_len) {
                // 自動觸發驗證
                cursor_blink_stop(&lock_cursor_ctx);
                lock_verify_password();
            }
        }
    } else if (code == LV_EVENT_READY) {
        // 確認按鈕被按下（鍵盤的確認按鈕）
        cursor_blink_stop(&lock_cursor_ctx);
        lock_verify_password();
    } else if (code == LV_EVENT_CANCEL) {
        // 取消按鈕被按下（鍵盤的取消按鈕）
        cursor_blink_stop(&lock_cursor_ctx);
        // 注意：LVGL事件回調在LVGL任務中執行，理論上不需要加鎖
        // 但為了安全起見，使用超時鎖定防止死鎖
        if (lvgl_port_lock(500)) {
        lv_textarea_set_text(lock_textarea, "");
            lv_label_set_text(lock_status_label, "");
            lvgl_port_unlock();
        }
        lock_input_len = 0;
        memset(lock_input_buffer, 0, sizeof(lock_input_buffer));
    } else if (code == LV_EVENT_CLICKED) {
        // 監聽按鈕點擊事件
        lv_obj_t *target = lv_event_get_target(e);
        if (target == lock_keyboard) {
            // 獲取當前選中的按鈕索引
            uint16_t btn_id = lv_btnmatrix_get_selected_btn(target);
            if (btn_id != LV_BTNMATRIX_BTN_NONE) {
                if (btn_id == 13) {
                    // 確認按鈕被點擊，觸發驗證
                    cursor_blink_stop(&lock_cursor_ctx);
                    lock_verify_password();
                }
            }
        }
    }
}

// 創建鎖屏界面（使用LVGL鍵盤組件，提升快速輸入靈敏性）
static void create_lock_screen(void)
{
    lock_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(lock_screen, lv_color_hex(0x0A0A0A), 0); // bg-dark (Neon風格)
    lv_obj_set_style_bg_opa(lock_screen, LV_OPA_COVER, 0);
    lv_obj_clear_flag(lock_screen, LV_OBJ_FLAG_SCROLLABLE);
    // 添加全屏觸控事件（觸摸鎖屏時顯示鍵盤）
    lv_obj_add_event_cb(lock_screen, lock_screen_touch_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(lock_screen, lock_screen_touch_cb, LV_EVENT_PRESSED, NULL);
    
    // 標題（Neon風格：粉紅色霓虹效果）
    lv_obj_t *title = lv_label_create(lock_screen);
    lv_label_set_text(title, "Neon Access");
    lv_obj_set_style_text_color(title, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 30);
    
    // 密碼顯示（Neon風格：青色霓虹效果）
    lock_status_label = lv_label_create(lock_screen);
    lv_label_set_text(lock_status_label, "");
    lv_obj_set_style_text_color(lock_status_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_set_style_text_font(lock_status_label, &lv_font_montserrat_16, 0);
    lv_obj_align(lock_status_label, LV_ALIGN_CENTER, 0, -100);
    
    // 創建隱藏的輸入框（用於鍵盤輸入）
    lock_textarea = lv_textarea_create(lock_screen);
    lv_textarea_set_max_length(lock_textarea, MAX_PASSWORD_LEN);
    lv_textarea_set_accepted_chars(lock_textarea, "0123456789"); // 只接受數字
    lv_textarea_set_one_line(lock_textarea, true);
    lv_obj_set_size(lock_textarea, 1, 1); // 最小尺寸
    lv_obj_set_pos(lock_textarea, -100, -100); // 移到屏幕外（隱藏）
    lv_obj_set_style_bg_opa(lock_textarea, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_opa(lock_textarea, LV_OPA_TRANSP, 0);
    lv_obj_set_style_text_opa(lock_textarea, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(lock_textarea, LV_OBJ_FLAG_CLICKABLE); // 不可點擊
    
    // 創建全屏數字鍵盤（用盡空間，高效輸入，關乎生命安全）
    lock_keyboard = lv_keyboard_create(lock_screen);
    // 使用自定義映射（隱藏負數和小數點，只保留數字和必要功能鍵）
    lv_keyboard_set_map(lock_keyboard, LV_KEYBOARD_MODE_USER_1, kb_map_num_custom, kb_ctrl_num_custom);
    lv_keyboard_set_mode(lock_keyboard, LV_KEYBOARD_MODE_USER_1);
    lv_keyboard_set_textarea(lock_keyboard, lock_textarea);
    // 鍵盤佔用底部大部分空間（與模態輸入相同的優化）
    int keyboard_height = EXAMPLE_LCD_V_RES - 150; // 標題和狀態顯示區域
    lv_obj_set_size(lock_keyboard, EXAMPLE_LCD_H_RES, keyboard_height);
    lv_obj_align(lock_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    // 鍵盤始終顯示（媒體功能已移除）
    keyboard_visible = true;
    
    // 優化鍵盤樣式（Neon風格：深色背景）
    static lv_style_t lock_kb_style;
    lv_style_init(&lock_kb_style);
    lv_style_set_pad_all(&lock_kb_style, 12);
    lv_style_set_bg_color(&lock_kb_style, lv_color_hex(0x0A0A0A)); // bg-dark
    lv_obj_add_style(lock_keyboard, &lock_kb_style, 0);
    
    // 優化鍵盤按鈕樣式（Neon風格：卡片背景色，青色文字）
    static lv_style_t lock_kb_btn_style;
    lv_style_init(&lock_kb_btn_style);
    lv_style_set_pad_all(&lock_kb_btn_style, 20); // 更大的內邊距，增加觸摸區域
    lv_style_set_bg_color(&lock_kb_btn_style, lv_color_hex(0x1A1A1A)); // bg-card
    #if LV_FONT_MONTSERRAT_24
    lv_style_set_text_font(&lock_kb_btn_style, &lv_font_montserrat_24);
    #else
    lv_style_set_text_font(&lock_kb_btn_style, &lv_font_montserrat_20);
    #endif
    lv_style_set_text_color(&lock_kb_btn_style, lv_color_hex(0x00FFFF)); // neon-cyan
    lv_obj_add_style(lock_keyboard, &lock_kb_btn_style, LV_PART_ITEMS);
    
    // 按下狀態樣式（Neon風格：亮藍色霓虹反饋，配合淺背景）
    static lv_style_t lock_kb_btn_pressed_style;
    lv_style_init(&lock_kb_btn_pressed_style);
    lv_style_set_bg_color(&lock_kb_btn_pressed_style, lv_color_hex(0x89FFFF)); // bright-blue (深天藍)
    lv_obj_add_style(lock_keyboard, &lock_kb_btn_pressed_style, (lv_style_selector_t)(LV_PART_ITEMS | LV_STATE_PRESSED));
    
    // 添加鍵盤事件回調
    lv_obj_add_event_cb(lock_keyboard, lock_keyboard_event_cb, LV_EVENT_ALL, NULL);
    
    // 初始化鎖屏光標閃爍上下文（星號遮罩模式）
    // 注意：定時器創建後不會自動啟動，只有在用戶輸入時才會啟動
    cursor_blink_init(&lock_cursor_ctx, lock_textarea, lock_status_label, 
                      lock_keyboard, CURSOR_DISPLAY_MODE_MASKED, "lock_cursor_blink");
    
    // 確保定時器不會自動啟動（防止在鎖屏還沒完全準備好時觸發）
    if (lock_cursor_ctx.blink_timer) {
        xTimerStop(lock_cursor_ctx.blink_timer, 0);
    }
    
    // 創建黑屏定時器（20秒無輸入後黑屏）
    // 注意：定時器在app_main中啟動，這裡只創建
    screen_off_timer = xTimerCreate("screen_off", pdMS_TO_TICKS(20000),
                                     pdFALSE, NULL, screen_off_timer_cb);
}

// 創建門控制界面
static void create_door_screen(void)
{
    door_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(door_screen, lv_color_hex(0x0A0A0A), 0); // bg-dark
    lv_obj_clear_flag(door_screen, LV_OBJ_FLAG_SCROLLABLE);
    
    // 標題（Neon風格：霓虹效果）
    lv_obj_t *title = lv_label_create(door_screen);
    lv_label_set_text(title, "Ventilation Door Control");
    lv_obj_set_style_text_color(title, lv_color_hex(0x89FFFF), 0); // neon-cyan
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);
    
    // GPIO狀態顯示（Neon風格：綠色/紅色霓虹效果）
    door_gpio_status_label = lv_label_create(door_screen);
    char status_text[64];
    int level = gpio_read_level();
    snprintf(status_text, sizeof(status_text), "IO DOOR%d: %s", gpio_pin, level ? "HIGH" : "RELEASE");
    lv_label_set_text(door_gpio_status_label, status_text);
    lv_obj_set_style_text_color(door_gpio_status_label, level ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0040), 0); // neon-green / neon-red
    lv_obj_set_style_text_font(door_gpio_status_label, &lv_font_montserrat_12, 0);
    lv_obj_align(door_gpio_status_label, LV_ALIGN_TOP_MID, 0, 40);
    
    // Open按鈕（Neon風格：青色霓虹效果）
    door_open_btn = lv_btn_create(door_screen);
    lv_obj_set_size(door_open_btn, 200, 100);
    lv_obj_align(door_open_btn, LV_ALIGN_CENTER, 0, -100);
    lv_obj_set_style_bg_color(door_open_btn, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_t *open_label = lv_label_create(door_open_btn);
    char open_text[32];
    snprintf(open_text, sizeof(open_text), "Open (%ds)", low_duration_sec);
    lv_label_set_text(open_label, open_text);
    lv_obj_set_style_text_color(open_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_set_style_text_font(open_label, &lv_font_montserrat_16, 0);
    lv_obj_center(open_label);
    lv_obj_add_event_cb(door_open_btn, button_pressed_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(door_open_btn, door_open_btn_cb, LV_EVENT_CLICKED, NULL);
    
    // Hold按鈕（Neon風格：紫色霓虹效果）
    door_hold_btn = lv_btn_create(door_screen);
    lv_obj_set_size(door_hold_btn, 200, 100);
    lv_obj_align(door_hold_btn, LV_ALIGN_CENTER, 0, 20);
    lv_obj_set_style_bg_color(door_hold_btn, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_t *hold_label = lv_label_create(door_hold_btn);
    lv_label_set_text(hold_label, "Hold");
    lv_obj_set_style_text_color(hold_label, lv_color_hex(0x00d5ff), 0); // neon-dark-blue
    lv_obj_set_style_text_font(hold_label, &lv_font_montserrat_16, 0);
    lv_obj_center(hold_label);
    lv_obj_add_event_cb(door_hold_btn, button_pressed_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(door_hold_btn, door_hold_btn_cb, LV_EVENT_CLICKED, NULL);
    
    // Tml按鈕（Neon風格：粉紅色霓虹效果）
    door_tml_btn = lv_btn_create(door_screen);
    lv_obj_set_size(door_tml_btn, 200, 100);
    lv_obj_align(door_tml_btn, LV_ALIGN_CENTER, 0, 140);
    lv_obj_set_style_bg_color(door_tml_btn, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_t *tml_label = lv_label_create(door_tml_btn);
    lv_label_set_text(tml_label, "Terminal");
    lv_obj_set_style_text_color(tml_label, lv_color_hex(0xFF00FF), 0); // neon-pink
    lv_obj_set_style_text_font(tml_label, &lv_font_montserrat_16, 0);
    lv_obj_center(tml_label);
    lv_obj_add_event_cb(door_tml_btn, button_pressed_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(door_tml_btn, door_tml_btn_cb, LV_EVENT_CLICKED, NULL);
}

// 設定界面回調
static void settings_back_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        // 觸摸驗證：檢查釋放位置是否在按鈕上
        if (!button_click_validate(lv_event_get_target(e))) {
            return;
        }
        current_state = STATE_DOOR_CONTROL;
        if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
            lv_scr_load(door_screen);
            // 更新Open按鈕文字
            if (door_open_btn) {
                lv_obj_t *open_label = lv_obj_get_child(door_open_btn, 0);
                if (open_label) {
                    char open_text[32];
                    snprintf(open_text, sizeof(open_text), "Open (%ds)", low_duration_sec);
                    lv_label_set_text(open_label, open_text);
                }
            }
            // 更新GPIO狀態顯示
            if (door_gpio_status_label) {
                int level = gpio_read_level();
                char status_text[64];
                snprintf(status_text, sizeof(status_text), "IO DOOR%d: %s", gpio_pin, level ? "HIGH" : "RELEASE");
                lv_label_set_text(door_gpio_status_label, status_text);
                lv_obj_set_style_text_color(door_gpio_status_label, level ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0040), 0); // neon-green / neon-red
            }
            lvgl_port_unlock();
        }
        if (door_idle_timer) {
            xTimerStart(door_idle_timer, 0);
        }
        if (gpio_status_timer) {
            xTimerStart(gpio_status_timer, 0);
        }
    }
}

static void settings_gpio_changed_cb(lv_event_t *e)
{
    lv_obj_t *dropdown = lv_event_get_target(e);
    uint32_t sel = lv_dropdown_get_selected(dropdown);
    // Waveshare ESP32-S3-Touch-LCD-3.5B 官方可用GPIO
    // 已使用的GPIO: 1,2,3,4(LCD DATA), 5(LCD SCLK), 6(LCD BL), 7(I2C SCL), 8(I2C SDA), 
    //               9,10,11(SD卡), 12(LCD CS), 13,14,15,16(I2S音頻), 44(I2S MCLK)
    // 不建議使用: 0,3,19,20,26-32(flash/PSRAM), 45,46(特殊功能)
    // 可用GPIO: 17,18,21,33,34,35,36,37,38,39,40,41,42,43,47,48
    // 根據ESP32-S3-Touch-LCD-3.5B官方文檔和BSP分析，排除已佔用的GPIO：
    // 已佔用：LCD(1-6,12), I2C(7-8), SD卡(9-11), I2S(13-16,44), BOOT(0), USB(19-20)
    // 可用GPIO：17, 18, 21, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 45, 46, 47, 48
    gpio_num_t gpio_pins[] = {
        GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_21,
        GPIO_NUM_33, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42, GPIO_NUM_43,
        GPIO_NUM_47, GPIO_NUM_48
    };
    if (sel < sizeof(gpio_pins) / sizeof(gpio_pins[0])) {
        gpio_num_t pin = gpio_pins[sel];
        esp_err_t err = main_gpio_switch_to(pin);
        if (err != ESP_OK) {
            for (int i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
                if (gpio_pins[i] == gpio_pin) {
                    lv_dropdown_set_selected(dropdown, i);
                    break;
                }
            }
            return;
        }
        if (door_gpio_status_label) {
            int level = gpio_read_level();
            char status_text[64];
            snprintf(status_text, sizeof(status_text), "IO DOOR%d: %s", gpio_pin, level ? "HIGH" : "RELEASE");
            if (lvgl_port_lock(500)) {
                lv_label_set_text(door_gpio_status_label, status_text);
                lv_obj_set_style_text_color(door_gpio_status_label, level ? lv_color_hex(0x00FF00) : lv_color_hex(0xFF0040), 0);
                lvgl_port_unlock();
            }
        }
    }
}

static void settings_duration_changed_cb(lv_event_t *e)
{
    lv_obj_t *dropdown = lv_event_get_target(e);
    uint32_t sel = lv_dropdown_get_selected(dropdown);
    int duration = (int)sel + MIN_LOW_DURATION_SEC; // 1-40秒
    if (duration >= MIN_LOW_DURATION_SEC && duration <= MAX_LOW_DURATION_SEC) {
        nvs_save_duration(duration);
        // 更新Open按鈕文字
        if (door_open_btn) {
            lv_obj_t *open_label = lv_obj_get_child(door_open_btn, 0);
            if (open_label) {
                char open_text[32];
                snprintf(open_text, sizeof(open_text), "Open (%ds)", low_duration_sec);
                lv_label_set_text(open_label, open_text);
            }
        }
    }
}

static void settings_gpio_mode_changed_cb(lv_event_t *e)
{
    lv_obj_t *dropdown = lv_event_get_target(e);
    uint32_t sel = lv_dropdown_get_selected(dropdown);
    if (sel <= GPIO_MODE_FLOATING) {
        gpio_mode_type_t mode = (gpio_mode_type_t)sel;
        nvs_save_gpio_mode(mode);
        gpio_control_init(); // 重新初始化GPIO配置
        
        // 更新裝置資訊顯示
        if (info_label) {
            char info_text[512];
            esp_chip_info_t chip_info;
            esp_chip_info(&chip_info);
            const char *mode_str[] = {"Pull-up", "Open-Drain", "Floating"};
            snprintf(info_text, sizeof(info_text),
                "Neon Access Terminal\n"
                "Device Info:\n"
                "Chip: S3 35B\n"
                "Cores: %d\n"
                "CPU: %d MHz\n"
                "Flash: %d MB\n"
                "GPIO: %d\n"
                "Mode: %s\n"
                "Duration: %ds\n"
                "Pwd Len: %d",
                chip_info.cores,
                240,
                16,
                gpio_pin,
                mode_str[gpio_mode],
                low_duration_sec,
                (int)strlen(stored_password));
            if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
                lv_label_set_text(info_label, info_text);
                lvgl_port_unlock();
            }
        }
    }
}

static void settings_pwd_save_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        // 觸摸驗證：檢查釋放位置是否在按鈕上
        if (!button_click_validate(lv_event_get_target(e))) {
            return;
        }
        const char *pwd = lv_textarea_get_text(pwd_input);
        // 驗證密碼
        int len = strlen(pwd);
        bool is_valid = true;
        for (int i = 0; i < len; i++) {
            if (pwd[i] < '0' || pwd[i] > '9') {
                is_valid = false;
                break;
            }
        }
        
        if (len < MIN_PASSWORD_LEN || len > MAX_PASSWORD_LEN || !is_valid) {
            char error_msg[64];
            snprintf(error_msg, sizeof(error_msg), "Invalid! Must be %d-%d digits", MIN_PASSWORD_LEN, MAX_PASSWORD_LEN);
            lv_label_set_text(info_label, error_msg);
            lv_obj_set_style_text_color(info_label, lv_color_hex(0xFFFF00), 0); // neon-yellow (錯誤提示)
            return;
        }
        
        // 驗證通過，保存密碼
        nvs_save_password(pwd);
        strncpy(stored_password, pwd, MAX_PASSWORD_LEN);
        stored_password[MAX_PASSWORD_LEN] = '\0';
        char success_msg[64];
        snprintf(success_msg, sizeof(success_msg), "Password Saved (%d digits)", len);
        lv_label_set_text(info_label, success_msg);
        lv_obj_set_style_text_color(info_label, lv_color_hex(0x00FF00), 0); // neon-green (成功提示)
    }
}

// GPIO Forward多實例回調函數
static void gpio_forward_instance_enable_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_VALUE_CHANGED) {
        lv_obj_t *switch_obj = lv_event_get_target(e);
        int instance_idx = (int)(intptr_t)lv_event_get_user_data(e);
        
        // 驗證實例索引範圍（嚴格檢查）
        if (instance_idx < 0 || instance_idx >= gpio_forward_instance_count || instance_idx >= GPIO_FORWARD_MAX_INSTANCES) {
            ESP_LOGE(TAG, "GPIO Forward: Invalid instance index %d in enable_cb", instance_idx);
            return;
        }
        
        bool was_enabled = gpio_forward_instances[instance_idx].enabled;
        bool enabled = lv_obj_has_state(switch_obj, LV_STATE_CHECKED);
        
        // 檢查實例配置是否有效
        gpio_forward_instance_t *inst = &gpio_forward_instances[instance_idx];
        if (enabled && (inst->gpio_in >= GPIO_NUM_MAX || inst->gpio_out >= GPIO_NUM_MAX)) {
            ESP_LOGE(TAG, "GPIO Forward: Cannot enable instance %d - invalid GPIO configuration (in=%d, out=%d)", 
                     instance_idx, inst->gpio_in, inst->gpio_out);
            // 恢復開關狀態
            lv_obj_clear_state(switch_obj, LV_STATE_CHECKED);
            return;
        }
        
        gpio_forward_instances[instance_idx].enabled = enabled;
        
        // 檢查此實例是否使用了主系統GPIO
        bool uses_main_gpio = (inst->gpio_in == gpio_pin || inst->gpio_out == gpio_pin);
        
        // 如果任務不存在，需要創建任務（但不在LVGL任務中直接創建，避免死鎖）
        // 設置標誌，讓gpio_forward_task在非LVGL任務中執行初始化
        // 如果任務不存在，gpio_forward_reconfig_gpio 會創建任務
        gpio_forward_reinit_pending = true;
        
        mark_forward_dirty();
        
        // 如果任務不存在但現在有啟用的實例，需要創建任務
        // 注意：不能在LVGL任務中直接創建任務（可能導致死鎖），所以設置標誌
        // 但如果任務不存在，標誌無法被處理，所以需要特殊處理
        // 重要：使用異步方式創建任務，避免在LVGL任務中阻塞
        if (gpio_forward_task_handle == NULL && enabled && inst->gpio_in < GPIO_NUM_MAX && inst->gpio_out < GPIO_NUM_MAX) {
            // 任務不存在，但現在有啟用的實例，需要創建任務
            // 注意：gpio_forward_init() 中的 vTaskDelay 會阻塞LVGL任務，但這是可接受的（200ms）
            // 因為這只在任務不存在時發生（系統啟動時或所有實例被禁用後重新啟用）
            ESP_LOGI(TAG, "GPIO Forward: Task not exists, creating task via gpio_forward_init()");
            gpio_forward_init();
            
            // 檢查任務是否成功創建
            if (gpio_forward_task_handle == NULL) {
                ESP_LOGE(TAG, "GPIO Forward: Failed to create task, disabling instance %d", instance_idx);
                // 任務創建失敗，恢復狀態
                gpio_forward_instances[instance_idx].enabled = false;
                lv_obj_clear_state(switch_obj, LV_STATE_CHECKED);
                // 嘗試保存修正後的配置
                nvs_save_gpio_forward_all_simple();
                return;
            }
        }
        
        // 如果實例被禁用且使用了主系統GPIO，恢復主系統GPIO配置
        // 注意：gpio_control_init() 是安全的，因為它只配置GPIO，不涉及任務操作
        if (was_enabled && !enabled && uses_main_gpio) {
            ESP_LOGI(TAG, "GPIO Forward: Restoring main system GPIO%d configuration after Forward disable", gpio_pin);
            gpio_control_init();  // 恢復主系統GPIO配置
        }
    }
}

static void gpio_forward_instance_in_changed_cb(lv_event_t *e)
{
    lv_obj_t *dropdown = lv_event_get_target(e);
    uint32_t sel = lv_dropdown_get_selected(dropdown);
    int instance_idx = (int)(intptr_t)lv_event_get_user_data(e);
    
    // 驗證實例索引範圍
    if (instance_idx < 0 || instance_idx >= gpio_forward_instance_count || instance_idx >= GPIO_FORWARD_MAX_INSTANCES) {
        ESP_LOGE(TAG, "GPIO Forward: Invalid instance index %d in in_changed_cb", instance_idx);
        return;
    }
    
    gpio_num_t gpio_pins[] = {
        GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_21,
        GPIO_NUM_33, GPIO_NUM_34, GPIO_NUM_35, GPIO_NUM_36, GPIO_NUM_37, GPIO_NUM_38,
        GPIO_NUM_39, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42, GPIO_NUM_43,
        GPIO_NUM_47, GPIO_NUM_48
    };
    
    // 驗證選擇索引範圍
    if (sel >= sizeof(gpio_pins) / sizeof(gpio_pins[0])) {
        ESP_LOGE(TAG, "GPIO Forward: Invalid selection index %lu in in_changed_cb", (unsigned long)sel);
        // 恢復原來的選擇
        if (gpio_forward_instances[instance_idx].gpio_in < GPIO_NUM_MAX) {
            for (int i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
                if (gpio_pins[i] == gpio_forward_instances[instance_idx].gpio_in) {
                    lv_dropdown_set_selected(dropdown, i);
                    break;
                }
            }
        }
        return;
    }
    
    gpio_num_t new_gpio_in = gpio_pins[sel];
    gpio_num_t current_gpio_out = gpio_forward_instances[instance_idx].gpio_out;
    
    // 衝突檢測
    const char *conflict_reason = NULL;
    if (gpio_forward_check_conflict(instance_idx, new_gpio_in, current_gpio_out, &conflict_reason)) {
        ESP_LOGW(TAG, "GPIO Forward instance %d: Cannot set input GPIO%d - %s", 
                 instance_idx, new_gpio_in, conflict_reason ? conflict_reason : "Unknown conflict");
        // 恢復原來的選擇（通過重新設置dropdown）
        if (gpio_forward_instances[instance_idx].gpio_in < GPIO_NUM_MAX) {
            for (int i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
                if (gpio_pins[i] == gpio_forward_instances[instance_idx].gpio_in) {
                    lv_dropdown_set_selected(dropdown, i);
                    break;
                }
            }
        }
        return;
    }
    
    // 更新GPIO IN（數據已驗證）
    gpio_forward_instances[instance_idx].gpio_in = new_gpio_in;
    
    // 不在LVGL回調中直接調用gpio_forward_init()，避免死鎖
    // 設置標誌，讓gpio_forward_task在非LVGL任務中執行初始化
    gpio_forward_reinit_pending = true;
    
    mark_forward_dirty();
}

static void gpio_forward_instance_out_changed_cb(lv_event_t *e)
{
    lv_obj_t *dropdown = lv_event_get_target(e);
    uint32_t sel = lv_dropdown_get_selected(dropdown);
    int instance_idx = (int)(intptr_t)lv_event_get_user_data(e);
    
    // 驗證實例索引範圍
    if (instance_idx < 0 || instance_idx >= gpio_forward_instance_count || instance_idx >= GPIO_FORWARD_MAX_INSTANCES) {
        ESP_LOGE(TAG, "GPIO Forward: Invalid instance index %d in out_changed_cb", instance_idx);
        return;
    }
    
    gpio_num_t gpio_pins[] = {
        GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_21,
        GPIO_NUM_33, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42, GPIO_NUM_43,
        GPIO_NUM_47, GPIO_NUM_48
    };
    
    // 驗證選擇索引範圍
    if (sel >= sizeof(gpio_pins) / sizeof(gpio_pins[0])) {
        ESP_LOGE(TAG, "GPIO Forward: Invalid selection index %lu in out_changed_cb", (unsigned long)sel);
        // 恢復原來的選擇
        if (gpio_forward_instances[instance_idx].gpio_out < GPIO_NUM_MAX) {
            for (int i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
                if (gpio_pins[i] == gpio_forward_instances[instance_idx].gpio_out) {
                    lv_dropdown_set_selected(dropdown, i);
                    break;
                }
            }
        }
        return;
    }
    
    gpio_num_t new_gpio_out = gpio_pins[sel];
    gpio_num_t current_gpio_in = gpio_forward_instances[instance_idx].gpio_in;
    
    // 衝突檢測
    const char *conflict_reason = NULL;
    if (gpio_forward_check_conflict(instance_idx, current_gpio_in, new_gpio_out, &conflict_reason)) {
        ESP_LOGW(TAG, "GPIO Forward instance %d: Cannot set output GPIO%d - %s", 
                 instance_idx, new_gpio_out, conflict_reason ? conflict_reason : "Unknown conflict");
        // 恢復原來的選擇（通過重新設置dropdown）
        if (gpio_forward_instances[instance_idx].gpio_out < GPIO_NUM_MAX) {
            for (int i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
                if (gpio_pins[i] == gpio_forward_instances[instance_idx].gpio_out) {
                    lv_dropdown_set_selected(dropdown, i);
                    break;
                }
            }
        }
        return;
    }
    
    // 更新GPIO OUT（數據已驗證）
    gpio_forward_instances[instance_idx].gpio_out = new_gpio_out;
    
    // 不在LVGL回調中直接調用gpio_forward_init()，避免死鎖
    // 設置標誌，讓gpio_forward_task在非LVGL任務中執行初始化
    gpio_forward_reinit_pending = true;
    
    // 保存配置到NVS（帶錯誤處理）
    esp_err_t save_err = nvs_save_gpio_forward_all_simple();
    if (save_err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO Forward: Failed to save to NVS: %s", esp_err_to_name(save_err));
        // 即使保存失敗，也繼續執行（配置已在內存中更新）
    }
}

static void gpio_forward_instance_mode_changed_cb(lv_event_t *e)
{
    lv_obj_t *dropdown = lv_event_get_target(e);
    uint32_t sel = lv_dropdown_get_selected(dropdown);
    int instance_idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (instance_idx >= 0 && instance_idx < gpio_forward_instance_count) {
        if (sel <= GPIO_FORWARD_MODE_EDGE_PULSE) {
            gpio_forward_instances[instance_idx].mode = (gpio_forward_mode_t)sel;
            gpio_forward_instances[instance_idx].output_state = 0;
            gpio_forward_instances[instance_idx].last_input = -1;
            gpio_forward_instances[instance_idx].edge_pulse_end = 0;
            gpio_forward_instances[instance_idx].last_main_gpio_trigger = 0;
            // 不在LVGL回調中直接調用gpio_forward_init()，避免死鎖
            // 設置標誌，讓gpio_forward_task在非LVGL任務中執行初始化
            gpio_forward_reinit_pending = true;
            mark_forward_dirty();
        }
    }
}

// 添加新卡片
static void gpio_forward_add_card_cb(lv_event_t *e)
{
    if (gpio_forward_instance_count >= GPIO_FORWARD_MAX_INSTANCES) {
        return;
    }
    int new_idx = gpio_forward_instance_count;
    gpio_forward_instances[new_idx].enabled = false;
    gpio_forward_instances[new_idx].gpio_in = GPIO_NUM_MAX;
    gpio_forward_instances[new_idx].gpio_out = GPIO_NUM_MAX;
    gpio_forward_instances[new_idx].mode = GPIO_FORWARD_MODE_SAME;
    gpio_forward_instances[new_idx].output_state = 0;
    gpio_forward_instances[new_idx].last_input = -1;
    gpio_forward_instances[new_idx].edge_pulse_end = 0;
    gpio_forward_instances[new_idx].last_main_gpio_trigger = 0;
    gpio_forward_instance_count++;
    gpio_forward_create_card_ui(new_idx);
    // 更新添加按鈕位置（在容器內）
    if (gpio_forward_add_btn) {
        lv_obj_align(gpio_forward_add_btn, LV_ALIGN_TOP_LEFT, 20, gpio_forward_instance_count * 290);
    }
    // 更新容器內容高度，確保可以滾動查看所有卡片
    if (gpio_forward_container) {
        // 計算所需高度：卡片數量 * 間距 + 添加按鈕高度 + 額外空間
        int required_height = gpio_forward_instance_count * 290 + 60; // 每張卡片290px間距（270px高度+20px空隙），添加按鈕45px+15px間距
        // 確保容器內容高度足夠，這樣才能滾動查看所有內容
        lv_obj_set_height(gpio_forward_container, required_height);
    }
    // 不在LVGL回調中直接調用gpio_forward_init()，避免死鎖
    // 設置標誌，讓gpio_forward_task在非LVGL任務中執行初始化
    gpio_forward_reinit_pending = true;
    
    mark_forward_dirty();
}

// 刪除卡片
static void gpio_forward_delete_card_cb(lv_event_t *e)
{
    int instance_idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (instance_idx < 0 || instance_idx >= gpio_forward_instance_count) {
        return;
    }
    
    // 在刪除前檢查被刪除的實例是否使用了主系統GPIO
    gpio_forward_instance_t *deleted_inst = &gpio_forward_instances[instance_idx];
    bool need_restore_main_gpio = (deleted_inst->gpio_in == gpio_pin || deleted_inst->gpio_out == gpio_pin);
    
    if (gpio_forward_ui_list[instance_idx].card) {
        lv_obj_del(gpio_forward_ui_list[instance_idx].card);
        memset(&gpio_forward_ui_list[instance_idx], 0, sizeof(gpio_forward_ui_t));
    }
    // 移動後續實例
    for (int i = instance_idx; i < gpio_forward_instance_count - 1; i++) {
        gpio_forward_instances[i] = gpio_forward_instances[i + 1];
        gpio_forward_ui_list[i] = gpio_forward_ui_list[i + 1];
        if (gpio_forward_ui_list[i].card) {
            gpio_forward_ui_list[i].instance_index = i;
            // 更新用戶數據
            if (gpio_forward_ui_list[i].enable_switch) {
                lv_obj_set_user_data(gpio_forward_ui_list[i].enable_switch, (void*)(intptr_t)i);
            }
            if (gpio_forward_ui_list[i].in_selector) {
                lv_obj_set_user_data(gpio_forward_ui_list[i].in_selector, (void*)(intptr_t)i);
            }
            if (gpio_forward_ui_list[i].out_selector) {
                lv_obj_set_user_data(gpio_forward_ui_list[i].out_selector, (void*)(intptr_t)i);
            }
            if (gpio_forward_ui_list[i].mode_selector) {
                lv_obj_set_user_data(gpio_forward_ui_list[i].mode_selector, (void*)(intptr_t)i);
            }
            if (gpio_forward_ui_list[i].delete_btn) {
                lv_obj_set_user_data(gpio_forward_ui_list[i].delete_btn, (void*)(intptr_t)i);
            }
            // 更新位置（在容器內）
            lv_obj_align(gpio_forward_ui_list[i].card, LV_ALIGN_TOP_LEFT, 20, i * 290);
        }
    }
    gpio_forward_instance_count--;
    if (gpio_forward_instance_count < GPIO_FORWARD_MAX_INSTANCES) {
        memset(&gpio_forward_ui_list[gpio_forward_instance_count], 0, sizeof(gpio_forward_ui_t));
    }
    // 更新添加按鈕位置（在容器內）
    if (gpio_forward_add_btn) {
        lv_obj_align(gpio_forward_add_btn, LV_ALIGN_TOP_LEFT, 20, gpio_forward_instance_count * 290);
    }
    // 更新容器內容高度，確保可以滾動查看所有卡片
    if (gpio_forward_container) {
        // 計算所需高度：卡片數量 * 間距 + 添加按鈕高度 + 額外空間
        int required_height = gpio_forward_instance_count * 290 + 60; // 每張卡片290px間距（270px高度+20px空隙），添加按鈕45px+15px間距
        // 確保容器內容高度足夠，這樣才能滾動查看所有內容
        lv_obj_set_height(gpio_forward_container, required_height);
    }
    
    // 不在LVGL回調中直接調用gpio_forward_init()，避免死鎖
    // 設置標誌，讓gpio_forward_task在非LVGL任務中執行初始化
    gpio_forward_reinit_pending = true;
    nvs_save_gpio_forward_all_simple();  // 保存配置到NVS
    
    // 如果被刪除的實例使用了主系統GPIO，恢復主系統GPIO配置
    // 注意：gpio_control_init() 是安全的，因為它只配置GPIO，不涉及任務操作
    if (need_restore_main_gpio) {
        ESP_LOGI(TAG, "GPIO Forward: Restoring main system GPIO%d configuration after Forward deletion", gpio_pin);
        gpio_control_init();  // 恢復主系統GPIO配置
    }
}

// 創建單個GPIO Forward卡片UI（現代化設計）
static void gpio_forward_create_card_ui(int instance_idx)
{
    if (instance_idx < 0 || instance_idx >= GPIO_FORWARD_MAX_INSTANCES || !settings_screen) {
        return;
    }
    
    gpio_forward_instance_t *inst = &gpio_forward_instances[instance_idx];
    gpio_forward_ui_t *ui = &gpio_forward_ui_list[instance_idx];
    
    // 創建卡片容器（現代化設計：圓角、陰影、發光邊框）
    // 卡片創建在gpio_forward_container內，使用相對位置
    ui->card = lv_obj_create(gpio_forward_container);
    ui->instance_index = instance_idx;
    lv_obj_set_size(ui->card, 280, 270); // 增加卡片高度到270px，確保所有內容（包括下拉列表）完整顯示
    lv_obj_align(ui->card, LV_ALIGN_TOP_LEFT, 20, instance_idx * 290); // 在容器內相對位置，每張卡片間距290px（270px高度+20px空隙）
    lv_obj_set_style_bg_color(ui->card, lv_color_hex(0x1A1A1A), 0);
    lv_obj_set_style_bg_opa(ui->card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(ui->card, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_border_width(ui->card, 2, 0);
    lv_obj_set_style_border_opa(ui->card, LV_OPA_COVER, 0);
    lv_obj_set_style_outline_color(ui->card, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_outline_width(ui->card, 1, 0);
    lv_obj_set_style_outline_opa(ui->card, LV_OPA_30, 0);
    lv_obj_set_style_radius(ui->card, 8, 0);
    lv_obj_clear_flag(ui->card, LV_OBJ_FLAG_SCROLLABLE);
    
    // 標題區域（帶編號）
    lv_obj_t *title_bg = lv_obj_create(ui->card);
    lv_obj_set_size(title_bg, 250, 28); // 調整大小以適應卡片
    lv_obj_align(title_bg, LV_ALIGN_TOP_MID, 0, 6);
    lv_obj_set_style_bg_color(title_bg, lv_color_hex(0x0A0A0A), 0);
    lv_obj_set_style_bg_opa(title_bg, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(title_bg, 0, 0);
    lv_obj_set_style_radius(title_bg, 4, 0);
    lv_obj_clear_flag(title_bg, LV_OBJ_FLAG_SCROLLABLE);
    
    char title_text[32];
    snprintf(title_text, sizeof(title_text), "⚡ Forward #%d", instance_idx + 1);
    lv_obj_t *title = lv_label_create(title_bg);
    lv_label_set_text(title, title_text);
    lv_obj_set_style_text_color(title, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
    lv_obj_center(title);
    
    // 刪除按鈕（右上角）
    ui->delete_btn = lv_btn_create(ui->card);
    lv_obj_set_size(ui->delete_btn, 30, 30);
    lv_obj_align(ui->delete_btn, LV_ALIGN_TOP_RIGHT, -10, 10);
    lv_obj_set_style_bg_color(ui->delete_btn, lv_color_hex(0xFF0040), 0);
    lv_obj_set_style_bg_opa(ui->delete_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(ui->delete_btn, 15, 0);
    lv_obj_set_user_data(ui->delete_btn, (void*)(intptr_t)instance_idx);
    lv_obj_t *delete_label = lv_label_create(ui->delete_btn);
    lv_label_set_text(delete_label, "×");
    lv_obj_set_style_text_color(delete_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(delete_label, &lv_font_montserrat_20, 0);
    lv_obj_center(delete_label);
    lv_obj_add_event_cb(ui->delete_btn, gpio_forward_delete_card_cb, LV_EVENT_CLICKED, NULL);
    
    // 分隔線
    lv_obj_t *divider1 = lv_line_create(ui->card);
    static lv_point_t div1_points[] = {{10, 42}, {270, 42}};
    lv_line_set_points(divider1, div1_points, 2);
    lv_obj_set_style_line_color(divider1, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_line_width(divider1, 1, 0);
    lv_obj_set_style_line_opa(divider1, LV_OPA_50, 0);
    
    // 啟用開關
    lv_obj_t *enable_container = lv_obj_create(ui->card);
    lv_obj_set_size(enable_container, 250, 35);
    lv_obj_align(enable_container, LV_ALIGN_TOP_LEFT, 10, 48);
    lv_obj_set_style_bg_opa(enable_container, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(enable_container, 0, 0);
    lv_obj_clear_flag(enable_container, LV_OBJ_FLAG_SCROLLABLE);
    
    lv_obj_t *enable_label = lv_label_create(enable_container);
    lv_label_set_text(enable_label, "Enable:");
    lv_obj_set_style_text_color(enable_label, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_text_font(enable_label, &lv_font_montserrat_14, 0);
    lv_obj_align(enable_label, LV_ALIGN_LEFT_MID, 0, 0);
    
    ui->enable_switch = lv_switch_create(enable_container);
    lv_obj_set_size(ui->enable_switch, 60, 30);
    lv_obj_align(ui->enable_switch, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_set_style_bg_color(ui->enable_switch, lv_color_hex(0x2A2A2A), 0);
    lv_obj_set_style_bg_color(ui->enable_switch, lv_color_hex(0x00FF00), LV_STATE_CHECKED);
    lv_obj_set_user_data(ui->enable_switch, (void*)(intptr_t)instance_idx);
    if (inst->enabled) {
        lv_obj_add_state(ui->enable_switch, LV_STATE_CHECKED);
    }
    lv_obj_add_event_cb(ui->enable_switch, gpio_forward_instance_enable_cb, LV_EVENT_VALUE_CHANGED, NULL);
    
    // 分隔線
    lv_obj_t *divider2 = lv_line_create(ui->card);
    static lv_point_t div2_points[] = {{10, 91}, {270, 91}};
    lv_line_set_points(divider2, div2_points, 2);
    lv_obj_set_style_line_color(divider2, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_line_width(divider2, 1, 0);
    lv_obj_set_style_line_opa(divider2, LV_OPA_50, 0);
    
    // GPIO選擇區域
    lv_obj_t *gpio_container = lv_obj_create(ui->card);
    lv_obj_set_size(gpio_container, 250, 70); // 減少高度
    lv_obj_align(gpio_container, LV_ALIGN_TOP_LEFT, 10, 98);
    lv_obj_set_style_bg_color(gpio_container, lv_color_hex(0x0F0F0F), 0);
    lv_obj_set_style_bg_opa(gpio_container, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(gpio_container, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_border_width(gpio_container, 1, 0);
    lv_obj_set_style_border_opa(gpio_container, LV_OPA_30, 0);
    lv_obj_set_style_radius(gpio_container, 6, 0);
    lv_obj_clear_flag(gpio_container, LV_OBJ_FLAG_SCROLLABLE);
    
    // 輸入GPIO
    lv_obj_t *in_label = lv_label_create(gpio_container);
    lv_label_set_text(in_label, "Input GPIO:");
    lv_obj_set_style_text_color(in_label, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_text_font(in_label, &lv_font_montserrat_12, 0);
    lv_obj_align(in_label, LV_ALIGN_TOP_LEFT, 8, 4);
    
    ui->in_selector = lv_dropdown_create(gpio_container);
    lv_dropdown_set_options(ui->in_selector, "17\n18\n21\n33\n34\n35\n36\n37\n38\n39\n40\n41\n42\n43\n47\n48");
    lv_obj_set_size(ui->in_selector, 110, 28); // 調整大小
    lv_obj_align(ui->in_selector, LV_ALIGN_TOP_LEFT, 8, 22);
    lv_obj_set_style_bg_color(ui->in_selector, lv_color_hex(0x2A2A2A), 0);
    lv_obj_set_style_text_color(ui->in_selector, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_user_data(ui->in_selector, (void*)(intptr_t)instance_idx);
    if (inst->gpio_in < GPIO_NUM_MAX) {
        gpio_num_t gpio_pins[] = {
            GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_21,
            GPIO_NUM_33, GPIO_NUM_34, GPIO_NUM_35, GPIO_NUM_36, GPIO_NUM_37, GPIO_NUM_38,
            GPIO_NUM_39, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42, GPIO_NUM_43,
            GPIO_NUM_47, GPIO_NUM_48
        };
        for (int i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
            if (gpio_pins[i] == inst->gpio_in) {
                lv_dropdown_set_selected(ui->in_selector, i);
                break;
            }
        }
    }
    lv_obj_add_event_cb(ui->in_selector, gpio_forward_instance_in_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    
    // 輸出GPIO
    lv_obj_t *out_label = lv_label_create(gpio_container);
    lv_label_set_text(out_label, "Output GPIO:");
    lv_obj_set_style_text_color(out_label, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_text_font(out_label, &lv_font_montserrat_12, 0);
    lv_obj_align(out_label, LV_ALIGN_TOP_LEFT, 130, 4);
    
    ui->out_selector = lv_dropdown_create(gpio_container);
    lv_dropdown_set_options(ui->out_selector, "17\n18\n21\n33\n40\n41\n42\n43\n47\n48");
    lv_obj_set_size(ui->out_selector, 110, 28); // 調整大小
    lv_obj_align(ui->out_selector, LV_ALIGN_TOP_LEFT, 130, 22);
    lv_obj_set_style_bg_color(ui->out_selector, lv_color_hex(0x2A2A2A), 0);
    lv_obj_set_style_text_color(ui->out_selector, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_user_data(ui->out_selector, (void*)(intptr_t)instance_idx);
    if (inst->gpio_out < GPIO_NUM_MAX) {
        gpio_num_t gpio_pins[] = {
            GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_21,
            GPIO_NUM_33, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42, GPIO_NUM_43,
            GPIO_NUM_47, GPIO_NUM_48
        };
        for (int i = 0; i < sizeof(gpio_pins) / sizeof(gpio_pins[0]); i++) {
            if (gpio_pins[i] == inst->gpio_out) {
                lv_dropdown_set_selected(ui->out_selector, i);
                break;
            }
        }
    }
    lv_obj_add_event_cb(ui->out_selector, gpio_forward_instance_out_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    
    // 分隔線
    lv_obj_t *divider3 = lv_line_create(ui->card);
    static lv_point_t div3_points[] = {{10, 176}, {270, 176}};
    lv_line_set_points(divider3, div3_points, 2);
    lv_obj_set_style_line_color(divider3, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_line_width(divider3, 1, 0);
    lv_obj_set_style_line_opa(divider3, LV_OPA_50, 0);
    
    // 轉發模式
    lv_obj_t *mode_label = lv_label_create(ui->card);
    lv_label_set_text(mode_label, "Forward Mode:");
    lv_obj_set_style_text_color(mode_label, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_text_font(mode_label, &lv_font_montserrat_14, 0);
    lv_obj_align(mode_label, LV_ALIGN_TOP_LEFT, 10, 188);
    
    ui->mode_selector = lv_dropdown_create(ui->card);
    lv_dropdown_set_options(ui->mode_selector, 
        "Same\nInverse\nAlways High\nAlways Low\nToggle\nLatch High\nLatch Low\nEdge Pulse");
    lv_obj_set_size(ui->mode_selector, 250, 28); // 調整大小
    lv_obj_align(ui->mode_selector, LV_ALIGN_TOP_LEFT, 10, 210);
    lv_obj_set_style_bg_color(ui->mode_selector, lv_color_hex(0x2A2A2A), 0);
    lv_obj_set_style_text_color(ui->mode_selector, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_user_data(ui->mode_selector, (void*)(intptr_t)instance_idx);
    lv_dropdown_set_selected(ui->mode_selector, inst->mode);
    lv_obj_add_event_cb(ui->mode_selector, gpio_forward_instance_mode_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
}

// 全屏輸入模態界面確認回調（用於密碼輸入）
static void input_modal_pwd_confirm_cb(const char* text)
{
    if (!pwd_input) return;
    
    // 更新輸入框
    lv_textarea_set_text(pwd_input, text);
    
    // 自動驗證並保存（如果有效）
    int len = strlen(text);
    bool is_valid = true;
    for (int i = 0; i < len; i++) {
        if (text[i] < '0' || text[i] > '9') {
            is_valid = false;
            break;
        }
    }
    
    if (len >= MIN_PASSWORD_LEN && len <= MAX_PASSWORD_LEN && is_valid) {
        // 自動保存有效密碼
        nvs_save_password(text);
        strncpy(stored_password, text, MAX_PASSWORD_LEN);
        stored_password[MAX_PASSWORD_LEN] = '\0';
        if (info_label) {
            char success_msg[64];
            snprintf(success_msg, sizeof(success_msg), "Password Saved (%d digits)", len);
            lv_label_set_text(info_label, success_msg);
            lv_obj_set_style_text_color(info_label, lv_color_hex(0x00FF00), 0); // neon-green (成功提示)
        }
    } else if (info_label) {
        char error_msg[64];
        snprintf(error_msg, sizeof(error_msg), "Invalid! Must be %d-%d digits", MIN_PASSWORD_LEN, MAX_PASSWORD_LEN);
        lv_label_set_text(info_label, error_msg);
        lv_obj_set_style_text_color(info_label, lv_color_hex(0xFFFF00), 0); // neon-yellow (錯誤提示)
    }
}

// 全屏輸入模態界面 - 確認按鈕回調
static void input_modal_confirm_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        // 觸摸驗證：檢查釋放位置是否在按鈕上
        if (!button_click_validate(lv_event_get_target(e))) {
            return;
        }
        // 停止光標閃爍
        cursor_blink_stop(&input_modal_cursor_ctx);
        if (input_modal_textarea && input_modal_confirm_cb) {
            const char *text = lv_textarea_get_text(input_modal_textarea);
            input_modal_confirm_cb(text);
        }
        // 關閉模態界面
        if (input_modal_screen) {
            lv_obj_add_flag(input_modal_screen, LV_OBJ_FLAG_HIDDEN);
        }
        // 恢復之前的屏幕
        if (current_state == STATE_TERMINAL_SETTINGS) {
            lv_scr_load(settings_screen);
        }
    }
}

// 全屏輸入模態界面 - 取消按鈕回調
static void input_modal_cancel_btn_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {
        // 觸摸驗證：檢查釋放位置是否在按鈕上
        if (!button_click_validate(lv_event_get_target(e))) {
            return;
        }
        // 停止光標閃爍
        cursor_blink_stop(&input_modal_cursor_ctx);
        if (input_modal_cancel_cb) {
            input_modal_cancel_cb();
        }
        // 關閉模態界面
        if (input_modal_screen) {
            lv_obj_add_flag(input_modal_screen, LV_OBJ_FLAG_HIDDEN);
        }
        // 恢復之前的屏幕
        if (current_state == STATE_TERMINAL_SETTINGS) {
            lv_scr_load(settings_screen);
        }
    }
}

// 創建全屏輸入模態界面（仿手機輸入法解決方案）
static void create_input_modal_screen(void)
{
    input_modal_screen = lv_obj_create(NULL);
    lv_obj_set_size(input_modal_screen, EXAMPLE_LCD_H_RES, EXAMPLE_LCD_V_RES);
    lv_obj_set_style_bg_color(input_modal_screen, lv_color_hex(0x0A0A0A), 0); // bg-dark (Neon風格)
    lv_obj_set_style_bg_opa(input_modal_screen, LV_OPA_COVER, 0);
    lv_obj_clear_flag(input_modal_screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(input_modal_screen, LV_OBJ_FLAG_HIDDEN); // 初始隱藏
    
    // 標題（Neon風格：青色霓虹效果）
    input_modal_title = lv_label_create(input_modal_screen);
    lv_label_set_text(input_modal_title, "Enter Password");
    lv_obj_set_style_text_color(input_modal_title, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_set_style_text_font(input_modal_title, &lv_font_montserrat_20, 0);
    lv_obj_align(input_modal_title, LV_ALIGN_TOP_MID, 0, 20);
    
    // 輸入框（隱藏，用於鍵盤輸入）
    input_modal_textarea = lv_textarea_create(input_modal_screen);
    lv_textarea_set_max_length(input_modal_textarea, MAX_PASSWORD_LEN);
    lv_textarea_set_accepted_chars(input_modal_textarea, "0123456789");
    lv_textarea_set_one_line(input_modal_textarea, true);
    lv_obj_set_size(input_modal_textarea, 1, 1); // 最小尺寸
    lv_obj_set_pos(input_modal_textarea, -100, -100); // 移到屏幕外（隱藏）
    lv_obj_set_style_bg_opa(input_modal_textarea, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_opa(input_modal_textarea, LV_OPA_TRANSP, 0);
    lv_obj_set_style_text_opa(input_modal_textarea, LV_OPA_TRANSP, 0);
    lv_obj_clear_flag(input_modal_textarea, LV_OBJ_FLAG_CLICKABLE); // 不可點擊
    
    // 顯示標籤（用於顯示光標位置，明文模式）
    input_modal_display_label = lv_label_create(input_modal_screen);
    lv_label_set_text(input_modal_display_label, "");
    lv_obj_set_style_text_color(input_modal_display_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_set_style_text_font(input_modal_display_label, &lv_font_montserrat_20, 0);
    lv_obj_align(input_modal_display_label, LV_ALIGN_TOP_MID, 0, 70);
    
    // 創建全屏數字鍵盤（用盡空間，高效輸入）
    input_modal_keyboard = lv_keyboard_create(input_modal_screen);
    // 使用自定義映射（隱藏負數和小數點，只保留數字和必要功能鍵）
    lv_keyboard_set_map(input_modal_keyboard, LV_KEYBOARD_MODE_USER_1, kb_map_num_custom, kb_ctrl_num_custom);
    lv_keyboard_set_mode(input_modal_keyboard, LV_KEYBOARD_MODE_USER_1);
    lv_keyboard_set_textarea(input_modal_keyboard, input_modal_textarea);
    // 鍵盤佔用底部大部分空間
    int keyboard_height = EXAMPLE_LCD_V_RES - 150; // 標題和輸入框區域
    lv_obj_set_size(input_modal_keyboard, EXAMPLE_LCD_H_RES, keyboard_height);
    lv_obj_align(input_modal_keyboard, LV_ALIGN_BOTTOM_MID, 0, 0);
    
    // 優化鍵盤樣式（Neon風格：深色背景）
    static lv_style_t modal_kb_style;
    lv_style_init(&modal_kb_style);
    lv_style_set_pad_all(&modal_kb_style, 12);
    lv_style_set_bg_color(&modal_kb_style, lv_color_hex(0x0A0A0A)); // bg-dark
    lv_obj_add_style(input_modal_keyboard, &modal_kb_style, 0);
    
    // 優化鍵盤按鈕樣式（Neon風格：卡片背景色，青色文字）
    static lv_style_t modal_kb_btn_style;
    lv_style_init(&modal_kb_btn_style);
    lv_style_set_pad_all(&modal_kb_btn_style, 20); // 更大的內邊距
    lv_style_set_bg_color(&modal_kb_btn_style, lv_color_hex(0x1A1A1A)); // bg-card
    #if LV_FONT_MONTSERRAT_24
    lv_style_set_text_font(&modal_kb_btn_style, &lv_font_montserrat_24);
    #else
    lv_style_set_text_font(&modal_kb_btn_style, &lv_font_montserrat_20);
    #endif
    lv_style_set_text_color(&modal_kb_btn_style, lv_color_hex(0x00FFFF)); // neon-cyan
    lv_obj_add_style(input_modal_keyboard, &modal_kb_btn_style, LV_PART_ITEMS);
    
    // 按下狀態樣式（Neon風格：亮藍色霓虹反饋，配合淺背景）
    static lv_style_t modal_kb_btn_pressed_style;
    lv_style_init(&modal_kb_btn_pressed_style);
    lv_style_set_bg_color(&modal_kb_btn_pressed_style, lv_color_hex(0x89fFFF)); // bright-blue (深天藍)
    lv_obj_add_style(input_modal_keyboard, &modal_kb_btn_pressed_style, (lv_style_selector_t)(LV_PART_ITEMS | LV_STATE_PRESSED));
    
    // 確認和取消按鈕（Neon風格：綠色/紅色霓虹效果）
    lv_obj_t *confirm_btn = lv_btn_create(input_modal_screen);
    lv_obj_set_size(confirm_btn, 120, 45);
    lv_obj_align(confirm_btn, LV_ALIGN_TOP_RIGHT, -10, 130);
    lv_obj_set_style_bg_color(confirm_btn, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_t *confirm_label = lv_label_create(confirm_btn);
    lv_label_set_text(confirm_label, "Confirm");
    lv_obj_set_style_text_color(confirm_label, lv_color_hex(0x00FF00), 0); // neon-green
    lv_obj_set_style_text_font(confirm_label, &lv_font_montserrat_20, 0);
    lv_obj_center(confirm_label);
    lv_obj_add_event_cb(confirm_btn, button_pressed_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(confirm_btn, input_modal_confirm_btn_cb, LV_EVENT_CLICKED, NULL);
    
    lv_obj_t *cancel_btn = lv_btn_create(input_modal_screen);
    lv_obj_set_size(cancel_btn, 120, 45);
    lv_obj_align(cancel_btn, LV_ALIGN_TOP_LEFT, 10, 130);
    lv_obj_set_style_bg_color(cancel_btn, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_t *cancel_label = lv_label_create(cancel_btn);
    lv_label_set_text(cancel_label, "Cancel");
    lv_obj_set_style_text_color(cancel_label, lv_color_hex(0xFF0040), 0); // neon-red
    lv_obj_set_style_text_font(cancel_label, &lv_font_montserrat_20, 0);
    lv_obj_center(cancel_label);
    lv_obj_add_event_cb(cancel_btn, button_pressed_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(cancel_btn, input_modal_cancel_btn_cb, LV_EVENT_CLICKED, NULL);
    
    // 初始化模態界面光標閃爍上下文（明文模式）
    cursor_blink_init(&input_modal_cursor_ctx, input_modal_textarea, input_modal_display_label, 
                      input_modal_keyboard, CURSOR_DISPLAY_MODE_PLAINTEXT, "input_modal_cursor_blink");
    
    // 添加鍵盤事件回調（用於光標閃爍）
    lv_obj_add_event_cb(input_modal_keyboard, input_modal_keyboard_event_cb, LV_EVENT_ALL, NULL);
}

// 模態界面鍵盤事件回調（處理光標閃爍）
static void input_modal_keyboard_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    
    // 重置黑屏定時器（用戶有輸入）
    if (screen_off_timer) {
        xTimerReset(screen_off_timer, 0);
    }
    
    // 如果屏幕已黑屏，喚醒屏幕
    if (screen_off) {
        bsp_display_set_brightness(100);
        screen_off = false;
    }
    
    // 使用公共化光標閃爍系統處理鍵盤事件
    cursor_blink_keyboard_event_cb(e, &input_modal_cursor_ctx);
    
    if (code == LV_EVENT_VALUE_CHANGED) {
        // 鍵盤值改變，更新顯示（不顯示光標，因為是輸入變化）
        const char *text = lv_textarea_get_text(input_modal_textarea);
        if (input_modal_display_label) {
            lv_label_set_text(input_modal_display_label, text ? text : "");
            lv_obj_set_style_text_color(input_modal_display_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
        }
    }
}

// 顯示全屏輸入模態界面
static void show_input_modal(const char* title, const char* initial_text, 
                             void (*confirm_cb)(const char*), void (*cancel_cb)(void))
{
    if (!input_modal_screen) {
        create_input_modal_screen();
    }
    
    if (input_modal_title) {
        lv_label_set_text(input_modal_title, title);
    }
    if (input_modal_textarea) {
        lv_textarea_set_text(input_modal_textarea, initial_text ? initial_text : "");
    }
    
    // 更新顯示標籤
    if (input_modal_display_label) {
        lv_label_set_text(input_modal_display_label, initial_text ? initial_text : "");
        lv_obj_set_style_text_color(input_modal_display_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    }
    
    // 停止光標閃爍（重置狀態）
    cursor_blink_stop(&input_modal_cursor_ctx);
    
    input_modal_confirm_cb = confirm_cb;
    input_modal_cancel_cb = cancel_cb;
    
    // 顯示模態界面
    lv_obj_clear_flag(input_modal_screen, LV_OBJ_FLAG_HIDDEN);
    lv_scr_load(input_modal_screen);
}

// 密碼輸入框點擊事件：顯示全屏輸入模態界面
static void pwd_input_focused_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_CLICKED) {  // 只響應CLICKED事件（手指抬起時觸發），與其他UI元素保持一致
        // 取消輸入框焦點，避免鍵盤彈出
        if (pwd_input) {
            lv_obj_clear_state(pwd_input, LV_STATE_FOCUSED);
        }
        // 顯示全屏輸入模態界面
        // 使用 stored_password 而不是 pwd_input 的文本，確保顯示最新的密碼（包括SD卡覆蓋後的密碼）
        show_input_modal("Change Password", stored_password, 
                        input_modal_pwd_confirm_cb,
                        NULL);
    }
}

// 創建設定界面
static void create_settings_screen(void)
{
    settings_screen = lv_obj_create(NULL);
    lv_obj_set_size(settings_screen, EXAMPLE_LCD_H_RES, EXAMPLE_LCD_V_RES);
    lv_obj_set_style_bg_color(settings_screen, lv_color_hex(0x0A0A0A), 0); // bg-dark (Neon風格)
    lv_obj_set_scroll_dir(settings_screen, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(settings_screen, LV_SCROLLBAR_MODE_AUTO);
    
    // 返回按鈕（左上角小箭頭，最先創建）
    lv_obj_t *back_btn = lv_btn_create(settings_screen);
    lv_obj_set_size(back_btn, 40, 40);
    lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 10, 10);
    lv_obj_set_style_bg_color(back_btn, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_set_style_bg_opa(back_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(back_btn, lv_color_hex(0xFF0040), 0); // neon-red
    lv_obj_set_style_border_width(back_btn, 1, 0);
    lv_obj_set_style_radius(back_btn, 20, 0); // 圓形按鈕
    lv_obj_t *back_label = lv_label_create(back_btn);
    lv_label_set_text(back_label, LV_SYMBOL_LEFT); // 左箭頭符號
    lv_obj_set_style_text_color(back_label, lv_color_hex(0xFF0040), 0); // neon-red
    lv_obj_set_style_text_font(back_label, &lv_font_montserrat_20, 0);
    lv_obj_center(back_label);
    lv_obj_add_event_cb(back_btn, button_pressed_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(back_btn, settings_back_btn_cb, LV_EVENT_CLICKED, NULL);
    
    // 標題（Neon風格：橙色霓虹效果，在Back按鈕右側）
    lv_obj_t *title = lv_label_create(settings_screen);
    lv_label_set_text(title, "Terminal Settings");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFF8000), 0); // neon-orange
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 20); // 調整位置，避免與Back按鈕重疊
    
    // 裝置資訊（在頂部，方便頂置檢視）
    char info_text[512];
    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);
    const char *mode_str[] = {"Pull-up", "Open-Drain", "Floating"};
    snprintf(info_text, sizeof(info_text),
        "Neon Access Terminal\n"
        "Device Info:\n"
        "Chip: S3 35B\n"
        "Cores: %d\n"
        "CPU: %d MHz\n"
        "Flash: %d MB\n"
        "GPIO: %d\n"
        "Mode: %s\n"
        "Duration: %ds\n"
        "Pwd Len: %d",
        chip_info.cores,
        240,
        16,
        gpio_pin,
        mode_str[gpio_mode],
        low_duration_sec,
        (int)strlen(stored_password));
    
    // 創建可滾動的容器用於裝置資訊（Neon風格：卡片背景色，青色邊框）
    // 位置：在標題下方（y=60），方便頂置檢視
    lv_obj_t *info_container = lv_obj_create(settings_screen);
    lv_obj_set_size(info_container, 280, 80); // 減少高度以節省空間
    lv_obj_align(info_container, LV_ALIGN_TOP_LEFT, 20, 60); // 在標題下方
    lv_obj_set_style_bg_color(info_container, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_set_style_border_color(info_container, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_set_style_border_width(info_container, 1, 0);
    lv_obj_set_scroll_dir(info_container, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(info_container, LV_SCROLLBAR_MODE_AUTO);
    
    info_label = lv_label_create(info_container);
    lv_label_set_text(info_label, info_text);
    lv_obj_set_style_text_color(info_label, lv_color_hex(0x00FF00), 0); // neon-green
    lv_obj_set_style_text_font(info_label, &lv_font_montserrat_12, 0);
    lv_obj_set_width(info_label, 260);
    lv_obj_set_pos(info_label, 10, 10);
    lv_label_set_long_mode(info_label, LV_LABEL_LONG_WRAP);
    
    // GPIO選擇（Neon風格：青色文字）
    // 位置調整：在Device info下方（60 + 80 = 140，留10px間距）
    lv_obj_t *gpio_label = lv_label_create(settings_screen);
    lv_label_set_text(gpio_label, "GPIO Pin:");
    lv_obj_set_style_text_color(gpio_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_align(gpio_label, LV_ALIGN_TOP_LEFT, 20, 150); // 調整位置，在Device info下方
    
    gpio_selector = lv_dropdown_create(settings_screen);
    lv_dropdown_set_options(gpio_selector, "17\n18\n21\n33\n40\n41\n42\n43\n47\n48");
    lv_obj_set_size(gpio_selector, 150, 40);
    lv_obj_align(gpio_selector, LV_ALIGN_TOP_LEFT, 20, 180); // 調整位置
    // 設置當前選中的GPIO（與gpio_pins[]保持一致）
    gpio_num_t gpio_pins_init[] = {
        GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_21,
        GPIO_NUM_33, GPIO_NUM_40, GPIO_NUM_41, GPIO_NUM_42, GPIO_NUM_43,
        GPIO_NUM_47, GPIO_NUM_48
    };
    for (int i = 0; i < sizeof(gpio_pins_init) / sizeof(gpio_pins_init[0]); i++) {
        if (gpio_pins_init[i] == gpio_pin) {
            lv_dropdown_set_selected(gpio_selector, i);
            break;
        }
    }
    lv_obj_add_event_cb(gpio_selector, settings_gpio_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    
    // GPIO模式選擇（Neon風格：青色文字）
    // 位置調整：與GPIO選擇同一行（右側）
    lv_obj_t *gpio_mode_label = lv_label_create(settings_screen);
    lv_label_set_text(gpio_mode_label, "GPIO Mode:");
    lv_obj_set_style_text_color(gpio_mode_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_align(gpio_mode_label, LV_ALIGN_TOP_LEFT, 180, 150); // 調整位置，與GPIO選擇同一行
    
    gpio_mode_selector = lv_dropdown_create(settings_screen);
    lv_dropdown_set_options(gpio_mode_selector, "Pull-up\nOpen-Drain\nFloating");
    lv_obj_set_size(gpio_mode_selector, 120, 40);
    lv_obj_align(gpio_mode_selector, LV_ALIGN_TOP_LEFT, 180, 180); // 調整位置
    lv_dropdown_set_selected(gpio_mode_selector, gpio_mode);
    lv_obj_add_event_cb(gpio_mode_selector, settings_gpio_mode_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    
    // 低電平持續時間選擇（Neon風格：青色文字）
    // 位置調整：在GPIO選擇下方
    lv_obj_t *duration_label = lv_label_create(settings_screen);
    lv_label_set_text(duration_label, "Low Duration(s):");
    lv_obj_set_style_text_color(duration_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_align(duration_label, LV_ALIGN_TOP_LEFT, 20, 230); // 調整位置，在GPIO選擇下方
    
    duration_selector = lv_dropdown_create(settings_screen);
    // 生成1-40秒的選項
    char duration_options[800] = "";
    for (int i = MIN_LOW_DURATION_SEC; i <= MAX_LOW_DURATION_SEC; i++) {
        char num_str[8];
        snprintf(num_str, sizeof(num_str), "%d", i);
        strcat(duration_options, num_str);
        if (i < MAX_LOW_DURATION_SEC) strcat(duration_options, "\n");
    }
    lv_dropdown_set_options(duration_selector, duration_options);
    lv_obj_set_size(duration_selector, 120, 40);
    lv_obj_align(duration_selector, LV_ALIGN_TOP_LEFT, 20, 260); // 調整位置
    lv_dropdown_set_selected(duration_selector, low_duration_sec - MIN_LOW_DURATION_SEC);
    lv_obj_add_event_cb(duration_selector, settings_duration_changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    
    // 密碼輸入（Neon風格：青色文字）
    // 位置調整：在Duration下方
    lv_obj_t *pwd_label = lv_label_create(settings_screen);
    lv_label_set_text(pwd_label, "Password (4-20 digits):");
    lv_obj_set_style_text_color(pwd_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_align(pwd_label, LV_ALIGN_TOP_LEFT, 20, 310); // 調整位置，在Duration下方
    
    pwd_input = lv_textarea_create(settings_screen);
    lv_textarea_set_text(pwd_input, stored_password);
    lv_textarea_set_max_length(pwd_input, MAX_PASSWORD_LEN);
    lv_textarea_set_accepted_chars(pwd_input, "0123456789"); // 只接受數字
    lv_textarea_set_one_line(pwd_input, true); // 單行輸入
    lv_obj_set_size(pwd_input, 180, 40);
    lv_obj_align(pwd_input, LV_ALIGN_TOP_LEFT, 20, 340); // 調整位置
    lv_obj_set_style_bg_color(pwd_input, lv_color_hex(0x2A2A2A), 0); // bg-input
    lv_obj_set_style_text_color(pwd_input, lv_color_hex(0x00FFFF), 0); // neon-cyan
    // 添加點擊事件，點擊時顯示全屏輸入模態界面（不再使用被阻擋的鍵盤）
    // 只使用LV_EVENT_CLICKED（手指抬起時觸發），與其他UI元素保持一致
    lv_obj_add_event_cb(pwd_input, pwd_input_focused_cb, LV_EVENT_CLICKED, NULL);
    
    // 保存密碼按鈕（Neon風格：青色霓虹效果）
    lv_obj_t *save_btn = lv_btn_create(settings_screen);
    lv_obj_set_size(save_btn, 100, 40);
    lv_obj_align(save_btn, LV_ALIGN_TOP_LEFT, 210, 340); // 調整位置，與pwd_input對齊
    lv_obj_set_style_bg_color(save_btn, lv_color_hex(0x1A1A1A), 0); // bg-card
    lv_obj_t *save_label = lv_label_create(save_btn);
    lv_label_set_text(save_label, "Save");
    lv_obj_set_style_text_color(save_label, lv_color_hex(0x00FFFF), 0); // neon-cyan
    lv_obj_center(save_label);
    lv_obj_add_event_cb(save_btn, button_pressed_cb, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(save_btn, settings_pwd_save_cb, LV_EVENT_CLICKED, NULL);
    
    // GPIO Forward標題（在password下方）
    lv_obj_t *forward_section_title = lv_label_create(settings_screen);
    lv_label_set_text(forward_section_title, "⚡ GPIO Forward Cards");
    lv_obj_set_style_text_color(forward_section_title, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_text_font(forward_section_title, &lv_font_montserrat_16, 0);
    lv_obj_align(forward_section_title, LV_ALIGN_TOP_LEFT, 20, 390); // 調整位置，在password下方
    
    // GPIO Forward多卡片容器（可滾動，現代化設計）
    // 位置：在標題下方，固定顯示高度150px（可視區域），內容高度動態調整以適應所有卡片
    gpio_forward_container = lv_obj_create(settings_screen);
    lv_obj_set_size(gpio_forward_container, 320, 150); // 固定顯示高度150px（可視區域）
    lv_obj_align(gpio_forward_container, LV_ALIGN_TOP_LEFT, 0, 420); // 在標題下方，調整位置
    lv_obj_set_style_bg_opa(gpio_forward_container, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(gpio_forward_container, 0, 0);
    lv_obj_set_scroll_dir(gpio_forward_container, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(gpio_forward_container, LV_SCROLLBAR_MODE_AUTO);
    lv_obj_set_style_pad_all(gpio_forward_container, 0, 0);
    // 注意：容器的顯示高度固定為150px，但內容高度會根據卡片數量動態調整
    // 初始內容高度會在創建添加按鈕後設置
    
    // 創建現有實例的卡片UI（在容器內）
    for (int i = 0; i < gpio_forward_instance_count; i++) {
        gpio_forward_create_card_ui(i);
    }
    
    // 添加卡片按鈕（現代化設計：大號加號按鈕，在容器內）
    gpio_forward_add_btn = lv_btn_create(gpio_forward_container);
    lv_obj_set_size(gpio_forward_add_btn, 280, 45); // 調整大小
    lv_obj_align(gpio_forward_add_btn, LV_ALIGN_TOP_LEFT, 20, gpio_forward_instance_count * 290);
    // 設置容器初始內容高度，確保可以滾動查看所有卡片
    if (gpio_forward_container) {
        // 計算所需高度：卡片數量 * 間距 + 添加按鈕高度 + 額外空間
        int required_height = gpio_forward_instance_count * 290 + 60; // 每張卡片290px間距（270px高度+20px空隙），添加按鈕45px+15px間距
        // 確保容器內容高度足夠，這樣才能滾動查看所有內容
        lv_obj_set_height(gpio_forward_container, required_height);
    }
    lv_obj_set_style_bg_color(gpio_forward_add_btn, lv_color_hex(0x1A1A1A), 0);
    lv_obj_set_style_bg_opa(gpio_forward_add_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(gpio_forward_add_btn, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_border_width(gpio_forward_add_btn, 2, 0);
    lv_obj_set_style_border_opa(gpio_forward_add_btn, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(gpio_forward_add_btn, 8, 0);
    lv_obj_t *add_label = lv_label_create(gpio_forward_add_btn);
    lv_label_set_text(add_label, "+ Add Forward Card");
    lv_obj_set_style_text_color(add_label, lv_color_hex(0x00FFFF), 0);
    lv_obj_set_style_text_font(add_label, &lv_font_montserrat_16, 0);
    lv_obj_center(add_label);
    lv_obj_add_event_cb(gpio_forward_add_btn, gpio_forward_add_card_cb, LV_EVENT_CLICKED, NULL);
}

// LVGL 文件系統驅動回調函數（使用 FatFS API）
// ff.h already included at top of file

// 前向聲明（參考項目命名）
static void lv_fs_fatfs_init(void);

static void *lv_fs_sdcard_open(lv_fs_drv_t *drv, const char *path, lv_fs_mode_t mode)
{
    LV_UNUSED(drv);
    ESP_LOGI(TAG, "[FS_OPEN] Start: path=%s, mode=%d", path, mode);

    uint8_t flags = 0;
    if(mode == LV_FS_MODE_WR) flags = FA_WRITE | FA_OPEN_ALWAYS;
    else if(mode == LV_FS_MODE_RD) flags = FA_READ;
    else if(mode == (LV_FS_MODE_WR | LV_FS_MODE_RD)) flags = FA_READ | FA_WRITE | FA_OPEN_ALWAYS;
    ESP_LOGI(TAG, "[FS_OPEN] Flags set: 0x%02X", flags);

    FIL *f = (FIL *)lv_mem_alloc(sizeof(FIL));
    if(f == NULL) {
        ESP_LOGE(TAG, "[FS_OPEN] Failed to allocate FIL memory");
        return NULL;
    }
    ESP_LOGI(TAG, "[FS_OPEN] FIL memory allocated");

    // LVGL 會自動移除驅動器字母前綴（S:），所以傳入的路徑是相對路徑
    // FatFS 需要邏輯驅動器編號（0:），所以需要添加 0: 前綴
    char fatfs_path[256];
    const char *path_ptr = path;
    
    // 檢查路徑是否已經有驅動器編號（0: 到 9:）
    bool has_drive = (path[0] >= '0' && path[0] <= '9' && path[1] == ':');
    ESP_LOGI(TAG, "[FS_OPEN] Path has drive: %s", has_drive ? "yes" : "no");
    
    // 如果沒有驅動器編號，添加 0:
    if (!has_drive) {
        const char *clean_path = (path[0] == '/') ? (path + 1) : path;
        if (clean_path[0] == '\0') {
            snprintf(fatfs_path, sizeof(fatfs_path), "0:/");
        } else {
            snprintf(fatfs_path, sizeof(fatfs_path), "0:/%s", clean_path);
        }
        path_ptr = fatfs_path;
        ESP_LOGI(TAG, "[FS_OPEN] Path converted: %s -> %s", path, path_ptr);
    } else {
        ESP_LOGI(TAG, "[FS_OPEN] Using original path: %s", path_ptr);
    }
    
    ESP_LOGI(TAG, "[FS_OPEN] Calling f_open with: %s", path_ptr);
    FRESULT res = f_open(f, path_ptr, flags);
    if(res != FR_OK) {
        ESP_LOGE(TAG, "[FS_OPEN] f_open FAILED: lvgl_path=%s, fatfs_path=%s, res=%d (FR_OK=0)", path, path_ptr, res);
        lv_mem_free(f);
        return NULL;
    }
    ESP_LOGI(TAG, "[FS_OPEN] f_open SUCCESS: %s, file_size=%lu", path_ptr, f_size(f));
    return f;
}

static lv_fs_res_t lv_fs_sdcard_close(lv_fs_drv_t *drv, void *file_p)
{
    LV_UNUSED(drv);
    ESP_LOGI(TAG, "[FS_CLOSE] Closing file: %p", file_p);
    f_close((FIL *)file_p);
    lv_mem_free(file_p);
    ESP_LOGI(TAG, "[FS_CLOSE] File closed and memory freed");
    return LV_FS_RES_OK;
}

static lv_fs_res_t lv_fs_sdcard_read(lv_fs_drv_t *drv, void *file_p, void *buf, uint32_t btr, uint32_t *br)
{
    LV_UNUSED(drv);
    static uint32_t read_count = 0;
    static uint32_t total_read = 0;
    static void *last_file = NULL;
    
    // 如果文件指針改變，重置計數器（新文件）
    if (file_p != last_file) {
        read_count = 0;
        total_read = 0;
        last_file = file_p;
        ESP_LOGI(TAG, "[FS_READ] New file opened, reset counters");
    }
    
    FRESULT res = f_read((FIL *)file_p, buf, btr, (UINT *)br);
    read_count++;
    total_read += *br;
    
    // 首次讀取或每100次讀取或EOF時記錄
    if (read_count == 1 || read_count % 100 == 0 || *br == 0) {
        ESP_LOGI(TAG, "[FS_READ] Count=%lu, Request=%lu, Read=%lu, Total=%lu, Pos=%lu", 
                 read_count, btr, *br, total_read, f_tell((FIL *)file_p));
    }
    
    if(res == FR_OK) {
        if (*br == 0) {
            ESP_LOGI(TAG, "[FS_READ] EOF reached, total_read=%lu bytes", total_read);
            read_count = 0;
            total_read = 0;
        }
        return LV_FS_RES_OK;
    } else {
        ESP_LOGE(TAG, "[FS_READ] FAILED: res=%d, btr=%lu, br=%lu", res, btr, *br);
        return LV_FS_RES_UNKNOWN;
    }
}

static lv_fs_res_t lv_fs_sdcard_write(lv_fs_drv_t *drv, void *file_p, const void *buf, uint32_t btw, uint32_t *bw)
{
    LV_UNUSED(drv);
    FRESULT res = f_write((FIL *)file_p, buf, btw, (UINT *)bw);
    if(res == FR_OK) return LV_FS_RES_OK;
    else return LV_FS_RES_UNKNOWN;
}

static lv_fs_res_t lv_fs_sdcard_seek(lv_fs_drv_t *drv, void *file_p, uint32_t pos, lv_fs_whence_t whence)
{
    LV_UNUSED(drv);
    uint32_t old_pos = f_tell((FIL *)file_p);
    switch(whence) {
        case LV_FS_SEEK_SET:
            f_lseek((FIL *)file_p, pos);
            ESP_LOGD(TAG, "[FS_SEEK] SEEK_SET: pos=%lu -> %lu", old_pos, pos);
            break;
        case LV_FS_SEEK_CUR:
            f_lseek((FIL *)file_p, old_pos + pos);
            ESP_LOGD(TAG, "[FS_SEEK] SEEK_CUR: pos=%lu -> %lu", old_pos, old_pos + pos);
            break;
        case LV_FS_SEEK_END:
            {
                uint32_t file_size = f_size((FIL *)file_p);
                f_lseek((FIL *)file_p, file_size + pos);
                ESP_LOGD(TAG, "[FS_SEEK] SEEK_END: pos=%lu, size=%lu -> %lu", old_pos, file_size, file_size + pos);
            }
            break;
        default:
            ESP_LOGW(TAG, "[FS_SEEK] Unknown whence: %d", whence);
            break;
    }
    return LV_FS_RES_OK;
}

static lv_fs_res_t lv_fs_sdcard_tell(lv_fs_drv_t *drv, void *file_p, uint32_t *pos_p)
{
    LV_UNUSED(drv);
    *pos_p = f_tell((FIL *)file_p);
    return LV_FS_RES_OK;
}

static void *lv_fs_sdcard_dir_open(lv_fs_drv_t *drv, const char *path)
{
    LV_UNUSED(drv);
    FF_DIR *d = (FF_DIR *)lv_mem_alloc(sizeof(FF_DIR));
    if(d == NULL) return NULL;

    // 參考項目直接使用 path，不做任何轉換
    // 路徑格式：S:/images -> FatFS 直接使用
    FRESULT res = f_opendir(d, path);
    if(res != FR_OK) {
        // 嘗試查找實際的目錄名（處理短文件名）
        FF_DIR root_dir;
        if(f_opendir(&root_dir, "0:/") == FR_OK) {
            FILINFO fno;
            char found_dir[32] = "";
            int dir_scan_count = 0;
            const int max_dir_scan = 100; // 最大掃描目錄數，防止無限循環
            while(f_readdir(&root_dir, &fno) == FR_OK && fno.fname[0] != '\0' && dir_scan_count < max_dir_scan) {
                dir_scan_count++;
                if((fno.fattrib & AM_DIR) && (strstr(fno.fname, "WALL") || strstr(fno.fname, "wall"))) {
                    strncpy(found_dir, fno.fname, sizeof(found_dir) - 1);
                    found_dir[sizeof(found_dir) - 1] = '\0';
                    break;
                }
            }
            f_closedir(&root_dir);
            
            if(found_dir[0] != '\0') {
                char actual_path[64];
                snprintf(actual_path, sizeof(actual_path), "0:/%s", found_dir);
                res = f_opendir(d, actual_path);
            }
        }
        
    if(res != FR_OK) {
        lv_mem_free(d);
        return NULL;
        }
    }
    return d;
}

static lv_fs_res_t lv_fs_sdcard_dir_read(lv_fs_drv_t *drv, void *dir_p, char *fn)
{
    LV_UNUSED(drv);
    FRESULT res;
    FILINFO fno;
    fn[0] = '\0';

    do {
        res = f_readdir((FF_DIR *)dir_p, &fno);
        if(res != FR_OK) return LV_FS_RES_UNKNOWN;

        if(fno.fattrib & AM_DIR) {
            fn[0] = '/';
            strcpy(&fn[1], fno.fname);
        }
        else strcpy(fn, fno.fname);

    } while(strcmp(fn, "/.") == 0 || strcmp(fn, "/..") == 0);

    return LV_FS_RES_OK;
}

static lv_fs_res_t lv_fs_sdcard_dir_close(lv_fs_drv_t *drv, void *dir_p)
{
    LV_UNUSED(drv);
    f_closedir((FF_DIR *)dir_p);
    lv_mem_free(dir_p);
    return LV_FS_RES_OK;
}

// 註冊 LVGL SD 卡文件系統驅動（參考項目命名：lv_fs_fatfs_init）
static void lv_fs_fatfs_init(void)
{
    static lv_fs_drv_t fs_drv;
    lv_fs_drv_init(&fs_drv);
    
    fs_drv.letter = 'S';
    fs_drv.cache_size = 20 * 1024; // 20KB 緩存，提高讀取性能
    fs_drv.open_cb = lv_fs_sdcard_open;
    fs_drv.close_cb = lv_fs_sdcard_close;
    fs_drv.read_cb = lv_fs_sdcard_read;
    fs_drv.write_cb = lv_fs_sdcard_write;
    fs_drv.seek_cb = lv_fs_sdcard_seek;
    fs_drv.tell_cb = lv_fs_sdcard_tell;
    fs_drv.dir_open_cb = lv_fs_sdcard_dir_open;
    fs_drv.dir_read_cb = lv_fs_sdcard_dir_read;
    fs_drv.dir_close_cb = lv_fs_sdcard_dir_close;
    
    lv_fs_drv_register(&fs_drv);
    ESP_LOGI(TAG, "LVGL file system driver registered (letter: S)");
}

// LVGL初始化
static void lv_port_init(void)
{
    lvgl_port_cfg_t port_cfg = {};
    port_cfg.task_priority = 4;
    port_cfg.task_stack = 1024 * 5;
    port_cfg.task_affinity = 1;
    port_cfg.task_max_sleep_ms = 500;
    port_cfg.timer_period_ms = 5;
    lvgl_port_init(&port_cfg);
    
    lvgl_port_display_cfg_t disp_cfg = {};
    disp_cfg.io_handle = io_handle;
    disp_cfg.panel_handle = panel_handle;
    disp_cfg.buffer_size = LCD_BUFFER_SIZE;
    disp_cfg.sw_rotate = EXAMPLE_DISPLAY_ROTATION;
    disp_cfg.hres = EXAMPLE_LCD_H_RES;
    disp_cfg.vres = EXAMPLE_LCD_V_RES;
    disp_cfg.trans_size = LCD_BUFFER_SIZE / 10;
    disp_cfg.draw_wait_cb = NULL;
    disp_cfg.flags.buff_dma = false;
    disp_cfg.flags.buff_spiram = true;
    
    if (disp_cfg.sw_rotate == LV_DISP_ROT_180 || disp_cfg.sw_rotate == LV_DISP_ROT_NONE)
    {
        disp_cfg.hres = EXAMPLE_LCD_H_RES;
        disp_cfg.vres = EXAMPLE_LCD_V_RES;
    }
    else
    {
        disp_cfg.hres = EXAMPLE_LCD_V_RES;
        disp_cfg.vres = EXAMPLE_LCD_H_RES;
    }
    lvgl_port_add_disp(&disp_cfg);
    
    static lv_indev_drv_t indev_drv;
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    indev_drv.read_cb = touchpad_read;
    lv_indev_drv_register(&indev_drv);
    
    // 註冊 LVGL 文件系統驅動（使用標準 POSIX API 訪問 SD 卡）
    // 注意：這個函數現在在 app_main 中調用，確保在創建UI之前註冊
    // lv_fs_fatfs_init();
}

extern "C" void app_main(void)
{
    // ========== 按照 01_factory 官方建議的初始化順序 ==========
    
    // 1. 初始化NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // 載入配置
    nvs_load_password();
    nvs_load_gpio();
    nvs_load_duration();
    nvs_load_gpio_mode();
    
    // 初始化GPIO Forward實例數組（所有實例默認禁用）
    for (int i = 0; i < GPIO_FORWARD_MAX_INSTANCES; i++) {
        gpio_forward_instances[i].enabled = false;
        gpio_forward_instances[i].gpio_in = GPIO_NUM_MAX;
        gpio_forward_instances[i].gpio_out = GPIO_NUM_MAX;
        gpio_forward_instances[i].mode = GPIO_FORWARD_MODE_SAME;
        gpio_forward_instances[i].output_state = 0;
        gpio_forward_instances[i].last_input = -1;
        gpio_forward_instances[i].edge_pulse_end = 0;
        gpio_forward_instances[i].last_main_gpio_trigger = 0;
    }
    
    // 嘗試載入多實例配置
    esp_err_t load_err = nvs_load_gpio_forward_all();
    if (load_err == ESP_ERR_NVS_NOT_FOUND) {
        // 只有在完全找不到多實例配置時才嘗試載入舊版配置
        ESP_LOGI(TAG, "Multi-instance config not found, trying legacy config...");
        nvs_load_gpio_forward_legacy();
    } else if (load_err != ESP_OK) {
        // 其他錯誤（如 NVS 損壞）不回退，保持當前配置
        ESP_LOGW(TAG, "Failed to load multi-instance config: %s, keeping current config", esp_err_to_name(load_err));
    }
    
    // 2. 初始化I2C總線
    i2c_master_bus_handle_t i2c_bus_handle = bsp_i2c_init();
    
    // 3. 初始化顯示（在LVGL之前）
    bsp_display_init(&io_handle, &panel_handle, LCD_BUFFER_SIZE);
    
    // 4. 初始化觸摸（在LVGL之前）
    bsp_touch_init(i2c_bus_handle, EXAMPLE_LCD_H_RES, EXAMPLE_LCD_V_RES, 0);
    
    // 5. 初始化音頻（在LVGL之前）
    bsp_es8311_init(i2c_bus_handle);
    
    // 6. 初始化SD卡（必須在 LVGL 文件系統驅動註冊之前）
    bsp_sdcard_init();
    
    // 如果SD卡已掛載，直接讀取config.txt（不需要事件中心）
    // 注意：此時LVGL還未初始化，所以先保存密碼，等LVGL初始化後再處理
    if (bsp_sdcard_is_mounted()) {
        memset(sd_password, 0, sizeof(sd_password));
        if (read_config_from_sd(sd_password, sizeof(sd_password))) {
            // 對比SD密碼與裝置密碼（先保存狀態，等LVGL初始化後再處理）
            if (strcmp(sd_password, stored_password) != 0) {
                // 標記需要觸發安全Override（在LVGL初始化後處理）
                // 播放安全警報音頻
                bsp_es8311_play_alarm();
            }
        }
    }
    
    // 7. 初始化亮度控制（在LVGL之前）
    bsp_display_brightness_init();
    bsp_display_set_brightness(100);
    
    // 8. 初始化GPIO控制
    gpio_control_init();
    
    // 8.5. 初始化GPIO Forward（全局背景任務）
    gpio_forward_init();
    
    // 9. 初始化LVGL（所有硬件初始化完成後）
    lv_port_init();
    
    // 10. 註冊 LVGL 文件系統驅動（參考項目順序：在 lv_port_init 之後）
    lv_fs_fatfs_init();
    
    // 11. 圖片解碼器已移除（媒體功能已刪除）
    
    // 12. 創建UI界面（在LVGL初始化後）
    if (lvgl_port_lock(500)) {  // 使用超時鎖定，防止死鎖
        create_lock_screen();
        create_door_screen();
        create_settings_screen();
        create_input_modal_screen();
        create_security_override_screen();
        
        // 如果SD卡密碼與裝置密碼不同，跳轉至安全Override警報專頁
        if (strlen(sd_password) > 0 && strcmp(sd_password, stored_password) != 0) {
            current_state = STATE_SECURITY_OVERRIDE;
            security_override_countdown = 30;
            
            if (security_override_countdown_label) {
                char countdown_text[64];
                snprintf(countdown_text, sizeof(countdown_text), 
                        "Override in %d seconds", security_override_countdown);
                lv_label_set_text(security_override_countdown_label, countdown_text);
            }
            
            lv_scr_load(security_override_screen);
            
            // 啟動倒計時定時器
            if (security_override_timer) {
                xTimerStart(security_override_timer, 0);
            }
        } else {
        // 加載鎖屏
        lv_scr_load(lock_screen);
        }
        
        // 確保光標閃爍定時器不會自動啟動
        if (lock_cursor_ctx.blink_timer) {
            xTimerStop(lock_cursor_ctx.blink_timer, 0);
            lock_cursor_ctx.active = false;
        }
        
        // 媒體功能已移除，鎖屏加載時直接顯示鍵盤
            if (lock_keyboard) {
                lv_obj_clear_flag(lock_keyboard, LV_OBJ_FLAG_HIDDEN);
            }
            keyboard_visible = true;
        
        lvgl_port_unlock();
    }
    
    // 13. 創建定時器（核心功能相關）
    door_idle_timer = xTimerCreate("door_idle", pdMS_TO_TICKS(DOOR_IDLE_TIMEOUT_MS),
                                    pdFALSE, NULL, door_idle_timer_cb);
    nvs_commit_timer = xTimerCreate("nvs_commit", pdMS_TO_TICKS(1000), pdTRUE, NULL, nvs_commit_timer_cb);
    if (nvs_commit_timer) {
        xTimerStart(nvs_commit_timer, 0);
    }
    gpio_status_timer = xTimerCreate("gpio_status", pdMS_TO_TICKS(500),
                                      pdTRUE, NULL, gpio_status_timer_cb);
    security_override_timer = xTimerCreate("security_override", pdMS_TO_TICKS(1000),
                                            pdTRUE, NULL, security_override_timer_cb);
    
    // 14. 啟用光標閃爍（鎖屏已準備好）
    if (lock_cursor_ctx.blink_timer) {
        lock_cursor_ctx.active = true;
    }
    
    // 15. 啟動黑屏定時器（20秒無操作後黑屏）
    if (screen_off_timer) {
        xTimerStart(screen_off_timer, 0);
    }
    
    // 16. 註冊重啟回調函數（關機前強制保存配置）
    ESP_ERROR_CHECK(esp_register_shutdown_handler(nvs_force_commit_all));
    
    // 17. 事件中心已移除（媒體功能已刪除，SD卡config.txt讀取改為直接在主線程處理）
    
    ESP_LOGI(TAG, "Neon Access system initialized successfully");
    
    // 主循環
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

