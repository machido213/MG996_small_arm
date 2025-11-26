#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/mcpwm_prelude.h"
#include "driver/uart.h"

static const char *TAG = "SERVO_CTRL";

// --- 硬體接腳設定 ---
#define SERVO_LIMITED_PIN       4   // 有角度限制舵機
#define SERVO_CONTINUOUS_PIN    14  // ★ 已修改：無角度限制舵機改為 GPIO 14

// --- 舵機參數 ---
#define SERVO_TIMEBASE_RESOLUTION_HZ 1000000  // 1MHz
#define SERVO_TIMEBASE_PERIOD        20000    // 20ms
#define SERVO_MIN_PULSEWIDTH_US      500      
#define SERVO_MAX_PULSEWIDTH_US      2500     
#define SERVO_MIN_DEGREE             0
#define SERVO_MAX_DEGREE             180

// --- 360舵機停止點 (若會慢轉請微調此值) ---
#define CONT_SERVO_STOP_ANGLE        90       

// 轉換函式
static inline uint32_t angle_to_compare(int angle)
{
    if (angle < SERVO_MIN_DEGREE) angle = SERVO_MIN_DEGREE;
    if (angle > SERVO_MAX_DEGREE) angle = SERVO_MAX_DEGREE;
    return (angle - SERVO_MIN_DEGREE) * (SERVO_MAX_PULSEWIDTH_US - SERVO_MIN_PULSEWIDTH_US) / 
           (SERVO_MAX_DEGREE - SERVO_MIN_DEGREE) + SERVO_MIN_PULSEWIDTH_US;
}

// 初始化函式
void setup_servo_channel(int group_id, int gpio_pin, mcpwm_timer_handle_t timer_handle, mcpwm_cmpr_handle_t *ret_cmpr) {
    mcpwm_oper_handle_t oper = NULL;
    mcpwm_operator_config_t operator_config = { .group_id = group_id };
    ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer_handle));

    mcpwm_comparator_config_t comparator_config = { .flags.update_cmp_on_tez = true };
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &comparator_config, ret_cmpr));

    mcpwm_gen_handle_t generator = NULL;
    mcpwm_generator_config_t generator_config = { .gen_gpio_num = gpio_pin };
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &generator_config, &generator));

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(generator,
                    MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(generator,
                    MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, *ret_cmpr, MCPWM_GEN_ACTION_LOW)));
}

void app_main(void)
{
    // 雖然這裡設定無緩衝，但我們會在 while 迴圈中手動處理緩衝
    setvbuf(stdin, NULL, _IONBF, 0);
    setvbuf(stdout, NULL, _IONBF, 0);

    ESP_LOGI(TAG, "初始化 MCPWM (360舵機腳位已改為 GPIO 14)...");

    mcpwm_timer_handle_t timer = NULL;
    mcpwm_timer_config_t timer_config = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = SERVO_TIMEBASE_RESOLUTION_HZ,
        .period_ticks = SERVO_TIMEBASE_PERIOD,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &timer));

    mcpwm_cmpr_handle_t limit_servo = NULL;
    mcpwm_cmpr_handle_t continuous_servo = NULL;

    setup_servo_channel(0, SERVO_LIMITED_PIN, timer, &limit_servo);
    setup_servo_channel(0, SERVO_CONTINUOUS_PIN, timer, &continuous_servo);

    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));

    // 初始狀態
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(limit_servo, angle_to_compare(0)));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(continuous_servo, angle_to_compare(CONT_SERVO_STOP_ANGLE)));

    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "系統就緒！請輸入數值並按 Enter：");
    ESP_LOGI(TAG, "  [0 ~ 180]   : 有限舵機 (GPIO 4)");
    ESP_LOGI(TAG, "  [-1 ~ -90]  : 360舵機 (GPIO 14) 逆時針");
    ESP_LOGI(TAG, "  [999]       : 360舵機 停止");
    ESP_LOGI(TAG, "  [200 ~ 290] : 360舵機 順時針");
    ESP_LOGI(TAG, "==================================================");

    // --- 新增：手動接收緩衝區 ---
    char rx_buffer[32]; 
    int rx_index = 0;

    while (1) {
        // 每次讀取一個字元
        int c = fgetc(stdin);

        // 如果讀到有效字元 (不是 EOF)
        if (c != EOF) {
            // 判斷是否為換行符號 (\n) 或 回車符號 (\r) -> 代表使用者按 Enter 了
            if (c == '\n' || c == '\r') {
                if (rx_index > 0) {
                    // 在字串末尾補上結束符號
                    rx_buffer[rx_index] = '\0';
                    
                    // --- 處理指令邏輯 ---
                    int input_val = atoi(rx_buffer); // 將字串轉為整數
                    
                    if (input_val >= 0 && input_val <= 180) {
                        ESP_LOGI(TAG, "指令: 有限舵機 -> %d 度", input_val);
                        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(limit_servo, angle_to_compare(input_val)));
                    }
                    else if (input_val < 0) {
                        int target_pwm_angle = 90 + input_val;
                        if (target_pwm_angle < 0) target_pwm_angle = 0;
                        ESP_LOGI(TAG, "指令: 360舵機(GPIO14) -> 逆時針 (強度 %d)", abs(input_val));
                        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(continuous_servo, angle_to_compare(target_pwm_angle)));
                    }
                    else if (input_val == 999) {
                        ESP_LOGI(TAG, "指令: 360舵機(GPIO14) -> 停止");
                        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(continuous_servo, angle_to_compare(90)));
                    }
                    else if (input_val >= 200 && input_val <= 380) {
                        int offset = input_val - 200;
                        int target_pwm_angle = 90 + offset;
                        if (target_pwm_angle > 180) target_pwm_angle = 180;
                        ESP_LOGI(TAG, "指令: 360舵機(GPIO14) -> 順時針 (強度 %d)", offset);
                        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(continuous_servo, angle_to_compare(target_pwm_angle)));
                    }
                    else {
                        ESP_LOGW(TAG, "未知指令: %s", rx_buffer);
                    }
                    
                    // 清空緩衝區索引，準備接收下一次輸入
                    rx_index = 0;
                }
            }
            else {
                // 如果不是換行，且緩衝區還沒滿，就存進去
                if (rx_index < sizeof(rx_buffer) - 1) {
                    // 只儲存數字或負號，避免存入奇怪的控制碼
                    if ((c >= '0' && c <= '9') || c == '-') {
                        rx_buffer[rx_index++] = (char)c;
                    }
                }
            }
        }
        
        // 稍微休息一下，讓 Watchdog 不會叫，也讓 CPU 喘口氣
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}