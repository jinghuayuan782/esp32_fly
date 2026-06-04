#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"

static const char *TAG = "DRONE_MOTOR";

#define M1_PIN  3
#define M2_PIN  4
#define M3_PIN  5
#define M4_PIN  6

#define M1_CH   LEDC_CHANNEL_0
#define M2_CH   LEDC_CHANNEL_1
#define M3_CH   LEDC_CHANNEL_2
#define M4_CH   LEDC_CHANNEL_3

#define ESC_MIN 1000
#define ESC_MAX 2000

#define LEDC_TIMER    LEDC_TIMER_0
#define LEDC_MODE     LEDC_LOW_SPEED_MODE
#define LEDC_DUTY_RES LEDC_TIMER_14_BIT
#define LEDC_FREQ     50

#define LEDC_MAX_DUTY (16383)

void ledc_init(void) {
    ledc_timer_config_t ledc_timer = {
        .timer_num = LEDC_TIMER,
        .speed_mode = LEDC_MODE,
        .duty_resolution = LEDC_DUTY_RES,
        .freq_hz = LEDC_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel[4] = {
        {.channel = M1_CH, .gpio_num = M1_PIN, .timer_sel = LEDC_TIMER, .speed_mode = LEDC_MODE, .duty = 0},
        {.channel = M2_CH, .gpio_num = M2_PIN, .timer_sel = LEDC_TIMER, .speed_mode = LEDC_MODE, .duty = 0},
        {.channel = M3_CH, .gpio_num = M3_PIN, .timer_sel = LEDC_TIMER, .speed_mode = LEDC_MODE, .duty = 0},
        {.channel = M4_CH, .gpio_num = M4_PIN, .timer_sel = LEDC_TIMER, .speed_mode = LEDC_MODE, .duty = 0}
    };

    for (int i = 0; i < 4; i++) {
        ledc_channel_config(&ledc_channel[i]);
        ESP_LOGI(TAG, "LEDC channel %d initialized on GPIO %d", i, ledc_channel[i].gpio_num);
    }
}

void setMotorPWM(ledc_channel_t channel, int usValue) {
    int duty = (usValue - ESC_MIN) * LEDC_MAX_DUTY / (ESC_MAX - ESC_MIN);
    if (duty < 0) duty = 0;
    if (duty > LEDC_MAX_DUTY) duty = LEDC_MAX_DUTY;
    ledc_set_duty(LEDC_MODE, channel, duty);
    ledc_update_duty(LEDC_MODE, channel);
}

void wifi_init_softap(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = "ESP32_Drone_Motor",
            .ssid_len = strlen("ESP32_Drone_Motor"),
            .password = "12345678",
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA_WPA2_PSK
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "WiFi AP started: ESP32_Drone_Motor");
}

void app_main(void) {
    ESP_LOGI(TAG, "=== ESP32 Drone Motor Controller ===");

    ledc_init();

    ESP_LOGI(TAG, "\n=== ESC Calibration Sequence ===");
    ESP_LOGI(TAG, "Step 1: Sending MAX throttle (2000us)");
    
    setMotorPWM(M1_CH, ESC_MAX);
    setMotorPWM(M2_CH, ESC_MAX);
    setMotorPWM(M3_CH, ESC_MAX);
    setMotorPWM(M4_CH, ESC_MAX);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "Step 2: Sending MIN throttle (1000us)");
    
    setMotorPWM(M1_CH, ESC_MIN);
    setMotorPWM(M2_CH, ESC_MIN);
    setMotorPWM(M3_CH, ESC_MIN);
    setMotorPWM(M4_CH, ESC_MIN);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "ESC Calibration Complete!");
    ESP_LOGI(TAG, "Connect motor power supply now");
    vTaskDelay(pdMS_TO_TICKS(3000));

    wifi_init_softap();

    ESP_LOGI(TAG, "==================== Motor Test Started ====================");

    while (1) {
        ESP_LOGI(TAG, "\n--- Throttle Up Phase ---");
        for (int pwm = ESC_MIN; pwm <= 1600; pwm += 50) {
            setMotorPWM(M1_CH, pwm);
            setMotorPWM(M2_CH, pwm);
            setMotorPWM(M3_CH, pwm);
            setMotorPWM(M4_CH, pwm);
            ESP_LOGI(TAG, "Current PWM: %d", pwm);
            vTaskDelay(pdMS_TO_TICKS(200));
        }

        vTaskDelay(pdMS_TO_TICKS(2000));

        ESP_LOGI(TAG, "\n--- Throttle Down Phase ---");
        for (int pwm = 1600; pwm >= ESC_MIN; pwm -= 50) {
            setMotorPWM(M1_CH, pwm);
            setMotorPWM(M2_CH, pwm);
            setMotorPWM(M3_CH, pwm);
            setMotorPWM(M4_CH, pwm);
            ESP_LOGI(TAG, "Current PWM: %d", pwm);
            vTaskDelay(pdMS_TO_TICKS(200));
        }

        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}