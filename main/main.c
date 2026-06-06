#define _USE_MATH_DEFINES
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_defs.h"
#include "esp_gatt_common_api.h"
#include "esp_mac.h"
#include "mpu6050.h"

static const char *TAG = "DRONE_BLE";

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
#define ESC_MID 1500
#define ESC_TAKEOFF 1750

#define LEDC_TIMER    LEDC_TIMER_0
#define LEDC_MODE     LEDC_LOW_SPEED_MODE
#define LEDC_DUTY_RES LEDC_TIMER_14_BIT
#define LEDC_FREQ     50

#define LEDC_MAX_DUTY (16383)

#define PID_SCALE 5.0f

#define TEST_SERVICE_UUID 0x00FF
#define TEST_CHAR_UUID    0xFF01

#define PROFILE_NUM 1
#define PROFILE_APP_IDX 0
#define APP_ID 0x55

volatile int current_throttle = ESC_MIN;

static uint16_t service_handle = 0;
static uint16_t char_handle = 0;

#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_SDA_IO 11
#define I2C_MASTER_SCL_IO 10
#define I2C_MASTER_FREQ_HZ 400000

typedef struct {
    float pitch;
    float roll;
    float yaw;
} attitude_t;

static attitude_t current_attitude = {0.0f, 0.0f, 0.0f};
static mpu6050_raw_data_t accel_data = {0};
static mpu6050_raw_data_t gyro_data = {0};
static int16_t temperature = 0;

// MPU6050校准偏移
static float accel_offset_x = 0.0f;
static float accel_offset_y = 0.0f;
static float accel_offset_z = 0.0f;
static float gyro_offset_x = 0.0f;
static float gyro_offset_y = 0.0f;
static float gyro_offset_z = 0.0f;

#define ACCEL_SCALE 16384.0f
#define GYRO_SCALE 131.0f
#define GYRO_OFFSET 0.90f

#define PID_PITCH_KP 2.0f
#define PID_PITCH_KI 0.1f
#define PID_PITCH_KD 0.5f

#define PID_ROLL_KP 2.0f
#define PID_ROLL_KI 0.1f
#define PID_ROLL_KD 0.5f

#define PID_YAW_KP 1.0f
#define PID_YAW_KI 0.0f
#define PID_YAW_KD 0.3f

#define MAX_ANGLE 30.0f
#define MAX_RATE 180.0f

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prev_error;
    float max_output;
} pid_controller_t;

static pid_controller_t pid_pitch = {PID_PITCH_KP, PID_PITCH_KI, PID_PITCH_KD, 0.0f, 0.0f, MAX_RATE};
static pid_controller_t pid_roll = {PID_ROLL_KP, PID_ROLL_KI, PID_ROLL_KD, 0.0f, 0.0f, MAX_RATE};
static pid_controller_t pid_yaw = {PID_YAW_KP, PID_YAW_KI, PID_YAW_KD, 0.0f, 0.0f, MAX_RATE};

static float target_attitude[3] = {0.0f, 0.0f, 0.0f};
static float motor_output[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static bool mpu6050_initialized = false;

// ==================== 调试用：15秒自动缓降功能 ====================
// 启用此功能后，无人机起飞15秒后会自动缓慢降低电机转速
// 降落后会停止10秒，方便回收无人机
// 如需删除此功能，只需删除以下代码块（直到 END_AUTO_DESCENT）
#define AUTO_DESCENT_ENABLED 1
#define AUTO_DESCENT_DELAY_SEC 15
#define DESCENT_DURATION_SEC 5
#define POST_DESCENT_WAIT_SEC 10

typedef enum {
    DESCENT_STATE_IDLE,
    DESCENT_STATE_FLYING,
    DESCENT_STATE_DESCENDING,
    DESCENT_STATE_LANDED_WAITING,
    DESCENT_STATE_LANDED_COMPLETE
} descent_state_t;

static descent_state_t descent_state = DESCENT_STATE_IDLE;
static uint32_t state_start_time = 0;

void check_auto_descent(void) {
    if (!AUTO_DESCENT_ENABLED) return;
    
    switch (descent_state) {
        case DESCENT_STATE_IDLE:
            if (current_throttle > ESC_MIN + 100) {
                descent_state = DESCENT_STATE_FLYING;
                state_start_time = xTaskGetTickCount();
                ESP_LOGI(TAG, "=== Flight started! Auto descent in %d seconds ===", AUTO_DESCENT_DELAY_SEC);
            }
            break;
            
        case DESCENT_STATE_FLYING: {
            if ((xTaskGetTickCount() - state_start_time) >= pdMS_TO_TICKS(AUTO_DESCENT_DELAY_SEC * 1000)) {
                descent_state = DESCENT_STATE_DESCENDING;
                state_start_time = xTaskGetTickCount();
                ESP_LOGI(TAG, "=== Starting auto descent ===");
            }
            break;
        }
            
        case DESCENT_STATE_DESCENDING: {
            TickType_t descent_ticks = xTaskGetTickCount() - state_start_time;
            float descent_progress = (float)descent_ticks / pdMS_TO_TICKS(DESCENT_DURATION_SEC * 1000);
            
            if (descent_progress >= 1.0f) {
                current_throttle = ESC_MIN;
                descent_state = DESCENT_STATE_LANDED_WAITING;
                state_start_time = xTaskGetTickCount();
                ESP_LOGI(TAG, "=== Auto descent complete! Waiting %d seconds for recovery ===", POST_DESCENT_WAIT_SEC);
            } else {
                int target_throttle = ESC_MIN + (int)((current_throttle - ESC_MIN) * (1.0f - descent_progress));
                current_throttle = target_throttle;
                ESP_LOGI(TAG, "Auto descent: %.1f%% complete, throttle: %d us", descent_progress * 100, current_throttle);
            }
            break;
        }
            
        case DESCENT_STATE_LANDED_WAITING: {
            if ((xTaskGetTickCount() - state_start_time) >= pdMS_TO_TICKS(POST_DESCENT_WAIT_SEC * 1000)) {
                descent_state = DESCENT_STATE_LANDED_COMPLETE;
                ESP_LOGI(TAG, "=== Recovery time complete ===");
            }
            break;
        }
            
        case DESCENT_STATE_LANDED_COMPLETE:
            break;
    }
}
// ==================== END_AUTO_DESCENT ====================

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

void i2c_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0));
    ESP_LOGI(TAG, "I2C initialized on SDA:%d SCL:%d", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
}

void mpu6050_sensor_init(void) {
    esp_err_t ret = mpu6050_init(I2C_MASTER_NUM);
    if (ret == ESP_OK) {
        // 校准MPU6050
        ESP_LOGI(TAG, "Calibrating MPU6050... Keep the drone level and still!");
        vTaskDelay(pdMS_TO_TICKS(1000));  // 等待稳定1秒
        
        float acc_x_sum = 0, acc_y_sum = 0, acc_z_sum = 0;
        float gyro_x_sum = 0, gyro_y_sum = 0, gyro_z_sum = 0;
        int samples = 200;
        
        for (int i = 0; i < samples; i++) {
            ret = mpu6050_read_all(I2C_MASTER_NUM, &accel_data, &gyro_data, &temperature);
            if (ret == ESP_OK) {
                acc_x_sum += (float)accel_data.x;
                acc_y_sum += (float)accel_data.y;
                acc_z_sum += (float)accel_data.z;
                gyro_x_sum += (float)gyro_data.x;
                gyro_y_sum += (float)gyro_data.y;
                gyro_z_sum += (float)gyro_data.z;
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
        
        // 计算偏移量（保存平均值）
        accel_offset_x = acc_x_sum / samples;
        accel_offset_y = acc_y_sum / samples;
        accel_offset_z = acc_z_sum / samples;
        gyro_offset_x = gyro_x_sum / samples;  // X轴偏移
        gyro_offset_y = gyro_y_sum / samples;  // Y轴偏移
        gyro_offset_z = gyro_z_sum / samples;  // Z轴偏移
        
        ESP_LOGI(TAG, "Calibration complete!");
        ESP_LOGI(TAG, "Accel offsets: X=%.2f, Y=%.2f, Z=%.2f", accel_offset_x, accel_offset_y, accel_offset_z);
        ESP_LOGI(TAG, "Gyro offsets: X=%.2f, Y=%.2f, Z=%.2f", gyro_offset_x, gyro_offset_y, gyro_offset_z);
        
        mpu6050_initialized = true;
        ESP_LOGI(TAG, "MPU6050 initialized successfully");
    } else {
        mpu6050_initialized = false;
        ESP_LOGE(TAG, "MPU6050 initialization failed: %d", ret);
        ESP_LOGW(TAG, "Flight controller will run in manual mode only");
    }
}

float pid_update(pid_controller_t *pid, float error, float dt) {
    float p, i, d, output;
    
    pid->integral += error * dt;
    pid->integral = fminf(fmaxf(pid->integral, -pid->max_output), pid->max_output);
    
    d = (error - pid->prev_error) / dt;
    pid->prev_error = error;
    
    p = pid->kp * error;
    i = pid->ki * pid->integral;
    d = pid->kd * d;
    
    output = p + i + d;
    output = fminf(fmaxf(output, -pid->max_output), pid->max_output);
    
    return output;
}

void setMotorPWM(ledc_channel_t channel, int usValue);
void setAllMotors(int usValue);

void motor_mix(float throttle, float pitch_rate, float roll_rate, float yaw_rate, float *motors) {
    motors[0] = throttle + pitch_rate + roll_rate - yaw_rate;
    motors[1] = throttle - pitch_rate + roll_rate + yaw_rate;
    motors[2] = throttle - pitch_rate - roll_rate - yaw_rate;
    motors[3] = throttle + pitch_rate - roll_rate + yaw_rate;
    
    for (int i = 0; i < 4; i++) {
        motors[i] = fminf(fmaxf(motors[i], ESC_MIN), ESC_MAX);
    }
}

static int last_set_throttle = -1;

void flight_controller_task(void *arg) {
    float dt = 0.01f;
    
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10));
        
        if (!mpu6050_initialized) {
            if (current_throttle > ESC_MIN + 50) {
                if (last_set_throttle != current_throttle) {
                    setMotorPWM(M1_CH, current_throttle);
                    setMotorPWM(M2_CH, current_throttle);
                    setMotorPWM(M3_CH, current_throttle);
                    setMotorPWM(M4_CH, current_throttle);
                    last_set_throttle = current_throttle;
                }
            } else if (last_set_throttle != -1) {
                setAllMotors(ESC_MIN);
                last_set_throttle = -1;
            }
            continue;
        }
        
        float pitch_error = target_attitude[0] - current_attitude.pitch;
        float roll_error = target_attitude[1] - current_attitude.roll;
        float yaw_error = target_attitude[2] - current_attitude.yaw;
        
        pitch_error = fminf(fmaxf(pitch_error, -MAX_ANGLE), MAX_ANGLE);
        roll_error = fminf(fmaxf(roll_error, -MAX_ANGLE), MAX_ANGLE);
        yaw_error = fminf(fmaxf(yaw_error, -MAX_ANGLE), MAX_ANGLE);
        
        float pitch_rate = pid_update(&pid_pitch, pitch_error, dt);
        float roll_rate = pid_update(&pid_roll, roll_error, dt);
        float yaw_rate = pid_update(&pid_yaw, yaw_error, dt);
        
        motor_mix(current_throttle, pitch_rate * PID_SCALE, roll_rate * PID_SCALE, yaw_rate * PID_SCALE, motor_output);
        
        if (current_throttle > ESC_MIN + 50) {
            setMotorPWM(M1_CH, (int)motor_output[0]);
            setMotorPWM(M2_CH, (int)motor_output[1]);
            setMotorPWM(M3_CH, (int)motor_output[2]);
            setMotorPWM(M4_CH, (int)motor_output[3]);
            last_set_throttle = -1;
        } else if (last_set_throttle != -1) {
            setAllMotors(ESC_MIN);
            last_set_throttle = -1;
        }
    }
}

void setMotorPWM(ledc_channel_t channel, int usValue) {
    int duty = (usValue - ESC_MIN) * LEDC_MAX_DUTY / (ESC_MAX - ESC_MIN);
    if (duty < 0) duty = 0;
    if (duty > LEDC_MAX_DUTY) duty = LEDC_MAX_DUTY;
    ledc_set_duty(LEDC_MODE, channel, duty);
    ledc_update_duty(LEDC_MODE, channel);
}

void calculate_attitude(float *pitch, float *roll, float *yaw, 
                        float ax, float ay, float az,
                        float gx, float gy, float gz,
                        float dt) {
    // 应用校准偏移
    ax -= accel_offset_x;
    ay -= accel_offset_y;
    az -= accel_offset_z;
    
    // 归一化到g单位
    ax /= ACCEL_SCALE;
    ay /= ACCEL_SCALE;
    az /= ACCEL_SCALE;
    
    // 安全检查：防止除零和异常值
    float ax_sq = ax * ax;
    float az_sq = az * az;
    float sqrt_term = sqrtf(ax_sq + az_sq);
    
    if (sqrt_term < 0.1f) sqrt_term = 0.1f;  // 防止除零
    if (az < 0.1f && az > -0.1f) az = 0.1f;  // 防止atan2异常
    
    // 计算倾角（限制范围）
    float new_pitch = atan2f(ay, sqrt_term) * 180.0f / M_PI;
    float new_roll = atan2f(-ax, az) * 180.0f / M_PI;
    
    // 限制倾角范围（±90度）
    new_pitch = fmaxf(-90.0f, fminf(90.0f, new_pitch));
    new_roll = fmaxf(-90.0f, fminf(90.0f, new_roll));
    
    *pitch = new_pitch;
    *roll = new_roll;
    
    // Yaw使用陀螺仪积分，但添加缓慢修正
    static float filter_yaw = 0.0f;
    gz -= gyro_offset_z;
    gz /= GYRO_SCALE;
    filter_yaw += gz * dt;
    
    // 缓慢修正Yaw漂移（每5秒修正一次）
    static int yaw_correction_counter = 0;
    yaw_correction_counter++;
    if (yaw_correction_counter >= 500) {  // 500 * 10ms = 5秒
        yaw_correction_counter = 0;
        if (fabsf(filter_yaw) > 30.0f) {
            // 如果漂移超过30度，逐渐拉回
            if (filter_yaw > 0) filter_yaw -= 0.5f;
            else filter_yaw += 0.5f;
        } else {
            // 小漂移时快速修正到0
            filter_yaw *= 0.95f;
        }
    }
    
    *yaw = filter_yaw;
}

void mpu6050_task(void *arg) {
    float dt = 0.01f;
    int error_count = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10));

        esp_err_t ret = mpu6050_read_all(I2C_MASTER_NUM, &accel_data, &gyro_data, &temperature);
        if (ret == ESP_OK) {
            // 数据有效性检查：加速度计向量模应该在0.7g-1.3g之间
            float acc_magnitude = sqrtf((float)accel_data.x * accel_data.x + 
                                       (float)accel_data.y * accel_data.y + 
                                       (float)accel_data.z * accel_data.z);
            float acc_g = acc_magnitude / ACCEL_SCALE;
            
            // 如果数据异常（可能是噪声或电机干扰），跳过这次读取
            if (acc_g < 0.5f || acc_g > 2.0f) {
                error_count++;
                if (error_count <= 3) {
                    ESP_LOGW(TAG, "Invalid accel data: %.2fg (count: %d)", acc_g, error_count);
                }
                continue;
            }
            
            error_count = 0;
            
            // 传递原始数据给calculate_attitude
            calculate_attitude(&current_attitude.pitch, &current_attitude.roll, &current_attitude.yaw,
                              (float)accel_data.x, (float)accel_data.y, (float)accel_data.z,
                              (float)gyro_data.x, (float)gyro_data.y, (float)gyro_data.z, dt);
        } else {
            ESP_LOGE(TAG, "Failed to read MPU6050 data: %d", ret);
        }
    }
}

void setAllMotors(int usValue) {
    setMotorPWM(M1_CH, usValue);
    setMotorPWM(M2_CH, usValue);
    setMotorPWM(M3_CH, usValue);
    setMotorPWM(M4_CH, usValue);
    current_throttle = usValue;
    ESP_LOGI(TAG, "All motors set to: %d us", usValue);
}

static void execute_cmd(const char *cmd) {
    if (strcmp(cmd, "up") == 0 || strcmp(cmd, "u") == 0) {
        if (current_throttle < ESC_MAX) {
            current_throttle += 100;
            if (current_throttle > ESC_MAX) current_throttle = ESC_MAX;
        }
        setAllMotors(current_throttle);
    } else if (strcmp(cmd, "down") == 0 || strcmp(cmd, "d") == 0) {
        if (current_throttle > ESC_MIN) {
            current_throttle -= 100;
            if (current_throttle < ESC_MIN) current_throttle = ESC_MIN;
        }
        setAllMotors(current_throttle);
    } else if (strcmp(cmd, "stop") == 0 || strcmp(cmd, "s") == 0) {
        current_throttle = ESC_MIN;
        setAllMotors(ESC_MIN);
    } else if (strcmp(cmd, "takeoff") == 0 || strcmp(cmd, "t") == 0) {
        current_throttle = ESC_TAKEOFF;
        setAllMotors(ESC_TAKEOFF);
        ESP_LOGI(TAG, "Takeoff mode activated!");
    } else if (strcmp(cmd, "boost") == 0 || strcmp(cmd, "b") == 0) {
        if (current_throttle < ESC_MAX) {
            current_throttle += 200;
            if (current_throttle > ESC_MAX) current_throttle = ESC_MAX;
        }
        setAllMotors(current_throttle);
        ESP_LOGI(TAG, "Boost mode! Throttle increased rapidly");
    }
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
        case ESP_GAP_BLE_EXT_ADV_SET_PARAMS_COMPLETE_EVT: {
            ESP_LOGI(TAG, "Extended ADV params set complete");
            break;
        }
        case ESP_GAP_BLE_EXT_ADV_DATA_SET_COMPLETE_EVT: {
            esp_ble_gap_ext_adv_t ext_adv = {
                .instance = 0,
                .duration = 0,
                .max_events = 0,
            };
            esp_ble_gap_ext_adv_start(1, &ext_adv);
            break;
        }
        case ESP_GAP_BLE_EXT_ADV_START_COMPLETE_EVT:
            ESP_LOGI(TAG, "Bluetooth advertising started");
            break;
        default:
            break;
    }
}

static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) {
    switch (event) {
        case ESP_GATTS_REG_EVT: {
            ESP_LOGI(TAG, "GATTS_REG_EVT - Setting up BLE");
            
            esp_ble_gap_set_device_name("ESP32_Drone");
            ESP_LOGI(TAG, "Device name set to ESP32_Drone - Search for this on your phone!");
            
            esp_ble_gap_ext_adv_params_t ext_adv_params = {
                .type = ADV_TYPE_IND,
                .interval_min = 0x00A0,
                .interval_max = 0x00A0,
                .channel_map = ADV_CHNL_ALL,
                .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
                .filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
                .tx_power = EXT_ADV_TX_PWR_NO_PREFERENCE,
                .primary_phy = ESP_BLE_GAP_PHY_1M,
                .max_skip = 0,
                .secondary_phy = ESP_BLE_GAP_PHY_1M,
                .sid = 0,
                .scan_req_notif = false,
            };
            esp_ble_gap_ext_adv_set_params(0, &ext_adv_params);
            ESP_LOGI(TAG, "Extended ADV params set");
            
            uint8_t adv_data_raw[] = {
                0x02, 0x01, 0x06,
                0x03, 0x03, 0xFF, 0x00,
                0x0F, 0x09, 'E', 'S', 'P', '3', '2', '_', 'D', 'r', 'o', 'n', 'e'
            };
            esp_ble_gap_config_ext_adv_data_raw(0, sizeof(adv_data_raw), adv_data_raw);
            ESP_LOGI(TAG, "ADV data configured - Searching for ESP32_Drone");
            
            esp_gatt_srvc_id_t svc_id = {
                .id = {
                    .uuid = {
                        .len = ESP_UUID_LEN_16,
                        .uuid.uuid16 = TEST_SERVICE_UUID,
                    },
                },
                .is_primary = true,
            };
            esp_ble_gatts_create_service(gatts_if, &svc_id, 4);
            break;
        }
        case ESP_GATTS_CREATE_EVT: {
            service_handle = param->create.service_handle;
            ESP_LOGI(TAG, "Service created, handle: %d", service_handle);
            
            esp_bt_uuid_t char_uuid = {
                .len = ESP_UUID_LEN_16,
                .uuid.uuid16 = TEST_CHAR_UUID,
            };
            esp_ble_gatts_add_char(service_handle, &char_uuid,
                ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_READ,
                NULL, NULL);
            break;
        }
        case ESP_GATTS_ADD_CHAR_EVT: {
            char_handle = param->add_char.attr_handle;
            ESP_LOGI(TAG, "Characteristic added, handle: %d", char_handle);
            
            esp_ble_gatts_start_service(service_handle);
            break;
        }
        case ESP_GATTS_START_EVT:
            ESP_LOGI(TAG, "GATT service started");
            break;
        case ESP_GATTS_READ_EVT: {
            ESP_LOGI(TAG, "GATT READ_EVT");
            esp_gatt_rsp_t rsp;
            memset(&rsp, 0, sizeof(esp_gatt_rsp_t));
            rsp.attr_value.len = 4;
            rsp.attr_value.value[0] = (uint8_t)(current_throttle & 0xFF);
            rsp.attr_value.value[1] = (uint8_t)((current_throttle >> 8) & 0xFF);
            rsp.attr_value.value[2] = 0;
            rsp.attr_value.value[3] = 0;
            esp_ble_gatts_send_response(gatts_if, param->read.conn_id, param->read.trans_id, ESP_GATT_OK, &rsp);
            break;
        }
        case ESP_GATTS_WRITE_EVT: {
            if (param->write.len > 0) {
                char cmd[32];
                int len = param->write.len < 31 ? param->write.len : 31;
                strncpy(cmd, (char *)param->write.value, len);
                cmd[len] = '\0';
                ESP_LOGI(TAG, "Received command: %s", cmd);
                execute_cmd(cmd);
            }
            esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, ESP_GATT_OK, NULL);
            break;
        }
        case ESP_GATTS_CONNECT_EVT:
            ESP_LOGI(TAG, "Bluetooth connected");
            break;
        case ESP_GATTS_DISCONNECT_EVT:
            ESP_LOGI(TAG, "Bluetooth disconnected, restarting advertising");
            esp_ble_gap_ext_adv_t ext_adv = {
                .instance = 0,
                .duration = 0,
                .max_events = 0,
            };
            esp_ble_gap_ext_adv_start(1, &ext_adv);
            break;
        default:
            break;
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "=== ESP32 Drone BLE Controller ===");

    ledc_init();

    ESP_LOGI(TAG, "\n=== ESC Calibration Sequence ===");
    ESP_LOGI(TAG, "Step 1: Sending MAX throttle (2000us)");
    
    setAllMotors(ESC_MAX);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "Step 2: Sending MIN throttle (1000us)");
    
    setAllMotors(ESC_MIN);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "ESC Calibration Complete!");
    ESP_LOGI(TAG, "Connect motor power supply now");
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "\n=== Initializing Sensors ===");
    i2c_init();
    mpu6050_sensor_init();

    xTaskCreatePinnedToCore(mpu6050_task, "mpu6050_task", 4096, NULL, 2, NULL, 1);
    ESP_LOGI(TAG, "MPU6050 task created on core 1");

    xTaskCreatePinnedToCore(flight_controller_task, "flight_ctrl", 4096, NULL, 1, NULL, 1);
    ESP_LOGI(TAG, "Flight controller task created on core 1");

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
    
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());
    
    esp_ble_gatts_register_callback(gatts_event_handler);
    esp_ble_gap_register_callback(gap_event_handler);
    esp_ble_gatts_app_register(APP_ID);

    ESP_LOGI(TAG, "==================== Ready for Control ====================");
    ESP_LOGI(TAG, "Connect to Bluetooth: ESP32_Drone");
    ESP_LOGI(TAG, "Use a BLE serial app to send commands:");
    ESP_LOGI(TAG, "Commands: up/u (+100us), down/d (-100us), stop/s");
    ESP_LOGI(TAG, "          takeoff/t (1300us), boost/b (+200us)");

    while (1) {
        check_auto_descent();
        vTaskDelay(pdMS_TO_TICKS(100));
        ESP_LOGI(TAG, "Current throttle: %d us | Attitude: Pitch=%.2f Roll=%.2f Yaw=%.2f", 
                 current_throttle, 
                 current_attitude.pitch, 
                 current_attitude.roll, 
                 current_attitude.yaw);
    }
}
