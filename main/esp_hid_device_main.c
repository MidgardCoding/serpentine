/*
 * SPDX-FileCopyrightText: 2021-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <inttypes.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"

#if CONFIG_BT_NIMBLE_ENABLED
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#else
#include "esp_bt_defs.h"
#if CONFIG_BT_BLE_ENABLED
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_defs.h"
#endif
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#if CONFIG_BT_SDP_COMMON_ENABLED
#include "esp_sdp_api.h"
#endif /* CONFIG_BT_SDP_COMMON_ENABLED */
#endif

#include "esp_hidd.h"
#include "esp_hid_gap.h"

static const char *TAG = "HID_DEV_DEMO";
#define HID_BATTERY_LEVEL 60

typedef struct
{
    esp_hidd_dev_t *hid_dev;
    uint8_t protocol_mode;
    uint8_t *buffer;
} local_param_t;

#if CONFIG_BT_BLE_ENABLED || CONFIG_BT_NIMBLE_ENABLED
static local_param_t s_ble_hid_param = {0};

static const uint8_t gamepadReportMap[] = {
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x05, // Usage (Game Pad)
    0xA1, 0x01, // Collection (Application)

    0x85, 0x01, // Report ID (1)

    0x09, 0x30, // Usage (X)
    0x09, 0x31, // Usage (Y)

    0x16, 0x00, 0x80, // Logical Minimum (-32768)
    0x26, 0xFF, 0x7F, // Logical Maximum (32767)

    0x75, 0x10, // Report Size (16 bits)
    0x95, 0x02, // Report Count (2 axes)

    0x81, 0x02, // Input (Data, Variable, Absolute)

    0xC0 // End Collection
};

void send_gamepad(int16_t x, int16_t y)
{
    uint8_t buffer[4];

    // X axis - little endian
    buffer[0] = x & 0xFF;
    buffer[1] = (x >> 8) & 0xFF;

    // Y axis - little endian
    buffer[2] = y & 0xFF;
    buffer[3] = (y >> 8) & 0xFF;

    esp_hidd_dev_input_set(
        s_ble_hid_param.hid_dev,
        0,
        1,
        buffer,
        sizeof(buffer));
}

static volatile bool ble_connected = false;

int16_t map_angle_to_axis(float angle)
{
    const float max_angle = 35.0f;
    const float deadband = 1.0f;

    if (angle > -deadband && angle < deadband)
        return 0;

    if (angle > max_angle)
        angle = max_angle;
    if (angle < -max_angle)
        angle = -max_angle;

    float magnitude = (fabsf(angle) - deadband) / (max_angle - deadband);
    return (int16_t)((angle < 0.0f ? -magnitude : magnitude) * 32767.0f);
}

// ---------------------------------------------------------------------------
// Motion controller (Serpentine)
// ---------------------------------------------------------------------------

#define SDA_GPIO 5 // XIAO D4
#define SCL_GPIO 6 // XIAO D5

static esp_err_t read_register(
    i2c_master_dev_handle_t device,
    uint8_t reg,
    uint8_t *value)
{
    return i2c_master_transmit_receive(device, &reg, 1, value, 1, 300);
}

void mpu_task(void *pvParameters)
{
    // Bus Config

    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = SDA_GPIO,
        .scl_io_num = SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus_handle;

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_7,
        .device_address = 0x68,
        .scl_speed_hz = 100000,
    };

    // Add bus handle to the main line

    i2c_master_dev_handle_t mpu_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &mpu_handle));

    for (uint8_t address = 0x68; address <= 0x69; address++)
    {
        esp_err_t err = i2c_master_probe(bus_handle, address, 1000);
        printf("0x%02X: %s\n", address, esp_err_to_name(err));
    }

    // Waking up the sensor

    uint8_t wake_command[] = {0x6B, 0x00};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu_handle, wake_command, sizeof(wake_command), 1000));

    // Configure accelerometer: ±2g
    uint8_t accel_config[] = {0x1C, 0x00};
    ESP_ERROR_CHECK(i2c_master_transmit(
        mpu_handle, accel_config, sizeof(accel_config), 1000));

    // Configure gyroscope: ±250 degrees/s
    uint8_t gyro_config[] = {0x1B, 0x00};
    ESP_ERROR_CHECK(i2c_master_transmit(
        mpu_handle, gyro_config, sizeof(gyro_config), 1000));

    // Configure digital low-pass filter
    uint8_t filter_config[] = {0x1A, 0x03};
    ESP_ERROR_CHECK(i2c_master_transmit(
        mpu_handle, filter_config, sizeof(filter_config), 1000));

    uint8_t who_am_i = 0;
    esp_err_t err = read_register(mpu_handle, 0x75, &who_am_i);

    if (err == ESP_OK)
    {
        printf("WHO_AM_I = 0x%02X\n", who_am_i);
    }
    else
    {
        printf("WHO_AM_I read error: %s\n", esp_err_to_name(err));
    }

    float roll, pitch;

    float roll_filtered = 0.0f;
    float pitch_filtered = 0.0f;
    bool filter_initialized = false;

    // Neutral position calibration
    const int CALIBRATION_SAMPLES = 80;

    float calibration_sum = 0.0f;
    float calibration_sum_pitch = 0.0f;
    float calibration_sum_gx = 0.0f;
    float calibration_sum_gy = 0.0f;
    float calibration_sum_gz = 0.0f;

    float neutral_roll = 0.0f;
    float neutral_pitch = 0.0f;

    // Gyroscope biases: hardcoded fallback, replaced by calibration below
    float gx_bias_dps = -1.50f;
    float gy_bias_dps = 3.35f;
    float gz_bias_dps = 1.53f;

    int calibration_count = 0;
    bool calibrated = false;

    int64_t previous_time_us = esp_timer_get_time();

    // Reading data in loop

    uint8_t start_register = 0x3B;
    uint8_t data[14];
    while (1)
    {
        esp_err_t err = i2c_master_transmit_receive(
            mpu_handle, &start_register, 1, data, sizeof(data), 1000);

        if (err != ESP_OK)
        {
            printf("I2C read error: %s\n", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Accelerometer

        int16_t ax = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
        int16_t ay = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
        int16_t az = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

        float ax_g = ax / 16384.0f;
        float ay_g = ay / 16384.0f;
        float az_g = az / 16384.0f;

        float roll_raw = atan2f(ay_g, az_g) * 180.0f / (float)M_PI;

        float pitch_raw = atan2f(
                              -ax_g,
                              sqrtf(ay_g * ay_g + az_g * az_g)) *
                          180.0f / M_PI;

        // Automatic neutral calibration
        if (!calibrated)
        {
            calibration_sum += roll_raw;
            calibration_sum_pitch += pitch_raw;
            calibration_count++;

            int16_t cgx = (int16_t)(((uint16_t)data[8] << 8) | data[9]);
            int16_t cgy = (int16_t)(((uint16_t)data[10] << 8) | data[11]);
            int16_t cgz = (int16_t)(((uint16_t)data[12] << 8) | data[13]);

            calibration_sum_gx += cgx / 131.0f;
            calibration_sum_gy += cgy / 131.0f;
            calibration_sum_gz += cgz / 131.0f;

            if (calibration_count >= CALIBRATION_SAMPLES)
            {
                neutral_roll = calibration_sum / CALIBRATION_SAMPLES;
                neutral_pitch = calibration_sum_pitch / CALIBRATION_SAMPLES;

                gx_bias_dps = calibration_sum_gx / CALIBRATION_SAMPLES;
                gy_bias_dps = calibration_sum_gy / CALIBRATION_SAMPLES;
                gz_bias_dps = calibration_sum_gz / CALIBRATION_SAMPLES;

                calibrated = true;
                filter_initialized = false;

                printf(
                    "Calibration complete! "
                    "Neutral roll: %.2f deg | Neutral pitch: %.2f deg | "
                    "Gyro bias: %.2f %.2f %.2f deg/s\n",
                    neutral_roll,
                    neutral_pitch,
                    gx_bias_dps,
                    gy_bias_dps,
                    gz_bias_dps);
            }

            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }

        // Gyroscope

        int16_t gx = (int16_t)(((uint16_t)data[8] << 8) | data[9]);
        int16_t gy = (int16_t)(((uint16_t)data[10] << 8) | data[11]);
        int16_t gz = (int16_t)(((uint16_t)data[12] << 8) | data[13]);

        // Gyroscope biases come from the neutral calibration above

        float gx_dps = gx / 131.0f - gx_bias_dps;
        float gy_dps = gy / 131.0f - gy_bias_dps;
        float gz_dps = gz / 131.0f - gz_bias_dps;

        // Filter
        float roll_acc = roll_raw - neutral_roll;
        float pitch_acc = pitch_raw - neutral_pitch;

        int64_t now_us = esp_timer_get_time();
        float dt = (now_us - previous_time_us) / 1000000.0f;
        previous_time_us = now_us;

        if (dt <= 0.0f || dt > 0.2f)
        {
            dt = 0.025f; // Fallback
        }

        const float alpha = 0.98f;

        if (!filter_initialized)
        {
            roll_filtered = roll_acc;
            pitch_filtered = pitch_acc;
            filter_initialized = true;
        }
        else
        {
            roll_filtered =
                alpha * (roll_filtered + gx_dps * dt) + (1.0f - alpha) * roll_acc;

            pitch_filtered =
                alpha * (pitch_filtered + gy_dps * dt) + (1.0f - alpha) * pitch_acc;
        }

        roll = roll_filtered;
        pitch = pitch_filtered;

        // Send motion data to the host

        if (ble_connected)
        {
            int16_t steering = map_angle_to_axis(roll);
            int16_t throttle = map_angle_to_axis(pitch);

            send_gamepad(steering, throttle);
        }

        // Display values

        printf(
            "FILTERED: ROLL=%7.3f PITCH=%7.3f | "
            "HID: X=%6d Y=%6d\n",
            roll,
            pitch,
            map_angle_to_axis(roll),
            map_angle_to_axis(pitch));
        printf("Raw data: %02X %02X %02X %02X %02X %02X\n",
               data[0], data[1], data[2], data[3], data[4], data[5]);

        printf("Gyro: X=%.2f Y=%.2f Z=%.2f deg/s\n",
               gx_dps, gy_dps, gz_dps);

        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

static esp_hid_raw_report_map_t ble_report_maps[] = {
    {.data = gamepadReportMap,
     .len = sizeof(gamepadReportMap)},
};

static esp_hid_device_config_t ble_hid_config = {
    .vendor_id = 0x16C0,
    .product_id = 0x05DF,
    .version = 0x0100,
    .device_name = "ESP BLE HID2",
    .manufacturer_name = "Espressif",
    .serial_number = "1234567890",
    .report_maps = ble_report_maps,
    .report_maps_len = 1};

static void ble_hidd_event_callback(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;
    static const char *TAG = "HID_DEV_BLE";

    switch (event)
    {
    case ESP_HIDD_START_EVENT:
    {
        ESP_LOGI(TAG, "START");
        esp_hid_ble_gap_adv_start();
        break;
    }
    case ESP_HIDD_CONNECT_EVENT:
    {
        ESP_LOGI(TAG, "CONNECT");
        ble_connected = true;
        break;
    }
    case ESP_HIDD_PROTOCOL_MODE_EVENT:
    {
        ESP_LOGI(TAG, "PROTOCOL MODE[%u]: %s", param->protocol_mode.map_index, param->protocol_mode.protocol_mode ? "REPORT" : "BOOT");
        break;
    }
    case ESP_HIDD_CONTROL_EVENT:
    {
        ESP_LOGI(TAG, "CONTROL[%u]: %sSUSPEND", param->control.map_index, param->control.control ? "EXIT_" : "");
        break;
    }
    case ESP_HIDD_OUTPUT_EVENT:
    {
        ESP_LOGI(TAG, "OUTPUT[%u]: %8s ID: %2u, Len: %d, Data:", param->output.map_index, esp_hid_usage_str(param->output.usage), param->output.report_id, param->output.length);
        ESP_LOG_BUFFER_HEX(TAG, param->output.data, param->output.length);
        break;
    }
    case ESP_HIDD_FEATURE_EVENT:
    {
        ESP_LOGI(TAG, "FEATURE[%u]: %8s ID: %2u, Len: %d, Data:", param->feature.map_index, esp_hid_usage_str(param->feature.usage), param->feature.report_id, param->feature.length);
        ESP_LOG_BUFFER_HEX(TAG, param->feature.data, param->feature.length);
        break;
    }
    case ESP_HIDD_DISCONNECT_EVENT:
    {
        ble_connected = false;

        ESP_LOGI(TAG, "DISCONNECT: %s",
                 esp_hid_disconnect_reason_str(
                     esp_hidd_dev_transport_get(param->disconnect.dev),
                     param->disconnect.reason));

        esp_hid_ble_gap_adv_start();
        break;
    }
    case ESP_HIDD_STOP_EVENT:
    {
        ESP_LOGI(TAG, "STOP");
        break;
    }
    default:
        break;
    }
    return;
}
#endif

#if CONFIG_BT_NIMBLE_ENABLED
void ble_hid_device_host_task(void *param)
{
    ESP_LOGI(TAG, "BLE Host Task Started");
    /* This function will return only when nimble_port_stop() is executed */
    nimble_port_run();

    nimble_port_freertos_deinit();
}
void ble_store_config_init(void);
#endif

void app_main(void)
{
    esp_err_t ret;
#if HID_DEV_MODE == HIDD_IDLE_MODE
    ESP_LOGE(TAG, "Please turn on BT HID device or BLE!");
    return;
#endif
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "setting hid gap, mode:%d", HID_DEV_MODE);
    ret = esp_hid_gap_init(HID_DEV_MODE);
    ESP_ERROR_CHECK(ret);

#if CONFIG_BT_BLE_ENABLED || CONFIG_BT_NIMBLE_ENABLED
    ret = esp_hid_ble_gap_adv_init(ESP_HID_APPEARANCE_GENERIC, ble_hid_config.device_name);
    ESP_ERROR_CHECK(ret);
#if CONFIG_BT_BLE_ENABLED
    if ((ret = esp_ble_gatts_register_callback(esp_hidd_gatts_event_handler)) != ESP_OK)
    {
        ESP_LOGE(TAG, "GATTS register callback failed: %d", ret);
        return;
    }
#endif
    ESP_LOGI(TAG, "setting ble device");
    ESP_ERROR_CHECK(
        esp_hidd_dev_init(&ble_hid_config, ESP_HID_TRANSPORT_BLE, ble_hidd_event_callback, &s_ble_hid_param.hid_dev));
    ESP_ERROR_CHECK(esp_hidd_dev_battery_set(s_ble_hid_param.hid_dev, HID_BATTERY_LEVEL));
#endif

#if CONFIG_BT_NIMBLE_ENABLED
    /* XXX Need to have template for store */
    ble_store_config_init();

    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    /* Starting nimble task after gatts is initialized*/
    nimble_port_freertos_init(ble_hid_device_host_task);
#endif
    xTaskCreate(
        mpu_task,
        "mpu_task",
        4096,
        NULL,
        5,
        NULL);
}
