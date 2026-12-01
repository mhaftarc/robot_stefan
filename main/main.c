#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "motor.h"
#include "battery.h"

// quick test of the motor driver, wheels up in the air!
// battery voltage is printed to check the power without a multimeter

static const char *TAG = "main";

static void drive(
    const char *what,
    float l,
    float r
)
{
    motor_cmd_t cmd = { .left = l, .right = r };
    motor_set(cmd);
    vTaskDelay(pdMS_TO_TICKS(500));

    // read while the motors pull current
    ESP_LOGI(TAG, "%s, battery %.2f V", what, battery_read_v());
    vTaskDelay(pdMS_TO_TICKS(1500));

    motor_stop();
    vTaskDelay(pdMS_TO_TICKS(1000));
}

void app_main(
    void
)
{
    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(battery_init());

    ESP_LOGI(TAG, "battery at rest %.2f V, start in 3 s", battery_read_v());
    vTaskDelay(pdMS_TO_TICKS(3000));

    while (1) {
        drive("forward", 1.0f, 1.0f);
        drive("back", -1.0f, -1.0f);
        drive("spin", 1.0f, -1.0f);
        drive("left only", 1.0f, 0.0f);
    }
}
