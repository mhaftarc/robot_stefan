#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "motor.h"

// quick test of the motor driver, wheels up in the air!

static const char *TAG = "main";

static void drive(
    const char *what,
    float l,
    float r
)
{
    ESP_LOGI(TAG, "%s", what);
    motor_cmd_t cmd = { .left = l, .right = r };
    motor_set(cmd);
    vTaskDelay(pdMS_TO_TICKS(2000));

    motor_stop();
    vTaskDelay(pdMS_TO_TICKS(1000));
}

void app_main(
    void
)
{
    ESP_ERROR_CHECK(motor_init());

    ESP_LOGI(TAG, "start in 3 s");
    vTaskDelay(pdMS_TO_TICKS(3000));

    while (1) {
        drive("forward", 0.5f, 0.5f);
        drive("back", -0.5f, -0.5f);
        drive("spin", 0.5f, -0.5f);
        drive("left only", 0.5f, 0.0f);
    }
}
