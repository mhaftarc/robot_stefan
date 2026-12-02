#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "robot_types.h"
#include "motor.h"
#include "bt_link.h"
#include "protocol.h"
#include "line_sensor.h"
#include "ultrasonic.h"
#include "battery.h"

// MS1 version: manual driving over BT, fail-safe, telemetry
// LINE / FOLLOW / AVOID can be selected but the robot just stands (autonomy comes later)

#define HEARTBEAT_TIMEOUT_MS 300
#define TELEMETRY_EVERY      2      // main loop is 50 ms, so telemetry every 100 ms

#define MSG_ACK  0x85
#define MSG_ECHO 0x86

static const char *TAG = "main";

static SemaphoreHandle_t lock;                  // mode + motors are used by two tasks
static robot_mode_t mode = MODE_IDLE;
static uint32_t last_hb_ms = 0;
static autonomy_params_t params;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// builds AA | type | len | payload | crc and sends it
static void send_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t buf[4 + PROTO_MAX_PAYLOAD];
    buf[0] = PROTO_START;
    buf[1] = type;
    buf[2] = len;
    memcpy(&buf[3], payload, len);
    buf[3 + len] = protocol_crc8(&buf[1], 2 + len);   // crc without the 0xAA
    bt_link_write(buf, 4 + len);
}

static void set_param(uint8_t id, float v)
{
    switch (id) {
    case 1: params.line_kp = v; break;
    case 2: params.line_ki = v; break;
    case 3: params.line_kd = v; break;
    case 4: params.line_base_speed = v; break;
    case 5: params.follow_target_cm = v; break;
    case 6: params.follow_kp = v; break;
    case 7: params.avoid_dist_cm = v; break;
    case 8: params.avoid_speed = v; break;
    default: break;
    }
}

// what to do with one good frame from the app
static void handle_frame(const frame_t *f)
{
    xSemaphoreTake(lock, portMAX_DELAY);

    switch (f->type) {
    case MSG_HEARTBEAT:
        last_hb_ms = now_ms();
        break;

    case MSG_DRIVE:
        // only in manual, otherwise ignored
        if (mode == MODE_MANUAL && f->len == 2) {
            motor_cmd_t cmd = {
                .left = (int8_t)f->payload[0] / 100.0f,    // int8 first, 0xCE = -50 not 206
                .right = (int8_t)f->payload[1] / 100.0f,
            };
            motor_set(cmd);
        }
        break;

    case MSG_STOP:
        motor_stop();
        mode = MODE_IDLE;
        break;

    case MSG_SET_MODE:
        // app cant ask for FAILSAFE (5), only the robot goes there
        if (f->len == 1 && f->payload[0] < MODE_FAILSAFE) {
            motor_stop();                     // every mode starts from standing still
            mode = (robot_mode_t)f->payload[0];
            last_hb_ms = now_ms();            // dont fall into failsafe right away
            uint8_t t = MSG_SET_MODE;
            send_frame(MSG_ACK, &t, 1);
            ESP_LOGI(TAG, "mode %d", mode);
        }
        break;

    case MSG_PARAM:
        if (f->len == 5) {
            float v;
            memcpy(&v, &f->payload[1], 4);    // little-endian, same as ESP32
            set_param(f->payload[0], v);
            uint8_t t = MSG_PARAM;
            send_frame(MSG_ACK, &t, 1);
        }
        break;

    case MSG_PING:
        // answer right away, the app measures the round trip
        if (f->len == 4) {
            send_frame(MSG_ECHO, f->payload, 4);
        }
        break;

    default:
        break;
    }

    xSemaphoreGive(lock);
}

// reads bytes from BT and feeds the parser
static void bt_rx_task(void *arg)
{
    uint8_t buf[64];
    frame_t f;

    while (1) {
        size_t n = bt_link_read(buf, sizeof(buf), 100);
        for (size_t i = 0; i < n; i++) {
            if (protocol_feed(buf[i], &f)) {
                handle_frame(&f);
            }
        }
    }
}

static void send_telemetry(void)
{
    uint8_t line[LINE_SENSOR_COUNT];
    line_sensor_read(line);

    uint8_t bits = 0;
    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        bits |= (line[i] & 1) << i;           // bit 0 = sensor 1 (leftmost)
    }

    float dist = ultrasonic_read_cm();        // blocks max ~30 ms
    float bat = battery_read_v();

    uint8_t p[10];
    p[0] = (uint8_t)mode;
    p[1] = bits;
    memcpy(&p[2], &dist, 4);
    memcpy(&p[6], &bat, 4);
    send_frame(MSG_TELEMETRY, p, sizeof(p));
}

void app_main(void)
{
    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(line_sensor_init());
    ESP_ERROR_CHECK(ultrasonic_init());
    ESP_ERROR_CHECK(battery_init());
    ESP_ERROR_CHECK(bt_link_init());

    lock = xSemaphoreCreateMutex();

    // BT stuff on core 0, same as the BT stack
    xTaskCreatePinnedToCore(bt_rx_task, "bt_rx", 4096, NULL, 10, NULL, 0);

    int tick = 0;

    // main loop: fail-safe check every 50 ms + telemetry
    while (1) {
        xSemaphoreTake(lock, portMAX_DELAY);
        bool moving = (mode == MODE_MANUAL || mode == MODE_LINE ||
                       mode == MODE_FOLLOW || mode == MODE_AVOID);
        if (moving && now_ms() - last_hb_ms > HEARTBEAT_TIMEOUT_MS) {
            motor_stop();
            mode = MODE_FAILSAFE;
            ESP_LOGW(TAG, "no heartbeat, FAILSAFE");
        }
        xSemaphoreGive(lock);

        tick++;
        if (tick >= TELEMETRY_EVERY && bt_link_connected()) {
            tick = 0;
            send_telemetry();
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
