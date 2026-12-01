#include <stdint.h>
#include "motor.h"
#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#define PWM_FREQ_HZ 20000
#define PWM_RES LEDC_TIMER_10_BIT
#define PWM_MAX 1023
#define MAX_DUTY (0.7f*PWM_MAX)
#define PWM_MODE LEDC_LOW_SPEED_MODE
#define CH_LEFT LEDC_CHANNEL_0
#define CH_RIGHT LEDC_CHANNEL_1
#define PWM_TIMER LEDC_TIMER_0

// one motor: direction pins + pwm channel, v in -1..1
static void set_one(
    int in1,
    int in2,
    ledc_channel_t ch,
    float v
)
{
    // TODO: clamp v to -1..1

    // TODO: direction from sign of v (in1/in2)

    // TODO: duty = |v| * MAX_DUTY

    // TODO: set duty + update duty
}

esp_err_t motor_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = ((1ULL << PIN_MOTOR_AIN1) | (1ULL << PIN_MOTOR_AIN2) | (1ULL << PIN_MOTOR_BIN1) | (1ULL << PIN_MOTOR_BIN2) | (1ULL << PIN_MOTOR_STBY)),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };


    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
    return err;
    }

    
    gpio_set_level(PIN_MOTOR_STBY, 0);
    ledc_timer_config_t timer_config = {
        .speed_mode = PWM_MODE,
        .duty_resolution = PWM_RES,
        .timer_num = PWM_TIMER,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
        

    };

    err = ledc_timer_config(&timer_config);
    if (err != ESP_OK) {
    return err;
    }

    ledc_channel_config_t left_channel_config = {
        .gpio_num = PIN_MOTOR_PWMA,
        .speed_mode = PWM_MODE,
        .channel = CH_LEFT,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = PWM_TIMER,
        .duty = 0,
        .hpoint = 0,
    

    };
    err = ledc_channel_config(&left_channel_config);
    if (err != ESP_OK) {
    return err;
    }

    ledc_channel_config_t right_channel_config = {
        .gpio_num = PIN_MOTOR_PWMB,
        .speed_mode = PWM_MODE,
        .channel = CH_RIGHT,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = PWM_TIMER,
        .duty = 0,
        .hpoint = 0,

    };
    err = ledc_channel_config(&right_channel_config);
    if (err != ESP_OK) {
    return err;
    }
    return ESP_OK;
}

void motor_set(
    motor_cmd_t cmd
)
{
    // TODO: STBY high

    // TODO: set_one for left and right
}

void motor_stop(
    void
)
{
    // TODO: both motors to 0

    // TODO: STBY low
}