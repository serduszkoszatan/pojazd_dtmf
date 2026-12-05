//Dodać ten plik do CMakeList.txt wraz ze ścieżką z main jako folderem roboczym

//================================================
// READ ME
//================================================

//================================================
// INCLUDES
//================================================

// Standardowe biblioteki ESP-IDF
#include "freertos/FreeRTOS.h"  //Podstawowe biblioteki 
#include "freertos/task.h"      //Podstawowe biblioteki
#include "driver/gpio.h"  //Biblioteka do obsługi GPIO
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_log.h"

// Standardowe biblioteki C

// Własne include
#include "motor.h"

//================================================
// DEFINITIONS
//================================================

#define PWM_FREQ_HZ   10000   /* powyżej pasma DTMF (do 1633 Hz) */
#define PWM_RES       LEDC_TIMER_8_BIT
#define PWM_MAX       255

//================================================
// STATIC VARIABLES
//================================================

static const char *TAG = "motor";
static uint8_t s_speed = MOTOR_DEFAULT_SPEED;
static motor_cmd_t s_cmd = MOTOR_STOP;

//================================================
// INITIALIZATION FUNCTIONS
//================================================

static void drive(int a_dir, int b_dir);

esp_err_t motor_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << MOTOR_PIN_IN1) | (1ULL << MOTOR_PIN_IN2) |
                        (1ULL << MOTOR_PIN_IN3) | (1ULL << MOTOR_PIN_IN4),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio");

    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "timer");

    const int en_pins[2] = { MOTOR_PIN_ENA, MOTOR_PIN_ENB };
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t ch = {
            .gpio_num = en_pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)(LEDC_CHANNEL_0 + i),
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&ch), TAG, "channel");
    }

    drive(0, 0);
    ESP_LOGI(TAG, "silniki gotowe");
    return ESP_OK;
}


//================================================
// MAIN FUNCTIONS
//================================================

/* dir: +1 do przodu, -1 do tyłu, 0 stop */
static void drive(int a_dir, int b_dir)
{
 gpio_set_level(MOTOR_PIN_IN1, a_dir > 0);
    gpio_set_level(MOTOR_PIN_IN2, a_dir < 0);
    gpio_set_level(MOTOR_PIN_IN3, b_dir > 0);
    gpio_set_level(MOTOR_PIN_IN4, b_dir < 0);

    uint32_t duty_a = (uint32_t)s_speed * MOTOR_TRIM_A_PCT * PWM_MAX / 10000;
    uint32_t duty_b = (uint32_t)s_speed * MOTOR_TRIM_B_PCT * PWM_MAX / 10000;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, a_dir ? duty_a : 0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, b_dir ? duty_b : 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

void motor_set_speed(uint8_t percent)
{
    if (percent > 100) percent = 100;
    s_speed = percent;
    motor_set(s_cmd);   /* zastosuj od razu do bieżącego ruchu */
}

void motor_set(motor_cmd_t cmd)
{
    s_cmd = cmd;
    switch (cmd) {
        case MOTOR_FORWARD:  drive(+1, +1); break;
        case MOTOR_BACKWARD: drive(-1, -1); break;
        case MOTOR_LEFT:     drive(-1, +1); break;   /* obrót w miejscu */
        case MOTOR_RIGHT:    drive(+1, -1); break;
        default:             drive(0, 0);   break;
    }
}
