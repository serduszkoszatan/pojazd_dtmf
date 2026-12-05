#pragma once

#include <stdint.h>
#include "esp_err.h"

#define MOTOR_PIN_IN1   10
#define MOTOR_PIN_IN2   11
#define MOTOR_PIN_IN3   12
#define MOTOR_PIN_IN4   13
#define MOTOR_PIN_ENA   14
#define MOTOR_PIN_ENB   15

#define MOTOR_DEFAULT_SPEED 100  /* procent wypełnienia PWM */
#define MOTOR_TRIM_A_PCT      85   /* silnik A (OUT1/OUT2, lewy), zmniejszany, bo jest szybszy */
#define MOTOR_TRIM_B_PCT     100   /* silnik B (OUT3/OUT4, prawy), zawsze na maksimum */

typedef enum {
    MOTOR_STOP,
    MOTOR_FORWARD,
    MOTOR_BACKWARD,
    MOTOR_LEFT,
    MOTOR_RIGHT,
} motor_cmd_t;

esp_err_t motor_init(void);
void motor_set(motor_cmd_t cmd);
void motor_set_speed(uint8_t percent);