#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

//Konfiguracja częstotliwości próbkowania i przypisanych PINÓW
#define MIC_SAMPLE_RATE   16000

#define MIC_PIN_BCLK      4
#define MIC_PIN_WS        5
#define MIC_PIN_DIN       6

//Funkcje w microphone.c
esp_err_t mic_init(void);
esp_err_t mic_read(int16_t *buf, size_t samples, size_t *samples_read, uint32_t timeout_ms);