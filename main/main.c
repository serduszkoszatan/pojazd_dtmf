#include <string.h>
#include <stdint.h>
#include "esp_log.h"
#include "microphone.h"
#include "dtmf.h"
#include "motor.h"

static const char *TAG = "main";

#define HIST_LEN        4   /* ile ostatnich bloków bierzemy pod uwagę */
#define VOTES_NEEDED    2   /* ile z nich musi wskazywać tę samą cyfrę */
#define RELEASE_BLOCKS  6   /* ok. 180 ms ciszy = koniec dźwięku */

/* Czas -> liczba bloków (1 blok = DTMF_BLOCK_SIZE próbek = ok. 30 ms) */
#define MS_TO_BLOCKS(ms)  ((int)((ms) * MIC_SAMPLE_RATE / 1000 / DTMF_BLOCK_SIZE))

/* ---- Tabela przycisków: cyfra -> ruch + maksymalny czas jazdy ---- */
typedef struct {
    char        digit;
    motor_cmd_t cmd;
    uint32_t    max_ms;   /* maksymalny czas jazdy; dla STOP bez znaczenia */
} key_action_t;

static const key_action_t ACTIONS[] = {
    { '5', MOTOR_FORWARD,  1000 },
    { '8', MOTOR_BACKWARD,  1000 },
    { '4', MOTOR_LEFT,      500 },
    { '6', MOTOR_RIGHT,     500 },
    { '0', MOTOR_STOP,         0 },
};

static const key_action_t *find_action(char d)
{
    for (size_t i = 0; i < sizeof(ACTIONS) / sizeof(ACTIONS[0]); i++) {
        if (ACTIONS[i].digit == d) return &ACTIONS[i];
    }
    return NULL;   /* cyfra spoza tabeli */
}
/* ------------------------------------------------------------------ */

/* Zwraca cyfrę z największą liczbą głosów w historii (0 = brak) */
static char vote_digit(const char *h, int n, int *count)
{
    char best = 0;
    int bc = 0;
    for (int i = 0; i < n; i++) {
        if (!h[i]) continue;
        int c = 0;
        for (int j = 0; j < n; j++) if (h[j] == h[i]) c++;
        if (c > bc) { bc = c; best = h[i]; }
    }
    *count = bc;
    return best;
}

void app_main(void)
{
    static int16_t block[DTMF_BLOCK_SIZE];

    ESP_ERROR_CHECK(mic_init());
    dtmf_init();
    ESP_ERROR_CHECK(motor_init());
    ESP_LOGI(TAG, "Nasluchuje DTMF...");

    char hist[HIST_LEN] = {0};
    int hpos = 0, silence = 0;
    char active = 0;

    int drive_left = 0;   /* ile bloków jazdy zostało (0 = stoi) */

    while (1) {
        size_t got = 0;
        if (mic_read(block, DTMF_BLOCK_SIZE, &got, 1000) != ESP_OK || got < DTMF_BLOCK_SIZE) {
            ESP_LOGW(TAG, "blad odczytu mikrofonu");
            motor_set(MOTOR_STOP);   /* awaria mikrofonu = stop */
            drive_left = 0;
            continue;
        }

        char d = dtmf_detect_block(block, DTMF_BLOCK_SIZE);
        hist[hpos] = d;
        hpos = (hpos + 1) % HIST_LEN;
        silence = d ? 0 : silence + 1;

        int cnt;
        char v = vote_digit(hist, HIST_LEN, &cnt);
        if (v && cnt >= VOTES_NEEDED && v != active) {
            active = v;
            ESP_LOGI(TAG, "Wykryto: %c", v);

            const key_action_t *a = find_action(v);
            if (a && a->cmd != MOTOR_STOP) {
                int blocks = MS_TO_BLOCKS(a->max_ms);
                if (blocks < 1) blocks = 1;   /* nigdy "bez limitu" */
                motor_set(a->cmd);
                drive_left = blocks;
                ESP_LOGI(TAG, "Jazda: max %lu ms", (unsigned long)a->max_ms);
            } else {
                motor_set(MOTOR_STOP);
                drive_left = 0;
            }
        }

        /* koniec dźwięku tylko logujemy; jazda trwa do upływu czasu
           albo do następnej wykrytej cyfry */
        if (active && silence >= RELEASE_BLOCKS) {
            ESP_LOGI(TAG, "Koniec dzwieku (%c)", active);
            active = 0;
            silence = 0;
            memset(hist, 0, sizeof(hist));
        }

        /* odliczanie czasu jazdy */
        if (drive_left > 0 && --drive_left == 0) {
            motor_set(MOTOR_STOP);
            ESP_LOGI(TAG, "Koniec czasu jazdy, stop");
        }
    }
}