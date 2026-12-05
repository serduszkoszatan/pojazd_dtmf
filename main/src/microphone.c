#include "microphone.h"
#include "driver/i2s_std.h"
#include "esp_check.h"
#include "esp_log.h"

#define MIC_READ_BUFOR 256

static const char *TAG = "mic";
static i2s_chan_handle_t s_rx_chan;

esp_err_t mic_init(void)
{
/*
Konfiguracja kanału:
I2S_NUM_AUTO oznacza, że sterownik sam wybierze wolny kontroler I2S
I2S_ROLE_MASTER znaczy, że ESP generuje zegary (BCLK i WS)
Dane z I2S trafiają do pamięci przez DMA
*/
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = 6;
    chan_cfg.dma_frame_num = 256;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, NULL, &s_rx_chan), TAG, "new channel");

/*
Konfiguracja trybu standardowego I2S
*/
    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_PIN_BCLK,
            .ws   = MIC_PIN_WS,
            .dout = I2S_GPIO_UNUSED,
            .din  = MIC_PIN_DIN,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;   /* L/R -> GND */

    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_rx_chan, &std_cfg), TAG, "init std");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_rx_chan), TAG, "enable");
    ESP_LOGI(TAG, "I2S OK, %d Hz", MIC_SAMPLE_RATE);
    return ESP_OK;
}

esp_err_t mic_read(int16_t *buf, size_t samples, size_t *samples_read, uint32_t timeout_ms)
{
    static int32_t raw[MIC_READ_BUFOR]; //Tymczasowy bufor na surowe 32-bitowe próbki.
    size_t done = 0;                    //Zlicza, ile próbek już mamy

    while (done < samples) {
        size_t want = samples - done;
        if (want > MIC_READ_BUFOR) want = MIC_READ_BUFOR;

        size_t bytes = 0;
//Właściwy odczyt. i2s_channel_read blokuje zadanie, aż dostanie żądaną liczbę bajtów
        esp_err_t err = i2s_channel_read(s_rx_chan, raw, want * sizeof(int32_t), &bytes, timeout_ms);
        if (err != ESP_OK) {
            if (samples_read) *samples_read = done;
            return err;
        }

        size_t got = bytes / sizeof(int32_t);
        for (size_t i = 0; i < got; i++) {
//INMP441: 24 bity w górnej części słowa 32-bit -> bierzemy górne 16 
            buf[done + i] = (int16_t)(raw[i] >> 16);
        }
        done += got;
    }

    if (samples_read) *samples_read = done;
    return ESP_OK;
}