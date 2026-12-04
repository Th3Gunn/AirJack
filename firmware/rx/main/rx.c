/*
 * AirJack RX — 24-bit / 44.1 kHz Sub-5 ms Wireless Guitar Receiver
 * Target: ESP32-S3 + PCM5102A I2S DAC (ESP-IDF v6.1.1)
 * SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"

static const char *TAG = "AIRJACK_RX";

/* --- Hardware Pin Assignments (ESP32-S3 -> PCM5102A) --- */
#define I2S_BCLK_IO             GPIO_NUM_5   /* PCM5102A BCK */
#define I2S_WS_IO               GPIO_NUM_6   /* PCM5102A LCK */
#define I2S_DOUT_IO             GPIO_NUM_7   /* PCM5102A DIN */

/* --- Audio & RF Framing Parameters --- */
#define SAMPLE_RATE_HZ          44100
#define BLOCK_SAMPLES           48           /* 1.09 ms per block */
#define BYTES_PER_SAMPLE        3
#define AIRJACK_MAGIC           0x414A3234UL /* "AJ24" */
#define AIRJACK_WIFI_CHANNEL    1

#define RING_BLOCKS             8
#define RING_MASK               (RING_BLOCKS - 1)
#define TARGET_JITTER_BLOCKS    3            /* 3 * 1.09 ms = 3.27 ms jitter cushion */

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t seq;
    uint8_t  sample_count;
    uint8_t  reserved;
    uint8_t  pcm24[BLOCK_SAMPLES * BYTES_PER_SAMPLE];
} airjack_packet_t;

typedef struct {
    int32_t samples[BLOCK_SAMPLES]; /* Sign-extended 24-bit in bits [31:8] */
} audio_block_t;

static audio_block_t s_ring[RING_BLOCKS];
static volatile uint32_t s_write_idx    = 0;
static volatile uint32_t s_read_idx     = 0;
static volatile uint32_t s_rx_pkts      = 0;
static volatile uint32_t s_dropped_pkts = 0;

static i2s_chan_handle_t s_tx_chan = NULL;

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    (void)recv_info;
    if (len != (int)sizeof(airjack_packet_t)) {
        return;
    }

    const airjack_packet_t *pkt = (const airjack_packet_t *)data;
    if (pkt->magic != AIRJACK_MAGIC || pkt->sample_count != BLOCK_SAMPLES) {
        return;
    }

    s_rx_pkts++;

    uint32_t w = s_write_idx;
    uint32_t r = s_read_idx;

    if ((w - r) >= RING_BLOCKS) {
        s_read_idx = r + 1;
        s_dropped_pkts++;
    }

    audio_block_t *slot = &s_ring[w & RING_MASK];
    const uint8_t *src = pkt->pcm24;
    for (int i = 0; i < BLOCK_SAMPLES; i++) {
        int32_t sample = ((int32_t)src[0] << 8)
                       | ((int32_t)src[1] << 16)
                       | ((int32_t)(int8_t)src[2] << 24);
        slot->samples[i] = sample;
        src += 3;
    }

    __atomic_thread_fence(__ATOMIC_RELEASE);
    s_write_idx = w + 1;
}

static void init_wifi_espnow(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.ampdu_rx_enable = 0;
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(AIRJACK_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));

    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, mac));
    ESP_LOGI(TAG, "RX STA MAC: %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
}

static void init_i2s_dac(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = 4;
    chan_cfg.dma_frame_num = BLOCK_SAMPLES;
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &s_tx_chan, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_BCLK_IO,
            .ws   = I2S_WS_IO,
            .dout = I2S_DOUT_IO,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx_chan, &std_cfg));

    gpio_set_drive_capability(I2S_BCLK_IO, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability(I2S_WS_IO,   GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability(I2S_DOUT_IO, GPIO_DRIVE_CAP_0);

    ESP_ERROR_CHECK(i2s_channel_enable(s_tx_chan));
}

static void audio_rx_task(void *arg)
{
    (void)arg;
    int32_t dma_stereo[BLOCK_SAMPLES * 2];
    size_t bytes_written = 0;
    bool primed = false;
    uint32_t blocks = 0;
    int32_t peak_24 = 0;
    int32_t last_sample = 0;

    ESP_LOGI(TAG, "Listening for AirJack stream on ch %d", AIRJACK_WIFI_CHANNEL);

    while (1) {
        uint32_t w = s_write_idx;
        uint32_t r = s_read_idx;
        uint32_t avail = w - r;

        if (!primed) {
            if (avail < TARGET_JITTER_BLOCKS) {
                memset(dma_stereo, 0, sizeof(dma_stereo));
                i2s_channel_write(s_tx_chan, dma_stereo, sizeof(dma_stereo), &bytes_written, portMAX_DELAY);
                goto stats;
            }
            primed = true;
        }

        if (avail == 0) {
            for (int i = 0; i < BLOCK_SAMPLES; i++) {
                last_sample = (last_sample * 7) >> 3;
                dma_stereo[i * 2]     = last_sample;
                dma_stereo[i * 2 + 1] = last_sample;
            }
        } else {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            const audio_block_t *blk = &s_ring[r & RING_MASK];

            for (int i = 0; i < BLOCK_SAMPLES; i++) {
                int32_t s = blk->samples[i];
                int32_t s24 = s >> 8;
                int32_t mag = (s24 < 0) ? -s24 : s24;
                if (mag > peak_24) {
                    peak_24 = mag;
                }
                dma_stereo[i * 2]     = s;
                dma_stereo[i * 2 + 1] = s;
                last_sample = s;
            }
            s_read_idx = r + 1;
        }

        i2s_channel_write(s_tx_chan, dma_stereo, sizeof(dma_stereo), &bytes_written, portMAX_DELAY);

stats:
        if (++blocks >= 919) {
            ESP_LOGI(TAG, "RX 1s: pkts=%lu drop=%lu ring=%lu dac_peak=%ld/8388607",
                     (unsigned long)s_rx_pkts,
                     (unsigned long)s_dropped_pkts,
                     (unsigned long)(s_write_idx - s_read_idx),
                     (long)peak_24);
            s_rx_pkts = 0;
            s_dropped_pkts = 0;
            peak_24 = 0;
            blocks = 0;
        }
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    init_wifi_espnow();
    init_i2s_dac();

    xTaskCreatePinnedToCore(audio_rx_task, "audio_rx", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 1);
}