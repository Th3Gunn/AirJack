/*
 * AirJack TX — 24-bit / 44.1 kHz Sub-5 ms Wireless Guitar Transmitter
 * Target: ESP32-S3 + PCM1808 I2S ADC (ESP-IDF v6.1.1)
 * SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
 */

#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static const char *TAG = "AIRJACK_TX";

/* --- Hardware Pin Assignments (ESP32-S3 -> PCM1808) --- */
#define I2S_MCLK_IO GPIO_NUM_4 /* PCM1808 SCKI (256 * Fs = 11.2896 MHz) */
#define I2S_BCLK_IO GPIO_NUM_5 /* PCM1808 BCK */
#define I2S_WS_IO GPIO_NUM_6   /* PCM1808 LRCK */
#define I2S_DIN_IO GPIO_NUM_7  /* PCM1808 DOUT */

/* --- Audio & RF Framing Parameters --- */
#define SAMPLE_RATE_HZ 44100
#define BLOCK_SAMPLES 48           /* 48 samples @ 44.1 kHz = 1.09 ms/packet */
#define BYTES_PER_SAMPLE 3         /* 24-bit packed PCM */
#define AIRJACK_MAGIC 0x414A3234UL /* "AJ24" */
#define AIRJACK_WIFI_CHANNEL 1

/* RX board STA MAC (48:CA:43:9B:52:44) */
static const uint8_t s_peer_mac[ESP_NOW_ETH_ALEN] = {0x48, 0xCA, 0x43,
                                                     0x9B, 0x52, 0x44};

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint16_t seq;
  uint8_t sample_count;
  uint8_t reserved;
  uint8_t pcm24[BLOCK_SAMPLES * BYTES_PER_SAMPLE];
} airjack_packet_t;

static i2s_chan_handle_t s_rx_chan = NULL;
static volatile uint32_t s_tx_ok_count = 0;
static volatile uint32_t s_tx_err_count = 0;

static void espnow_send_cb(const esp_now_send_info_t *tx_info,
                           esp_now_send_status_t status) {
  (void)tx_info;
  if (status == ESP_NOW_SEND_SUCCESS) {
    s_tx_ok_count++;
  } else {
    s_tx_err_count++;
  }
}

static void init_wifi_espnow(void) {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  cfg.ampdu_tx_enable = 0;
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
  ESP_ERROR_CHECK(esp_wifi_set_protocol(
      WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
  ESP_ERROR_CHECK(esp_wifi_start());

  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(
      esp_wifi_set_channel(AIRJACK_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(
      48)); /* 12 dBm: strong link with low RF rail ripple */

  ESP_ERROR_CHECK(esp_now_init());
  ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));

  esp_now_peer_info_t peer = {
      .channel = AIRJACK_WIFI_CHANNEL,
      .ifidx = WIFI_IF_STA,
      .encrypt = false,
  };
  memcpy(peer.peer_addr, s_peer_mac, ESP_NOW_ETH_ALEN);
  ESP_ERROR_CHECK(esp_now_add_peer(&peer));

  esp_now_rate_config_t rate_cfg = {
      .phymode = WIFI_PHY_MODE_11G,
      .rate = WIFI_PHY_RATE_24M, /* 24 Mbps OFDM: ~76 us airtime + hardware MAC
                                    retries */
      .ersu = false,
      .dcm = false,
  };
  ESP_ERROR_CHECK(esp_now_set_peer_rate_config(s_peer_mac, &rate_cfg));
}

static void init_i2s_adc(void) {
  i2s_chan_config_t chan_cfg =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = 4;
  chan_cfg.dma_frame_num = BLOCK_SAMPLES;
  ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &s_rx_chan));

  i2s_std_config_t std_cfg = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE_HZ),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                      I2S_SLOT_MODE_STEREO),
      .gpio_cfg =
          {
              .mclk = I2S_MCLK_IO,
              .bclk = I2S_BCLK_IO,
              .ws = I2S_WS_IO,
              .dout = I2S_GPIO_UNUSED,
              .din = I2S_DIN_IO,
              .invert_flags =
                  {
                      .mclk_inv = false,
                      .bclk_inv = false,
                      .ws_inv = false,
                  },
          },
  };
  std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

  ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx_chan, &std_cfg));

  gpio_set_drive_capability(I2S_MCLK_IO, GPIO_DRIVE_CAP_0);
  gpio_set_drive_capability(I2S_BCLK_IO, GPIO_DRIVE_CAP_0);
  gpio_set_drive_capability(I2S_WS_IO, GPIO_DRIVE_CAP_0);

  ESP_ERROR_CHECK(i2s_channel_enable(s_rx_chan));
}

static void audio_tx_task(void *arg) {
  (void)arg;
  int32_t dma_stereo[BLOCK_SAMPLES * 2];
  size_t bytes_read = 0;
  uint16_t seq = 0;
  uint32_t blocks = 0;
  int32_t peak_24 = 0;
  int32_t dc_prev_x = 0;
  int32_t dc_prev_y = 0;

  airjack_packet_t pkt = {
      .magic = AIRJACK_MAGIC,
      .sample_count = BLOCK_SAMPLES,
      .reserved = 0,
  };

  ESP_LOGI(TAG, "Streaming 24-bit/%d Hz guitar audio on ch %d", SAMPLE_RATE_HZ,
           AIRJACK_WIFI_CHANNEL);

  while (1) {
    esp_err_t ret = i2s_channel_read(s_rx_chan, dma_stereo, sizeof(dma_stereo),
                                     &bytes_read, portMAX_DELAY);
    if (ret != ESP_OK || bytes_read != sizeof(dma_stereo)) {
      continue;
    }

    uint8_t *dst = pkt.pcm24;
    for (int i = 0; i < BLOCK_SAMPLES; i++) {
      int32_t raw_s24 = dma_stereo[i * 2] >> 8;

      /* 1st-order DC-blocking HPF (fc ~ 14 Hz @ 44.1 kHz, well below guitar Low
       * E2 = 82.4 Hz) */
      int32_t hp =
          raw_s24 - dc_prev_x + (int32_t)(((int64_t)dc_prev_y * 1022) >> 10);
      dc_prev_x = raw_s24;
      dc_prev_y = hp;

      if (hp > 8388607) {
        hp = 8388607;
      } else if (hp < -8388607) {
        hp = -8388607;
      }

      int32_t mag = (hp < 0) ? -hp : hp;
      if (mag > peak_24) {
        peak_24 = mag;
      }

      dst[0] = (uint8_t)(hp & 0xFF);
      dst[1] = (uint8_t)((hp >> 8) & 0xFF);
      dst[2] = (uint8_t)((hp >> 16) & 0xFF);
      dst += 3;
    }

    pkt.seq = seq++;
    esp_err_t send_ret =
        esp_now_send(s_peer_mac, (const uint8_t *)&pkt, sizeof(pkt));
    if (send_ret != ESP_OK) {
      s_tx_err_count++;
    }

    if (++blocks >= 919) {
      ESP_LOGI(TAG, "TX 1s: ok=%lu err=%lu adc_peak=%ld/8388607",
               (unsigned long)s_tx_ok_count, (unsigned long)s_tx_err_count,
               (long)peak_24);
      s_tx_ok_count = 0;
      s_tx_err_count = 0;
      peak_24 = 0;
      blocks = 0;
    }
  }
}

void app_main(void) {
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  init_wifi_espnow();
  init_i2s_adc();

  xTaskCreatePinnedToCore(audio_tx_task, "audio_tx", 4096, NULL,
                          configMAX_PRIORITIES - 2, NULL, 1);
}