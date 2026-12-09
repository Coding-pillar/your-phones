
/*
 * A2DP sink ("hed-fone") with I2S output and 3 buttons, ESP-IDF version.
 * Ported from an Arduino sketch that used pschatzmann's ESP32-A2DP + AudioTools.
 *
 * Written from memory of the ESP-IDF a2dp_sink example. If something fails to
 * compile on your IDF version, diff against:
 *   examples/bluetooth/bluedroid/classic_bt/a2dp_sink_stream
 */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
 
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
 
#include "esp_log.h"
#include "esp_check.h"
#include "nvs_flash.h"
 
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
 
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "es8389_codec.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
 
static const char *TAG = "hed-fone";
 
/* -------------------------------- S31 pins ----------------------------------- */
#define BTN_PLAY_PAUSE   GPIO_NUM_13   /* your button 1 */
#define BTN_PLAY         GPIO_NUM_12   /* your button 2 */
#define BTN_NEXT         GPIO_NUM_9  /* your button 3 */
 
#define I2C_SDA_PIN      GPIO_NUM_0
#define I2C_SCL_PIN      GPIO_NUM_1
#define I2S_MCLK_PIN     GPIO_NUM_2
#define I2S_BCLK_PIN     GPIO_NUM_3
#define I2S_WS_PIN       GPIO_NUM_4
#define I2S_DOUT_PIN     GPIO_NUM_5
#define PA_CTRL_PIN      GPIO_NUM_7
/* ------------------------------------------------------------------------------ */
 
/* ------------------------------ I2S output ----------------------------------- */
static i2s_chan_handle_t s_tx;
static i2c_master_bus_handle_t s_i2c_bus;
static esp_codec_dev_handle_t s_codec;
static uint32_t s_codec_rate;
static uint32_t s_audio_packets;
 
static void i2s_init(uint32_t rate)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;                       /* send silence on underrun */
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &s_tx, NULL));
 
    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(rate),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_MCLK_PIN,
            .bclk = I2S_BCLK_PIN,
            .ws   = I2S_WS_PIN,
            .dout = I2S_DOUT_PIN,
            .din  = I2S_GPIO_UNUSED,
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_tx));
}
 
static esp_err_t codec_open(uint32_t rate)
{
    if (s_codec_rate == rate) return ESP_OK;
 
    if (s_codec_rate != 0 && esp_codec_dev_close(s_codec) != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "ES8389 close failed before rate change");
        return ESP_FAIL;
    }
 
    esp_codec_dev_sample_info_t sample = {
        .bits_per_sample = 16,
        .channel = 2,
        .channel_mask = 0x03,
        .sample_rate = rate,
        .mclk_multiple = 256,
    };
    if (esp_codec_dev_open(s_codec, &sample) != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "ES8389 open failed at %lu Hz", (unsigned long)rate);
        s_codec_rate = 0;
        return ESP_FAIL;
    }
 
    s_codec_rate = rate;
    ESP_LOGI(TAG, "ES8389 opened at %lu Hz", (unsigned long)rate);
    return ESP_OK;
}
 
/* Amp + codec only live while audio is playing; silent (no hiss) otherwise. */
static void audio_output(bool on)
{
    if (s_codec == NULL) return;
    if (on) {
        esp_codec_dev_set_out_mute(s_codec, false);
        gpio_set_level(PA_CTRL_PIN, 1);
    } else {
        esp_codec_dev_set_out_mute(s_codec, true);   /* mute first to avoid a pop */
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(PA_CTRL_PIN, 0);
    }
}
 
static esp_err_t audio_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus), TAG, "I2C bus init failed");
 
    esp_err_t err = i2c_master_probe(s_i2c_bus, 0x10, 100);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ES8389 not found at 0x10: %s", esp_err_to_name(err));
        return err;
    }
 
    audio_codec_i2c_cfg_t ctrl_cfg = {
        .addr = ES8389_CODEC_DEFAULT_ADDR,
        .bus_handle = s_i2c_bus,
        .clock_speed_hz = 400000,
    };
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&ctrl_cfg);
    ESP_RETURN_ON_FALSE(ctrl_if != NULL, ESP_ERR_NO_MEM, TAG, "I2C control interface creation failed");
 
    audio_codec_i2s_cfg_t data_cfg = {
        .port = I2S_NUM_0,
        .tx_handle = s_tx,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&data_cfg);
    ESP_RETURN_ON_FALSE(data_if != NULL, ESP_ERR_NO_MEM, TAG, "I2S data interface creation failed");
 
    const audio_codec_gpio_if_t *gpio_if = audio_codec_new_gpio();
    ESP_RETURN_ON_FALSE(gpio_if != NULL, ESP_ERR_NO_MEM, TAG, "codec GPIO interface creation failed");
 
    es8389_codec_cfg_t codec_cfg = {
        .ctrl_if = ctrl_if,
        .gpio_if = gpio_if,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC,
        .pa_pin = -1,
        .pa_reverted = false,
        .master_mode = false,
        .use_mclk = true,
        .hw_gain = {
            .pa_voltage = 5.0,
            .codec_dac_voltage = 3.3,
            .pa_gain = 6.0,
        },
        .mclk_div = 256,
    };
    const audio_codec_if_t *codec_if = es8389_codec_new(&codec_cfg);
    ESP_RETURN_ON_FALSE(codec_if != NULL, ESP_ERR_NO_MEM, TAG, "ES8389 interface creation failed");
 
    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = codec_if,
        .data_if = data_if,
    };
    s_codec = esp_codec_dev_new(&dev_cfg);
    ESP_RETURN_ON_FALSE(s_codec != NULL, ESP_ERR_NO_MEM, TAG, "codec device creation failed");
    ESP_RETURN_ON_ERROR(codec_open(48000), TAG, "ES8389 initialization failed");
 
    if (esp_codec_dev_set_out_vol(s_codec, 80) != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "ES8389 output volume setup failed");
        return ESP_FAIL;
    }
 
    gpio_config_t pa_gpio = {
        .pin_bit_mask = 1ULL << PA_CTRL_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&pa_gpio), TAG, "amplifier GPIO setup failed");
    audio_output(false);                              /* boot silent; enabled when A2DP audio starts */
    return ESP_OK;
}
 
/* ------------------------------ AVRCP state ---------------------------------- */
static volatile bool s_playing = false;       /* replaces your playStat */
static uint8_t s_tl = 0;                      /* AVRCP transaction label, 0..15 */
 
static uint8_t next_tl(void) { uint8_t t = s_tl; s_tl = (s_tl + 1) & 0x0F; return t; }
 
typedef struct {
    esp_avrc_ct_cb_event_t evt;
    esp_avrc_ct_cb_param_t param;
} avrc_msg_t;
 
static QueueHandle_t s_avrc_q;
 
/* Phone -> us: play status / play position notifications are one-shot,
 * so we have to re-register after every one. */
static void register_notification(esp_avrc_rn_event_ids_t id, uint32_t param)
{
    esp_avrc_ct_send_register_notification_cmd(next_tl(), id, param);
}
 
static void avrc_task(void *arg)
{
    avrc_msg_t m;
    for (;;) {
        if (xQueueReceive(s_avrc_q, &m, portMAX_DELAY) != pdTRUE) continue;
 
        switch (m.evt) {
        case ESP_AVRC_CT_CONNECTION_STATE_EVT:
            if (m.param.conn_stat.connected) {
                ESP_LOGI(TAG, "AVRCP connected, registering for notifications");
                register_notification(ESP_AVRC_RN_PLAY_STATUS_CHANGE, 0);
                register_notification(ESP_AVRC_RN_PLAY_POS_CHANGED, 1);   /* every 1 s */
            }
            break;
 
        case ESP_AVRC_CT_CHANGE_NOTIFY_EVT: {
            esp_avrc_rn_event_ids_t id = m.param.change_ntf.event_id;
 
            if (id == ESP_AVRC_RN_PLAY_STATUS_CHANGE) {
                esp_avrc_playback_stat_t st = m.param.change_ntf.event_parameter.playback;
                switch (st) {
                case ESP_AVRC_PLAYBACK_STOPPED:  ESP_LOGI(TAG, "Stopped.");      s_playing = false; break;
                case ESP_AVRC_PLAYBACK_PLAYING:  ESP_LOGI(TAG, "Playing.");      s_playing = true;  break;
                case ESP_AVRC_PLAYBACK_PAUSED:   ESP_LOGI(TAG, "Paused.");       s_playing = false; break;
                case ESP_AVRC_PLAYBACK_FWD_SEEK: ESP_LOGI(TAG, "Forward seek."); break;
                case ESP_AVRC_PLAYBACK_REV_SEEK: ESP_LOGI(TAG, "Reverse seek."); break;
                case ESP_AVRC_PLAYBACK_ERROR:    ESP_LOGW(TAG, "Error.");        break;
                default: ESP_LOGW(TAG, "Unknown playback status %d", st);
                }
                register_notification(ESP_AVRC_RN_PLAY_STATUS_CHANGE, 0);
            } else if (id == ESP_AVRC_RN_PLAY_POS_CHANGED) {
                uint32_t ms = m.param.change_ntf.event_parameter.play_pos;
                ESP_LOGI(TAG, "Play position is %lu (%lu seconds)",
                         (unsigned long)ms, (unsigned long)((ms + 500) / 1000));
                register_notification(ESP_AVRC_RN_PLAY_POS_CHANGED, 1);
            }
            break;
        }
        default:
            break;
        }
    }
}
 
/* Runs in the Bluetooth task, so only copy the event and queue it. */
static void avrc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    avrc_msg_t m = { .evt = event };
    memcpy(&m.param, param, sizeof(m.param));
    xQueueSend(s_avrc_q, &m, 0);
}
 
/* Replacement for a2dp_sink.play() / pause() / next() */
static void send_passthrough(uint8_t cmd)
{
    esp_avrc_ct_send_passthrough_cmd(next_tl(), cmd, ESP_AVRC_PT_CMD_STATE_PRESSED);
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_avrc_ct_send_passthrough_cmd(next_tl(), cmd, ESP_AVRC_PT_CMD_STATE_RELEASED);
}
 
/* -------------------------------- A2DP --------------------------------------- */
/* Called with already-decoded PCM: 16-bit stereo at the negotiated rate. */
static void a2d_data_cb(const uint8_t *data, uint32_t len)
{
    if (s_codec == NULL || s_codec_rate == 0) return;
    int result = esp_codec_dev_write(s_codec, (void *)data, len);
    if (result != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "Audio write failed: %d", result);
        return;
    }
    if (++s_audio_packets == 1 || s_audio_packets % 500 == 0) {
        ESP_LOGI(TAG, "Audio PCM packets received: %lu", (unsigned long)s_audio_packets);
    }
}
 
static void a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        ESP_LOGI(TAG, "A2DP connection state: %d", param->conn_stat.state);
        if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            audio_output(false);
        }
        break;
 
    case ESP_A2D_AUDIO_STATE_EVT:
        ESP_LOGI(TAG, "A2DP audio state: %d", param->audio_stat.state);
        audio_output(param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
        break;
 
    case ESP_A2D_AUDIO_CFG_EVT:
        if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
            uint8_t frequency = param->audio_cfg.mcc.cie.sbc_info.samp_freq;
            uint32_t rate = (frequency & ESP_A2D_SBC_CIE_SF_48K) ? 48000 :
                            (frequency & ESP_A2D_SBC_CIE_SF_44K) ? 44100 :
                            (frequency & ESP_A2D_SBC_CIE_SF_32K) ? 32000 :
                            (frequency & ESP_A2D_SBC_CIE_SF_16K) ? 16000 : 0;
            if (rate == 0) {
                ESP_LOGE(TAG, "Unsupported SBC sample frequency mask 0x%x", frequency);
            } else if (codec_open(rate) != ESP_OK) {
                ESP_LOGE(TAG, "Could not configure audio for %lu Hz", (unsigned long)rate);
            }
        } else {
            ESP_LOGE(TAG, "Unsupported A2DP codec type %u", param->audio_cfg.mcc.type);
        }
        break;
 
    default:
        break;
    }
}
 
/* Pairing: auto-accept the numeric comparison (the library did this for you). */
static void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    if (event == ESP_BT_GAP_CFM_REQ_EVT) {
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
    }
}
 
/* -------------------------------- Buttons ------------------------------------ */
static void buttons_task(void *arg)
{
    const gpio_num_t pins[3] = { BTN_PLAY_PAUSE, BTN_PLAY, BTN_NEXT };
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << BTN_PLAY_PAUSE) | (1ULL << BTN_PLAY) | (1ULL << BTN_NEXT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io);
 
    bool was_low[3] = { false, false, false };
    for (;;) {
        for (int i = 0; i < 3; i++) {
            bool low = (gpio_get_level(pins[i]) == 0);
            if (low && !was_low[i]) {                 /* falling edge = one press */
                if (i == 0)      send_passthrough(s_playing ? ESP_AVRC_PT_CMD_PAUSE : ESP_AVRC_PT_CMD_PLAY);
                else if (i == 1) send_passthrough(ESP_AVRC_PT_CMD_PLAY);
                else             send_passthrough(ESP_AVRC_PT_CMD_FORWARD);
            }
            was_low[i] = low;
        }
        vTaskDelay(pdMS_TO_TICKS(20));                /* also acts as debounce */
    }
}
 
/* --------------------------------- main -------------------------------------- */
void app_main(void)
{
    /* NVS stores pairing keys */
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);
 
    i2s_init(48000);
    ESP_ERROR_CHECK(audio_init());
 
    /* Bluetooth controller (Classic only) + Bluedroid host */
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));
 
    esp_bluedroid_config_t bd_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bd_cfg));
    ESP_ERROR_CHECK(esp_bluedroid_enable());
 
    esp_bt_gap_register_callback(gap_cb);
    esp_bt_gap_set_device_name("hed-fone");           /* a2dp_sink.start("hed-fone") */
 
    /* AVRCP controller (play/pause/next and status from the phone) */
    s_avrc_q = xQueueCreate(8, sizeof(avrc_msg_t));
    xTaskCreate(avrc_task, "avrc", 4096, NULL, 5, NULL);
    ESP_ERROR_CHECK(esp_avrc_ct_register_callback(avrc_ct_cb));
    ESP_ERROR_CHECK(esp_avrc_ct_init());
 
    /* A2DP sink */
    ESP_ERROR_CHECK(esp_a2d_register_callback(a2d_cb));
    ESP_ERROR_CHECK(esp_a2d_sink_register_data_callback(a2d_data_cb));
    ESP_ERROR_CHECK(esp_a2d_sink_init());
 
    /* Visible and connectable so the phone can find "hed-fone" */
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
 
    xTaskCreate(buttons_task, "buttons", 4096, NULL, 4, NULL);
 
    ESP_LOGI(TAG, "Connect e.g. from your phone");
}