/*
 * Smart Environmental Data Logger - ESP32-C3 + ESP RainMaker
 * EGB 4143 Real-Time Embedded Systems
 *
 * Task / data-flow overview (no polling delays; every task blocks on an
 * RTOS object):
 *
 *   sensor_timer --notify--> sensor_task --sensor_q--> control_task
 *   control_task --cloud_q--> cloud_task --> RainMaker (params, alerts)
 *   control_task --event bit--> oled_task
 *   button ISR   --button_q--> button_task (page toggle / Wi-Fi reset / factory reset)
 *   Wi-Fi / MQTT events --> event group (EVT_WIFI_UP / EVT_CLOUD_UP)
 *
 * Local functions (sensing, LEDs, buzzer, OLED) keep running when Wi-Fi or the
 * cloud is down. Reconnection is handled by app_network / RainMaker and is
 * reported through the event group, so it never blocks any task.
 */

#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "driver/gpio.h"

#include "ssd1306.h"
#include "dht.h"

#include "esp_rmaker_core.h"
#include "esp_rmaker_standard_types.h"
#include "esp_rmaker_standard_params.h"
#include "esp_rmaker_standard_devices.h"
#include "esp_rmaker_common_events.h"
#include "esp_rmaker_utils.h"
#include "esp_rmaker_ota.h"
#include "esp_rmaker_schedule.h"

#include "app_network.h"
#include "app_insights.h"

/* ------------------------------------------------------------------ */
/* Configuration                                                       */
/* ------------------------------------------------------------------ */

#define PIN_I2C_SDA         6
#define PIN_I2C_SCL         7
#define PIN_DHT             GPIO_NUM_20     /* needs console on USB-Serial-JTAG */
#define PIN_LED_GREEN       GPIO_NUM_4
#define PIN_LED_RED         GPIO_NUM_5
#define PIN_BUZZER          GPIO_NUM_10     /* moved off GPIO8 (strapping pin) */
#define PIN_BUTTON          GPIO_NUM_21     /* needs console on USB-Serial-JTAG */

/* 0 = button wired between GPIO and GND (internal pull-up).
 * 1 = button wired between GPIO and 3V3 (internal pull-down). */
#define BUTTON_ACTIVE_LEVEL 0

#define SENSOR_PERIOD_MS        2000
#define BEEP_HALF_PERIOD_MS     250
#define CLOUD_REPORT_MS         30000      /* periodic refresh; RainMaker MQTT budget is small */
#define ALERT_MIN_GAP_MS        (60 * 1000)      /* min spacing between push alerts */
#define ALERT_REPEAT_MS         (5 * 60 * 1000)  /* re-alert if still active */
#define REPORT_TEMP_DELTA       0.5f
#define REPORT_HUM_DELTA        2.0f
#define BUTTON_DEBOUNCE_MS      30
#define BUTTON_WIFI_RESET_MS    3000    /* hold 3 s, release -> Wi-Fi reset */
#define BUTTON_FACTORY_RESET_MS 10000   /* keep holding 10 s -> factory reset */

#define TEMP_HYSTERESIS         1.0f
#define HUM_HYSTERESIS          2.0f

#define EVT_WIFI_UP             BIT0
#define EVT_CLOUD_UP            BIT1
#define EVT_DISPLAY_REFRESH     BIT2

#define PARAM_TEMP_LIMIT        "Temp Limit"
#define PARAM_HUM_LIMIT         "Humidity Limit"
#define PARAM_TEMP_OFFSET       "Temp Offset"

static const char *TAG = "ENV_LOGGER";

/* ------------------------------------------------------------------ */
/* Types and shared state                                              */
/* ------------------------------------------------------------------ */

typedef struct {
    float temperature;
    float humidity;
    bool  valid;
} sensor_msg_t;

typedef struct {
    float temperature;
    float humidity;
    bool  alert;
    bool  alert_temp;
    bool  alert_hum;
    bool  sensor_ok;
} cloud_msg_t;

typedef struct {
    float temp_limit;
    float hum_limit;
    float temp_offset;
    bool  alarm_armed;
} settings_t;

typedef struct {
    float temperature;
    float humidity;
    bool  alert;
    bool  sensor_ok;
} display_state_t;

typedef struct {
    TickType_t tick;
    int        level;
} button_evt_t;

static SemaphoreHandle_t g_lock;            /* protects g_settings, g_disp */
static settings_t        g_settings = { 35.0f, 80.0f, 0.0f, true };
static display_state_t   g_disp;

static QueueHandle_t      sensor_q;
static QueueHandle_t      cloud_q;
static QueueHandle_t      button_q;
static EventGroupHandle_t g_events;
static TaskHandle_t       sensor_task_handle;
static volatile uint8_t   g_oled_page;

static SSD1306_t s_oled;

static esp_rmaker_device_t *env_device;
static esp_rmaker_device_t *alarm_device;
static esp_rmaker_param_t  *temp_param;
static esp_rmaker_param_t  *hum_param;
static esp_rmaker_param_t  *alert_param;

static void settings_get(settings_t *out)
{
    xSemaphoreTake(g_lock, portMAX_DELAY);
    *out = g_settings;
    xSemaphoreGive(g_lock);
}

/* ------------------------------------------------------------------ */
/* Network / cloud connectivity events (event driven recovery)         */
/* ------------------------------------------------------------------ */

static void net_event_handler(void *arg, esp_event_base_t base,
                              int32_t id, void *data)
{
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(g_events, EVT_WIFI_UP);
        ESP_LOGI(TAG, "Wi-Fi connected");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(g_events, EVT_WIFI_UP | EVT_CLOUD_UP);
        ESP_LOGW(TAG, "Wi-Fi lost, waiting for automatic reconnect");
    } else if (base == RMAKER_COMMON_EVENT) {
        if (id == RMAKER_MQTT_EVENT_CONNECTED) {
            xEventGroupSetBits(g_events, EVT_CLOUD_UP);
            ESP_LOGI(TAG, "RainMaker cloud connected");
        } else if (id == RMAKER_MQTT_EVENT_DISCONNECTED) {
            xEventGroupClearBits(g_events, EVT_CLOUD_UP);
            ESP_LOGW(TAG, "RainMaker cloud disconnected");
        }
    }
    xEventGroupSetBits(g_events, EVT_DISPLAY_REFRESH);
}

/* ------------------------------------------------------------------ */
/* Sensor task: woken by a periodic software timer                     */
/* ------------------------------------------------------------------ */

static void sensor_timer_cb(TimerHandle_t t)
{
    xTaskNotifyGive(sensor_task_handle);
}

static void sensor_task(void *arg)
{
    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        settings_t s;
        settings_get(&s);

        float hum = 0.0f, temp = 0.0f;
        sensor_msg_t m = { 0 };

        if (dht_read_float_data(DHT_TYPE_DHT11, PIN_DHT, &hum, &temp) == ESP_OK) {
            m.valid       = true;
            m.temperature = temp + s.temp_offset;
            m.humidity    = hum;
            ESP_LOGI(TAG, "Temp %.1f C  Hum %.1f %%", m.temperature, m.humidity);
        } else {
            ESP_LOGW(TAG, "DHT11 read failed");
        }
        xQueueSend(sensor_q, &m, 0);
    }
}

/* ------------------------------------------------------------------ */
/* Control task: thresholds, LEDs, buzzer pattern                      */
/* ------------------------------------------------------------------ */

static void control_task(void *arg)
{
    bool  a_temp = false, a_hum = false, alert = false;
    bool  sensor_ok = false, beep = false;
    float t = 0.0f, h = 0.0f;

    while (1) {
        sensor_msg_t m;
        bool got = (xQueueReceive(sensor_q, &m,
                                  pdMS_TO_TICKS(BEEP_HALF_PERIOD_MS)) == pdTRUE);
        settings_t s;
        settings_get(&s);

        if (got) {
            sensor_ok = m.valid;
            if (m.valid) {
                t = m.temperature;
                h = m.humidity;
                a_temp = a_temp ? (t > s.temp_limit - TEMP_HYSTERESIS)
                                : (t > s.temp_limit);
                a_hum  = a_hum  ? (h > s.hum_limit - HUM_HYSTERESIS)
                                : (h > s.hum_limit);
                bool new_alert = a_temp || a_hum;
                if (new_alert != alert) {
                    ESP_LOGW(TAG, "Alert state -> %d (T=%.1f/%.1f H=%.1f/%.1f)",
                             new_alert, t, s.temp_limit, h, s.hum_limit);
                }
                alert = new_alert;
            }

            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_disp.temperature = t;
            g_disp.humidity    = h;
            g_disp.alert       = alert;
            g_disp.sensor_ok   = sensor_ok;
            xSemaphoreGive(g_lock);
            xEventGroupSetBits(g_events, EVT_DISPLAY_REFRESH);

            cloud_msg_t cm = {
                .temperature = t, .humidity = h, .alert = alert,
                .alert_temp = a_temp, .alert_hum = a_hum, .sensor_ok = sensor_ok,
            };
            if (xQueueSend(cloud_q, &cm, 0) != pdTRUE) {
                cloud_msg_t old;                 /* drop oldest, keep newest */
                xQueueReceive(cloud_q, &old, 0);
                xQueueSend(cloud_q, &cm, 0);
            }
        }

        gpio_set_level(PIN_LED_RED, alert);
        gpio_set_level(PIN_LED_GREEN, (!alert && sensor_ok));

        if (alert && s.alarm_armed) {
            beep = !beep;
            gpio_set_level(PIN_BUZZER, beep);
        } else {
            beep = false;
            gpio_set_level(PIN_BUZZER, 0);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Cloud task: RainMaker parameter updates and push notifications      */
/* ------------------------------------------------------------------ */

static void cloud_task(void *arg)
{
    bool       prev_alert    = false;
    bool       have_reported = false;
    bool       alert_sent    = false;
    float      last_t        = 0.0f;
    float      last_h        = 0.0f;
    bool       last_a        = false;
    TickType_t last_report   = 0;
    TickType_t last_alert    = 0;

    while (1) {
        cloud_msg_t m;
        xQueueReceive(cloud_q, &m, portMAX_DELAY);
        xEventGroupWaitBits(g_events, EVT_CLOUD_UP, pdFALSE, pdTRUE, portMAX_DELAY);

        if (!m.sensor_ok) {
            continue;
        }

        TickType_t now = xTaskGetTickCount();
        bool alert_changed = have_reported && (m.alert != last_a);
        bool periodic = (now - last_report) >= pdMS_TO_TICKS(CLOUD_REPORT_MS);

        /* Push notification first: it has priority over routine reporting. */
        bool rising = m.alert && !prev_alert;
        bool cooled = !alert_sent || (now - last_alert) >= pdMS_TO_TICKS(ALERT_MIN_GAP_MS);
        bool repeat = m.alert && alert_sent &&
                      (now - last_alert) >= pdMS_TO_TICKS(ALERT_REPEAT_MS);
        if ((rising && cooled) || repeat) {
            char msg[96];
            if (m.alert_temp && m.alert_hum) {
                snprintf(msg, sizeof(msg),
                         "Warning! High Temperature (%.0f°C) and Humidity (%.0f%%)",
                         m.temperature, m.humidity);
            } else if (m.alert_temp) {
                snprintf(msg, sizeof(msg),
                         "Warning! High Temperature Detected: %.0f°C", m.temperature);
            } else {
                snprintf(msg, sizeof(msg),
                         "Warning! High Humidity Detected: %.0f%%", m.humidity);
            }
            esp_err_t aerr = esp_rmaker_raise_alert(msg);
            if (aerr == ESP_OK) {
                ESP_LOGW(TAG, "Push notification sent: %s", msg);
                alert_sent = true;
                last_alert = now;
            } else {
                ESP_LOGE(TAG, "esp_rmaker_raise_alert failed: %s", esp_err_to_name(aerr));
            }
        }
        prev_alert = m.alert;

        /* Routine reporting: only values that changed, plus a slow refresh. */
        if (have_reported && !alert_changed && !periodic) {
            continue;
        }

        if (!have_reported || periodic || fabsf(m.temperature - last_t) >= REPORT_TEMP_DELTA) {
            esp_rmaker_param_update_and_report(temp_param, esp_rmaker_float(m.temperature));
            last_t = m.temperature;
        }
        if (!have_reported || periodic || fabsf(m.humidity - last_h) >= REPORT_HUM_DELTA) {
            esp_rmaker_param_update_and_report(hum_param, esp_rmaker_float(m.humidity));
            last_h = m.humidity;
        }
        if (!have_reported || alert_changed || periodic) {
            esp_rmaker_param_update_and_report(alert_param, esp_rmaker_bool(m.alert));
            last_a = m.alert;
        }
        have_reported = true;
        last_report   = now;
    }
}

/* ------------------------------------------------------------------ */
/* OLED task: redraws on event or once per second                      */
/* ------------------------------------------------------------------ */

static void oled_printf(int row, const char *fmt, ...)
{
    char buf[40];
    char padded[17];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    snprintf(padded, sizeof(padded), "%-16.16s", buf);
    ssd1306_display_text(&s_oled, row, padded, 16, false);
}

static void oled_task(void *arg)
{
    while (1) {
        xEventGroupWaitBits(g_events, EVT_DISPLAY_REFRESH, pdTRUE, pdFALSE,
                            pdMS_TO_TICKS(1000));

        display_state_t d;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        d = g_disp;
        xSemaphoreGive(g_lock);

        EventBits_t bits = xEventGroupGetBits(g_events);
        bool wifi  = bits & EVT_WIFI_UP;
        bool cloud = bits & EVT_CLOUD_UP;

        if (g_oled_page == 0) {
            oled_printf(0, "Env Logger v2");
            if (d.sensor_ok) {
                oled_printf(1, "Temp: %.1f C", d.temperature);
                oled_printf(2, "Hum : %.1f %%", d.humidity);
            } else {
                oled_printf(1, "Sensor reading..");
                oled_printf(2, "(check DHT11)");
            }
            oled_printf(3, "WiFi:%s Cld:%s", wifi ? "OK" : "--", cloud ? "OK" : "--");
        } else {
            oled_printf(0, "System Status");
            oled_printf(1, d.alert ? "ALERT ACTIVE" : "Normal");
            oled_printf(2, "WiFi : %s", wifi ? "UP" : "DOWN");
            oled_printf(3, "Cloud: %s", cloud ? "UP" : "DOWN");
        }
    }
}

/* ------------------------------------------------------------------ */
/* Button: ISR -> queue -> task                                        */
/*   short press            : toggle OLED page                         */
/*   hold 3 s, then release : RainMaker Wi-Fi reset (re-provision)     */
/*   hold 10 s              : factory reset                            */
/* ------------------------------------------------------------------ */

static void IRAM_ATTR button_isr(void *arg)
{
    button_evt_t e = {
        .tick  = xTaskGetTickCountFromISR(),
        .level = gpio_get_level(PIN_BUTTON),
    };
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(button_q, &e, &woken);
    if (woken) {
        portYIELD_FROM_ISR();
    }
}

static void button_task(void *arg)
{
    bool       pressed    = false;
    TickType_t press_tick = 0;

    while (1) {
        TickType_t wait = portMAX_DELAY;
        if (pressed) {
            TickType_t held   = xTaskGetTickCount() - press_tick;
            TickType_t target = pdMS_TO_TICKS(BUTTON_FACTORY_RESET_MS);
            wait = (held >= target) ? 0 : (target - held);
        }

        button_evt_t e;
        if (xQueueReceive(button_q, &e, wait) == pdTRUE) {
            bool is_press = (e.level == BUTTON_ACTIVE_LEVEL);
            if (is_press && !pressed) {
                pressed    = true;
                press_tick = e.tick;
            } else if (!is_press && pressed) {
                pressed = false;
                TickType_t held = e.tick - press_tick;
                if (held >= pdMS_TO_TICKS(BUTTON_WIFI_RESET_MS)) {
                    ESP_LOGW(TAG, "Wi-Fi reset requested");
                    esp_rmaker_wifi_reset(0, 2);
                } else if (held >= pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS)) {
                    g_oled_page ^= 1;
                    xEventGroupSetBits(g_events, EVT_DISPLAY_REFRESH);
                }
            }
        } else if (pressed) {
            pressed = false;
            /* Only reset if the button is really still held. A missed release
             * edge or a noise glitch must never wipe the device. */
            if (gpio_get_level(PIN_BUTTON) == BUTTON_ACTIVE_LEVEL) {
                ESP_LOGW(TAG, "Factory reset requested");
                esp_rmaker_factory_reset(0, 2);
            } else {
                ESP_LOGW(TAG, "Ignored spurious long-press (button not held)");
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* RainMaker write callback (app, voice assistants, schedules)         */
/* ------------------------------------------------------------------ */

static esp_err_t write_cb(const esp_rmaker_device_t *device,
                          const esp_rmaker_param_t *param,
                          const esp_rmaker_param_val_t val,
                          void *priv_data, esp_rmaker_write_ctx_t *ctx)
{
    const char *name = esp_rmaker_param_get_name(param);

    xSemaphoreTake(g_lock, portMAX_DELAY);
    if (strcmp(name, ESP_RMAKER_DEF_POWER_NAME) == 0) {
        g_settings.alarm_armed = val.val.b;
        ESP_LOGI(TAG, "Alarm %s", val.val.b ? "armed" : "disarmed");
    } else if (strcmp(name, PARAM_TEMP_LIMIT) == 0) {
        g_settings.temp_limit = val.val.f;
    } else if (strcmp(name, PARAM_HUM_LIMIT) == 0) {
        g_settings.hum_limit = val.val.f;
    } else if (strcmp(name, PARAM_TEMP_OFFSET) == 0) {
        g_settings.temp_offset = val.val.f;
    }
    xSemaphoreGive(g_lock);

    return esp_rmaker_param_update(param, val);
}

static void add_setting(esp_rmaker_device_t *dev, const char *name,
                        float def, float min, float max, float step)
{
    esp_rmaker_param_t *p = esp_rmaker_param_create(
        name, "custom.param.setting", esp_rmaker_float(def),
        PROP_FLAG_READ | PROP_FLAG_WRITE | PROP_FLAG_PERSIST);
    esp_rmaker_param_add_ui_type(p, ESP_RMAKER_UI_SLIDER);
    esp_rmaker_param_add_bounds(p, esp_rmaker_float(min),
                                esp_rmaker_float(max), esp_rmaker_float(step));
    esp_rmaker_device_add_param(dev, p);
}

/* ------------------------------------------------------------------ */
/* Hardware init                                                       */
/* ------------------------------------------------------------------ */

static void hardware_init(void)
{
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_LED_GREEN) | (1ULL << PIN_LED_RED) |
                        (1ULL << PIN_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(PIN_LED_GREEN, 0);
    gpio_set_level(PIN_LED_RED, 0);
    gpio_set_level(PIN_BUZZER, 0);

    gpio_config_t in = {
        .pin_bit_mask = (1ULL << PIN_BUTTON),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = (BUTTON_ACTIVE_LEVEL == 0) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = (BUTTON_ACTIVE_LEVEL == 1) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BUTTON, button_isr, NULL));

    i2c_master_init(&s_oled, PIN_I2C_SDA, PIN_I2C_SCL, -1);
    ssd1306_init(&s_oled, 128, 32);
    ssd1306_clear_screen(&s_oled, false);
}

/* ------------------------------------------------------------------ */
/* app_main                                                            */
/* ------------------------------------------------------------------ */

void app_main(void)
{
    /* NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Wi-Fi / provisioning helper. This also sets up netif and Wi-Fi, so do
     * NOT call esp_netif_init() or esp_wifi_init() yourself. */
    app_network_init();

    /* Make sure a default event loop exists (harmless if it already does). */
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(ret);
    }

    /* RTOS objects */
    g_lock    = xSemaphoreCreateMutex();
    g_events  = xEventGroupCreate();
    sensor_q  = xQueueCreate(4, sizeof(sensor_msg_t));
    cloud_q   = xQueueCreate(8, sizeof(cloud_msg_t));
    button_q  = xQueueCreate(8, sizeof(button_evt_t));
    configASSERT(g_lock && g_events && sensor_q && cloud_q && button_q);

    hardware_init();

    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               net_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                               net_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(RMAKER_COMMON_EVENT, ESP_EVENT_ANY_ID,
                                               net_event_handler, NULL));

    /* RainMaker node */
    esp_rmaker_config_t rmaker_cfg = { .enable_time_sync = true };
    esp_rmaker_node_t *node = esp_rmaker_node_init(&rmaker_cfg,
                                                   "Smart Environmental Logger",
                                                   "Environment Monitor");
    if (!node) {
        ESP_LOGE(TAG, "RainMaker node init failed");
        return;
    }

    /* Temperature sensor device: Alexa / Google Home understand this type
     * ("Alexa, what is the temperature?"). */
    /* Built by hand (instead of esp_rmaker_temp_sensor_device_create) so the
     * Temperature and Humidity params can use *simple* time series. The full
     * time series variant needs a cloud backend service that may not be
     * available, which leaves the dashboard "Timeseries" tab empty. */
    env_device = esp_rmaker_device_create("Environment Monitor",
                                          ESP_RMAKER_DEVICE_TEMP_SENSOR, NULL);
    esp_rmaker_device_add_cb(env_device, write_cb, NULL);
    esp_rmaker_device_add_param(env_device,
        esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, "Environment Monitor"));

    temp_param = esp_rmaker_param_create(ESP_RMAKER_DEF_TEMPERATURE_NAME,
                                         ESP_RMAKER_PARAM_TEMPERATURE,
                                         esp_rmaker_float(0),
                                         PROP_FLAG_READ | PROP_FLAG_SIMPLE_TIME_SERIES);
    esp_rmaker_param_add_ui_type(temp_param, ESP_RMAKER_UI_TEXT);
    esp_rmaker_device_add_param(env_device, temp_param);
    esp_rmaker_device_assign_primary_param(env_device, temp_param);

    hum_param = esp_rmaker_param_create("Humidity", "custom.param.humidity",
                                        esp_rmaker_float(0),
                                        PROP_FLAG_READ | PROP_FLAG_SIMPLE_TIME_SERIES);
    esp_rmaker_param_add_ui_type(hum_param, ESP_RMAKER_UI_TEXT);
    esp_rmaker_device_add_param(env_device, hum_param);

    alert_param = esp_rmaker_param_create("Alert", "custom.param.alert",
                                          esp_rmaker_bool(false), PROP_FLAG_READ);
    esp_rmaker_param_add_ui_type(alert_param, ESP_RMAKER_UI_TEXT);
    esp_rmaker_device_add_param(env_device, alert_param);

    add_setting(env_device, PARAM_TEMP_LIMIT,  g_settings.temp_limit, 20, 60, 1);
    add_setting(env_device, PARAM_HUM_LIMIT,   g_settings.hum_limit,  30, 100, 1);
    add_setting(env_device, PARAM_TEMP_OFFSET, g_settings.temp_offset, -10, 10, 0.5f);
    esp_rmaker_node_add_device(node, env_device);

    /* Switch device: arms/disarms the buzzer ("Alexa, turn off the alarm"). */
    alarm_device = esp_rmaker_switch_device_create("Alarm", NULL, g_settings.alarm_armed);
    esp_rmaker_device_add_cb(alarm_device, write_cb, NULL);
    esp_rmaker_node_add_device(node, alarm_device);

    /* Services */
    esp_rmaker_ota_enable_default();
    esp_rmaker_timezone_service_enable();
    esp_rmaker_schedule_enable();
    app_insights_enable();

    /* Tasks. Started before the network so the device works offline. */
    xTaskCreate(sensor_task,  "sensor",  3072, NULL, 5, &sensor_task_handle);
    xTaskCreate(control_task, "control", 3072, NULL, 5, NULL);
    xTaskCreate(cloud_task,   "cloud",   6144, NULL, 4, NULL);
    xTaskCreate(oled_task,    "oled",    3072, NULL, 3, NULL);
    xTaskCreate(button_task,  "button",  3072, NULL, 6, NULL);

    TimerHandle_t sensor_timer = xTimerCreate("sensor_tmr",
                                              pdMS_TO_TICKS(SENSOR_PERIOD_MS),
                                              pdTRUE, NULL, sensor_timer_cb);
    configASSERT(sensor_timer);
    xTimerStart(sensor_timer, 0);
    xTaskNotifyGive(sensor_task_handle);        /* first reading right away */

    /* Cloud + Wi-Fi provisioning */
    ESP_ERROR_CHECK(esp_rmaker_start());

    ret = app_network_start(POP_TYPE_RANDOM);
    if (ret != ESP_OK) {
        /* Do not abort: sensing and alarms keep working offline. */
        ESP_LOGE(TAG, "Network start failed (%s). Hold the button 3 s to reset Wi-Fi.",
                 esp_err_to_name(ret));
    }
}
