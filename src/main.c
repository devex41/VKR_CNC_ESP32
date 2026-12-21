/*
 * Оптическая линейка (квадратура A/B) -> ESP32 PCNT -> положение и скорость -> UART
 *
 * ESP-IDF >= 5.0 (драйвер driver/pulse_cnt.h).
 *
 * Принцип:
 *  - PCNT аппаратно считает фронты A и B (режим x4), CPU в счёте не участвует.
 *  - Счётчик PCNT 16-битный и при достижении лимита сбрасывается в 0, поэтому
 *    раз в 1 мс задача читает его и вычисляет приращение по модулю PCNT_LIMIT.
 *    Это работает без прерываний и без гонок, пока за период опроса
 *    набегает меньше PCNT_LIMIT/2 отсчётов (у нас запас в миллионы раз).
 *  - Приращения накапливаются в int64 -> относительное положение.
 *  - Скорость считается по скользящему окну: (pos[n]-pos[n-W]) / (t[n]-t[n-W]).
 */

#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "esp_log.h"

/* ===================== НАСТРОЙКИ ===================== */
#define ENC_GPIO_A 32 /* Канал A. Поменяйте A и B местами, чтобы инвертировать направление */
#define ENC_GPIO_B 33 /* Канал B */

/* Цена одного отсчёта ПОСЛЕ декодирования x4, мкм.
 * Если "1 мкм" - это разрешение после x4 -> 1.0.
 * Если 1 мкм - это период сигнала A, то 1 отсчёт = 0.25 мкм -> 0.25. */
#define ENC_UM_PER_COUNT 1.0

#define ENC_GLITCH_NS 500         /* Аппаратный фильтр помех, макс ~12700 нс. Должен быть заметно меньше \
                                     минимального интервала между фронтами A и B на макс. скорости. */
#define ENC_USE_INTERNAL_PULLUP 0 /* 1 - включить подтяжку к 3.3 В (для выходов с открытым коллектором) */

#define SAMPLE_PERIOD_MS 1      /* Период опроса счётчика */
#define SPEED_WINDOW_SAMPLES 20 /* Окно скорости = 20 * 1 мс = 20 мс (шаг скорости ~50 мкм/с) */
#define PRINT_PERIOD_MS 20      /* Период вывода в serial (50 Гц) */

#define PCNT_LIMIT 30000 /* Пределы счётчика: +-30000 */
/* ===================================================== */

#define HIST_LEN 64 /* Степень двойки, > SPEED_WINDOW_SAMPLES */
#define HIST_MASK (HIST_LEN - 1)

_Static_assert(SPEED_WINDOW_SAMPLES < HIST_LEN, "SPEED_WINDOW_SAMPLES must be < HIST_LEN");

#if CONFIG_FREERTOS_HZ < 1000
#error "Нужен CONFIG_FREERTOS_HZ=1000 (см. sdkconfig.defaults). Удалите sdkconfig.esp32dev и пересоберите."
#endif

static const char *TAG = "enc";

typedef struct
{
    int64_t t_us;     /* время отсчёта, мкс */
    int64_t counts;   /* положение в отсчётах относительно старта */
    double speed_cps; /* скорость, отсчётов/с */
} enc_state_t;

static enc_state_t s_state;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static pcnt_unit_handle_t s_unit;

static void encoder_init(void)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = PCNT_LIMIT,
        .low_limit = -PCNT_LIMIT,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &s_unit));

    pcnt_glitch_filter_config_t filter_cfg = {.max_glitch_ns = ENC_GLITCH_NS};
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(s_unit, &filter_cfg));

    /* Два канала PCNT: у каждого фронт - один сигнал, уровень - другой => декодирование x4 */
    pcnt_channel_handle_t chan_a, chan_b;
    pcnt_chan_config_t chan_a_cfg = {.edge_gpio_num = ENC_GPIO_A, .level_gpio_num = ENC_GPIO_B};
    pcnt_chan_config_t chan_b_cfg = {.edge_gpio_num = ENC_GPIO_B, .level_gpio_num = ENC_GPIO_A};
    ESP_ERROR_CHECK(pcnt_new_channel(s_unit, &chan_a_cfg, &chan_a));
    ESP_ERROR_CHECK(pcnt_new_channel(s_unit, &chan_b_cfg, &chan_b));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_a,
                                                 PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_a,
                                                  PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan_b,
                                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan_b,
                                                  PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

#if ENC_USE_INTERNAL_PULLUP
    gpio_set_pull_mode(ENC_GPIO_A, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(ENC_GPIO_B, GPIO_PULLUP_ONLY);
#endif

    ESP_ERROR_CHECK(pcnt_unit_enable(s_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(s_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(s_unit));
}

static void sample_task(void *arg)
{
    static int64_t pos_hist[HIST_LEN];
    static int64_t t_hist[HIST_LEN];

    int raw_prev = 0;
    ESP_ERROR_CHECK(pcnt_unit_get_count(s_unit, &raw_prev));

    int64_t pos = 0;
    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < HIST_LEN; i++)
    {
        pos_hist[i] = 0;
        t_hist[i] = t0;
    }
    uint32_t n = 0;

    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

        int64_t t = esp_timer_get_time();
        int raw;
        ESP_ERROR_CHECK(pcnt_unit_get_count(s_unit, &raw));

        /* Приращение по модулю PCNT_LIMIT (счётчик сбрасывается в 0 на пределах) */
        int d = raw - raw_prev;
        raw_prev = raw;
        if (d > PCNT_LIMIT / 2)
            d -= PCNT_LIMIT;
        else if (d < -PCNT_LIMIT / 2)
            d += PCNT_LIMIT;
        pos += d;

        n++;
        pos_hist[n & HIST_MASK] = pos;
        t_hist[n & HIST_MASK] = t;

        uint32_t old = (n - SPEED_WINDOW_SAMPLES) & HIST_MASK;
        double dt = (double)(t - t_hist[old]) * 1e-6;
        double v = (dt > 0.0) ? (double)(pos - pos_hist[old]) / dt : 0.0;

        portENTER_CRITICAL(&s_lock);
        s_state.t_us = t;
        s_state.counts = pos;
        s_state.speed_cps = v;
        portEXIT_CRITICAL(&s_lock);
    }
}

void app_main(void)
{
    encoder_init();
    ESP_LOGI(TAG, "PCNT started: A=GPIO%d B=GPIO%d, %.3f um/count", ENC_GPIO_A, ENC_GPIO_B, ENC_UM_PER_COUNT);

    xTaskCreatePinnedToCore(sample_task, "enc_sample", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 1);

    printf("# pos_um,pos_mm,speed_mm_s\n");
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(PRINT_PERIOD_MS));

        enc_state_t s;
        portENTER_CRITICAL(&s_lock);
        s = s_state;
        portEXIT_CRITICAL(&s_lock);

        double pos_um = (double)s.counts * ENC_UM_PER_COUNT;
        printf("%.1f,%.3f,%.4f\n",
               pos_um,
               pos_um / 1000.0,
               s.speed_cps * ENC_UM_PER_COUNT / 1000.0);
    }
}