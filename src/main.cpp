/* Демо для отдельного проекта ESP-IDF: замер нагрузки опроса, затем положение и скорость по serial. */
#include <inttypes.h>
#include <stdio.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linear_encoder.h"

#define ENC_GPIO_A 32 /* примерные пины */
#define ENC_GPIO_B 33

#define DEMO_LOAD_TEST 1 /* 0 - не мерить нагрузку при старте */

static LinearEncoder s_x;

static LinearEncoderConfig demo_config()
{
    LinearEncoderConfig cfg;
    cfg.pin_a        = ENC_GPIO_A;
    cfg.pin_b        = ENC_GPIO_B;
    cfg.um_per_count = 1.0f; /* 1000 отсчётов = 1 мм */
    return cfg;
}

static void print_stats(const char *tag)
{
    const LinearEncoderSamplerStats st = LinearEncoder::samplerStats(true);
    printf("# %s period=%" PRIu32 " dt_min/avg/max=%" PRIu32 "/%" PRIu32 "/%" PRIu32
           " late=%" PRIu32 " cb_max=%" PRIu32 " us\n",
           tag, LinearEncoder::samplePeriodUs(), st.min_dt_us, st.avg_dt_us, st.max_dt_us, st.late, st.max_cb_us);
}

#if DEMO_LOAD_TEST
/* Крутимся на том же ядре (CPU0), что и esp_timer: чем меньше успели, тем больше отнял опрос. */
static uint32_t spin_for_ms(uint32_t ms)
{
    const int64_t end = esp_timer_get_time() + (int64_t)ms * 1000;
    uint32_t n = 0;
    while (esp_timer_get_time() < end) n++;
    return n;
}

static void load_test()
{
    static LinearEncoder enc[LE_MAX_ENCODERS]; /* все на одних пинах: имитация нагрузки нескольких осей */
    static const uint32_t periods[] = {1000, 500, 250, 100}; /* по убыванию периода */
    static const int counts[] = {1, LE_MAX_ENCODERS};

    vTaskDelay(pdMS_TO_TICKS(100));
    const uint32_t base = spin_for_ms(500);
    printf("# load test: encoders, period_us -> load of CPU0\n");

    for (int n : counts) {
        for (int i = 0; i < n; i++) ESP_ERROR_CHECK(enc[i].begin(demo_config()));
        for (uint32_t p : periods) {
            ESP_ERROR_CHECK(LinearEncoder::setSamplePeriodUs(p));
            vTaskDelay(pdMS_TO_TICKS(20));
            LinearEncoder::samplerStats(true);
            const uint32_t got = spin_for_ms(500);
            const float load = 100.0f * (1.0f - (float)got / (float)base);
            printf("# load n=%d period=%" PRIu32 ": %.1f %%\n", n, p, load);
            print_stats("jitter");
            vTaskDelay(pdMS_TO_TICKS(20)); /* дать поработать idle (watchdog) */
            if (load > 35.0f) { /* ещё более короткий период может занять всё ядро */
                printf("# load too high, shorter periods skipped\n");
                break;
            }
        }
        for (int i = 0; i < n; i++) enc[i].end();
    }
    ESP_ERROR_CHECK(LinearEncoder::setSamplePeriodUs(LE_SAMPLE_PERIOD_US));
}
#endif

extern "C" void app_main(void)
{
#if DEMO_LOAD_TEST
    load_test();
#endif
    ESP_ERROR_CHECK(s_x.begin(demo_config()));

    printf("# zero is here\n");
    printf("# pos_um,pos_mm,speed_mm_s\n");
    for (uint32_t i = 1;; i++) {
        vTaskDelay(pdMS_TO_TICKS(20));
        const LinearEncoder::Snapshot s = s_x.snapshot();
        printf("%.1f,%.3f,%.4f\n",
               s.counts * s_x.umPerCount(),
               s_x.countsToMm(s.counts),
               s_x.speedMmPerS(s));
        if (i % 250 == 0) { /* примерно раз в 5 с */
            print_stats("stat");
            printf("# max_step=%" PRId32 " counts (lost if >= %d)\n", s_x.maxStepCounts(), LE_PCNT_LIMIT / 2);
        }
    }
}
