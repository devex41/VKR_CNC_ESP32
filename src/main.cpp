/* Демо для отдельного проекта ESP-IDF: выводит положение и скорость по serial.
 * Пины - в encoder_pins.h (по умолчанию пины стенда, одна ось). */
#include <stdio.h>
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linear_encoder.h"
#include "encoder_pins.h"

static LinearEncoder s_enc[ENC_AXES];

extern "C" void app_main(void)
{
    printf("# linear_encoder demo, IDF %d.%d.%d, sampler TG%d/T%d, period %d us, axes %d\n",
           ESP_IDF_VERSION_MAJOR, ESP_IDF_VERSION_MINOR, ESP_IDF_VERSION_PATCH,
           LE_TIMER_GROUP, LE_TIMER_IDX, LE_SAMPLE_PERIOD_US, ENC_AXES);

    for (int i = 0; i < ENC_AXES; i++) {
        LinearEncoderConfig cfg;
        cfg.pin_a        = ENC_PINS[i].a;
        cfg.pin_b        = ENC_PINS[i].b;
        cfg.pcnt_unit    = ENC_PINS[i].unit;
        cfg.um_per_count = 1.0f;          /* 1000 отсчётов = 1 мм */
        const esp_err_t e = s_enc[i].begin(cfg);
        if (e != ESP_OK) {
            printf("# ERROR: ось %s (GPIO %d/%d): begin() = 0x%x\n", ENC_PINS[i].name, cfg.pin_a, cfg.pin_b, (unsigned)e);
            return;
        }
    }

    if (ENC_AXES == 1) {
        printf("# pos_um,pos_mm,speed_mm_s\n");
    } else {
        printf("#");
        for (int i = 0; i < ENC_AXES; i++) {
            printf("%s%s_um,%s_mm,%s_mm_s", i ? "," : " ", ENC_PINS[i].name, ENC_PINS[i].name, ENC_PINS[i].name);
        }
        printf("\n");
    }
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));
        for (int i = 0; i < ENC_AXES; i++) {
            const LinearEncoder::Snapshot s = s_enc[i].snapshot();
            printf("%s%.1f,%.3f,%.4f", i ? "," : "",
                   s.counts * s_enc[i].umPerCount(),
                   s_enc[i].countsToMm(s.counts),
                   s_enc[i].speedMmPerS(s));
        }
        printf("\n");
    }
}
