/* Демо для отдельного проекта ESP-IDF: выводит положение и скорость по serial. */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linear_encoder.h"

#define ENC_GPIO_A 32
#define ENC_GPIO_B 33

static LinearEncoder s_x;

extern "C" void app_main(void)
{
    LinearEncoderConfig cfg;
    cfg.pin_a        = ENC_GPIO_A;
    cfg.pin_b        = ENC_GPIO_B;
    cfg.um_per_count = 1.0f;          /* 1000 отсчётов = 1 мм */
    ESP_ERROR_CHECK(s_x.begin(cfg));

    printf("# pos_um,pos_mm,speed_mm_s\n");
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));
        const LinearEncoder::Snapshot s = s_x.snapshot();
        printf("%.1f,%.3f,%.4f\n",
               s.counts * s_x.umPerCount(),
               s_x.countsToMm(s.counts),
               s_x.speedMmPerS(s));
    }
}
