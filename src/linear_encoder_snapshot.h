#pragma once
/*
 * Атомарный снимок состояния энкодера без блокировок (один писатель - прерывание сэмплера,
 * читатели - любой контекст, в том числе прерывание шагов FluidNC более высокого приоритета).
 *
 * Почему не spinlock (portENTER_CRITICAL): он на Xtensa маскирует прерывания до уровня 3,
 * то есть задерживал бы шаговое прерывание FluidNC (уровень 3). Здесь читатель никогда не ждёт
 * писателя, а писатель никогда не ждёт читателя.
 *
 * Схема: два слота + слово pub (бит 0 = индекс опубликованного слота, биты 31..1 = поколение).
 *  - писатель пишет в НЕопубликованный слот, затем одним 32-битным store меняет pub;
 *  - читатель читает pub, копирует опубликованный слот, читает pub ещё раз; если pub изменился,
 *    повторяет (писатель мог начать писать в слот, который читали).
 *  - читатель в прерывании, вытеснившем писателя на том же ядре: писатель заморожен, pub не меняется,
 *    опубликованный слот цел -> первая же попытка успешна, ожидания нет.
 *
 * Без зависимостей от ESP-IDF: тестируется на ПК (tools/host_snapshot_test.cpp).
 */
#include <stdint.h>
#include "linear_encoder_tracker.h"   /* LE_FORCE_INLINE */

#ifndef LE_BARRIER
#define LE_BARRIER() __sync_synchronize()   /* на Xtensa даёт memw */
#endif

struct LeSnapBox {
    struct Copy {
        int32_t  counts;
        int32_t  d_win;
        uint32_t dt_win;
        uint32_t t_us;
    };

    volatile int32_t  counts[2];
    volatile int32_t  d_win[2];
    volatile uint32_t dt_win[2];
    volatile uint32_t t_us[2];
    volatile uint32_t pub;

    void init(int32_t c, int32_t d, uint32_t dt, uint32_t t)
    {
        for (int i = 0; i < 2; i++) { counts[i] = c; d_win[i] = d; dt_win[i] = dt; t_us[i] = t; }
        pub = 0;
    }

    /* Только из одного места (прерывание сэмплера). */
    LE_FORCE_INLINE void publish(int32_t c, int32_t d, uint32_t dt, uint32_t t)
    {
        const uint32_t p = pub;
        const uint32_t w = (p & 1u) ^ 1u;
        counts[w] = c; d_win[w] = d; dt_win[w] = dt; t_us[w] = t;
        LE_BARRIER();
        pub = (((p >> 1) + 1u) << 1) | w;
    }

    /* Из любого контекста, не блокируется. 8 попыток - с большим запасом: копирование ~20 нс, период записи >= 100 мкс. */
    LE_FORCE_INLINE Copy read() const
    {
        Copy s;
        uint32_t p1, p2;
        int tries = 0;
        do {
            p1 = pub;
            LE_BARRIER();
            const uint32_t i = p1 & 1u;
            s.counts = counts[i]; s.d_win = d_win[i]; s.dt_win = dt_win[i]; s.t_us = t_us[i];
            LE_BARRIER();
            p2 = pub;
        } while (p1 != p2 && ++tries < 8);
        return s;
    }
};
