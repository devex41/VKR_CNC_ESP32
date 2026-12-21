#pragma once
/*
 * Чистый алгоритм без зависимостей от ESP-IDF/Arduino (можно тестировать на ПК).
 *
 * Вход:  значение 16-битного счётчика PCNT (который на пределах +-limit сбрасывается в 0)
 *        и метка времени в мкс (uint32, переполнение безопасно).
 * Выход: положение в отсчётах (int32, переполнение безопасно) и приращение положения/времени
 *        за скользящее окно (для расчёта скорости).
 *
 * Условие корректности: между двумя вызовами update() положение не должно измениться
 * больше, чем на limit/2 отсчётов.
 */
#include <stdint.h>

#ifndef LE_FORCE_INLINE
#define LE_FORCE_INLINE inline __attribute__((always_inline))
#endif

#define LE_HIST_LEN  256                 /* степень двойки; окно скорости < LE_HIST_LEN выборок */
#define LE_HIST_MASK (LE_HIST_LEN - 1)

struct EncoderTracker {
    int32_t  limit;       /* предел PCNT (счётчик сбрасывается в 0 при достижении +-limit) */
    uint32_t win;         /* окно скорости, выборок */
    int      raw_prev;
    uint32_t n;
    int32_t  pos;         /* положение, отсчётов с момента reset() */
    int32_t  d_win;       /* pos[n] - pos[n-win] */
    uint32_t dt_win;      /* t[n]  - t[n-win], мкс */
    int32_t  pos_hist[LE_HIST_LEN];
    uint32_t t_hist[LE_HIST_LEN];

    void reset(int raw, uint32_t t_us, int32_t pcnt_limit, uint32_t window_samples)
    {
        limit = pcnt_limit;
        win = (window_samples < 1) ? 1u
            : (window_samples >= LE_HIST_LEN ? (uint32_t)(LE_HIST_LEN - 1) : window_samples);
        raw_prev = raw;
        n = 0;
        pos = 0;
        d_win = 0;
        dt_win = 0;
        for (int i = 0; i < LE_HIST_LEN; i++) {
            pos_hist[i] = 0;
            t_hist[i]   = t_us;
        }
    }

    /* Вызывается строго с постоянным периодом из прерывания. Только целочисленная арифметика. */
    LE_FORCE_INLINE void update(int raw, uint32_t t_us)
    {
        int d = raw - raw_prev;
        raw_prev = raw;
        const int half = limit / 2;
        if (d > half)        d -= limit;
        else if (d < -half)  d += limit;

        pos = (int32_t)((uint32_t)pos + (uint32_t)d);

        ++n;
        const uint32_t i = n & LE_HIST_MASK;
        pos_hist[i] = pos;
        t_hist[i]   = t_us;

        const uint32_t o = (n - win) & LE_HIST_MASK;
        d_win  = (int32_t)((uint32_t)pos - (uint32_t)pos_hist[o]);
        dt_win = t_us - t_hist[o];
    }
};
