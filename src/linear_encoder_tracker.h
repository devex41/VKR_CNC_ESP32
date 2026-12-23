#pragma once
/*
 * Чистый алгоритм без зависимостей от ESP-IDF/Arduino (можно тестировать на ПК).
 *
 * Вход:  значение счётчика PCNT (который на пределах +-limit сбрасывается в 0) и метка времени
 *        в мкс (uint32, переполнение безопасно).
 * Выход: положение в отсчётах (int32, переполнение безопасно) и приращение положения/времени
 *        за окно скорости. Окно задано ВРЕМЕНЕМ, поэтому не зависит от периода опроса и его дрожания.
 *
 * Условие корректности: между двумя вызовами update() (и между update() и peek()) положение
 * не должно измениться больше, чем на limit/2 отсчётов.
 */
#include <stdint.h>

#define LE_HIST_LEN  64                  /* степень двойки */
#define LE_HIST_MASK (LE_HIST_LEN - 1)
#define LE_WIN_STEPS 32                  /* на сколько шагов истории делится окно скорости */

struct EncoderTracker {
    int32_t  limit;       /* предел PCNT */
    uint32_t window_us;   /* окно скорости */
    uint32_t step_us;     /* не чаще этого пишем в историю */
    int      raw_prev;
    int32_t  pos;         /* положение, отсчётов с момента reset() */
    int32_t  d_win;       /* приращение за окно */
    uint32_t dt_win;      /* фактическая длительность этого окна, мкс */
    int32_t  max_abs_d;   /* наибольшее приращение между опросами (запас до limit/2) */
    uint32_t head, tail;  /* кольцо истории: newest и начало окна */
    int32_t  pos_hist[LE_HIST_LEN];
    uint32_t t_hist[LE_HIST_LEN];

    void reset(int raw, uint32_t t_us, int32_t pcnt_limit, uint32_t speed_window_us)
    {
        limit = pcnt_limit;
        window_us = speed_window_us;
        step_us = speed_window_us / LE_WIN_STEPS + (speed_window_us % LE_WIN_STEPS ? 1u : 0u);
        if (step_us == 0) step_us = 1;
        raw_prev = raw;
        pos = 0;
        d_win = 0;
        dt_win = 0;
        max_abs_d = 0;
        head = tail = 0;
        pos_hist[0] = 0;
        t_hist[0] = t_us;
    }

    int32_t delta(int raw) const
    {
        int32_t d = raw - raw_prev;
        const int32_t half = limit / 2;
        if (d > half)        d -= limit;
        else if (d < -half)  d += limit;
        return d;
    }

    /* Положение по свежему значению счётчика без изменения состояния. */
    int32_t peek(int raw) const { return (int32_t)((uint32_t)pos + (uint32_t)delta(raw)); }

    void update(int raw, uint32_t t_us)
    {
        const int32_t d = delta(raw);
        raw_prev = raw;
        pos = (int32_t)((uint32_t)pos + (uint32_t)d);

        const int32_t ad = d < 0 ? -d : d;
        if (ad > max_abs_d) max_abs_d = ad;

        if (t_us - t_hist[head] >= step_us) {
            head = (head + 1) & LE_HIST_MASK;
            pos_hist[head] = pos;
            t_hist[head] = t_us;
            if (head == tail) tail = (tail + 1) & LE_HIST_MASK;
        }
        /* tail - самая новая запись, которой уже не меньше window_us */
        while (tail != head) {
            const uint32_t next = (tail + 1) & LE_HIST_MASK;
            if (next == head || t_us - t_hist[next] < window_us) break;
            tail = next;
        }
        d_win  = (int32_t)((uint32_t)pos - (uint32_t)pos_hist[tail]);
        dt_win = t_us - t_hist[tail];
    }
};
