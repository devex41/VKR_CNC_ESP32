// Тест алгоритма на ПК:  g++ -std=c++11 -O2 -I src tools/host_tracker_test.cpp -o /tmp/t && /tmp/t
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <initializer_list>
#include "linear_encoder_tracker.h"

static const int LIMIT = 30000;

// Модель PCNT ESP32: считает +-1, при достижении предела сбрасывается в 0
struct SimPcnt {
    int c = 0;
    void step(int dir) {
        c += dir;
        if (c >= LIMIT || c <= -LIMIT) c = 0;
    }
};

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

int main()
{
    // 1) Случайное движение, смены направления, до 300 отсчётов за выборку
    {
        SimPcnt p; EncoderTracker t; int64_t truth = 0; uint32_t now = 123456;
        t.reset(p.c, now, LIMIT, 20000);
        srand(1);
        int bad = 0;
        for (long i = 0; i < 20000000; i++) {
            int steps = (rand() % 601) - 300;           // -300..+300
            int dir = steps >= 0 ? 1 : -1;
            for (int k = 0; k < abs(steps); k++) p.step(dir);
            truth += steps; now += 100;
            t.update(p.c, now);
            if ((int32_t)truth != t.pos) { bad++; }
        }
        CHECK(bad == 0, "random walk: %d mismatches", bad);
        printf("random walk 2e7 samples: mismatches=%d, final truth=%lld pos=%d\n", bad, (long long)truth, t.pos);
    }

    // 2) Предел применимости: 14999 за выборку - ок, 15001 - ломается (документированное ограничение)
    for (int rate : {14999, 15001}) {
        SimPcnt p; EncoderTracker t; int64_t truth = 0; uint32_t now = 0;
        t.reset(p.c, now, LIMIT, 1000);
        int bad = 0;
        for (int i = 0; i < 1000; i++) {
            for (int k = 0; k < rate; k++) p.step(1);
            truth += rate; now += 100; t.update(p.c, now);
            if ((int32_t)truth != t.pos) bad++;
        }
        printf("rate %d counts/sample: mismatches=%d (%s)\n", rate, bad, rate < LIMIT/2 ? "ожидается 0" : "ожидаются ошибки");
        if (rate < LIMIT/2) CHECK(bad == 0, "rate %d must work", rate);
        else CHECK(bad > 0, "rate %d should break", rate);
    }

    // 3) Скорость: 0.5 отсчёта/мкс = 500000 отсчётов/с, окно 20 мс (опрос 100 мкс)
    {
        SimPcnt p; EncoderTracker t; uint32_t now = 1000;
        t.reset(p.c, now, LIMIT, 20000);
        double err_max = 0;
        for (int i = 1; i <= 5000; i++) {
            for (int k = 0; k < 50; k++) p.step(1);     // 50 отсчётов за 100 мкс
            now += 100; t.update(p.c, now);
            if (i > 300) {
                double v = (double)t.d_win * 1e6 / (double)t.dt_win;
                err_max = fmax(err_max, fabs(v - 500000.0));
            }
        }
        printf("speed constant: max error = %.3f counts/s (of 500000)\n", err_max);
        CHECK(err_max < 1.0, "speed error too large");
    }

    // 4) Разгон/реверс: скорость меняет знак
    {
        SimPcnt p; EncoderTracker t; uint32_t now = 0;
        t.reset(p.c, now, LIMIT, 10000);
        for (int i = 0; i < 500; i++) { for (int k = 0; k < 20; k++) p.step(1);  now += 100; t.update(p.c, now); }
        double v1 = (double)t.d_win * 1e6 / t.dt_win;
        for (int i = 0; i < 500; i++) { for (int k = 0; k < 20; k++) p.step(-1); now += 100; t.update(p.c, now); }
        double v2 = (double)t.d_win * 1e6 / t.dt_win;
        printf("reverse: v_fwd=%.0f v_back=%.0f counts/s\n", v1, v2);
        CHECK(fabs(v1 - 200000) < 1 && fabs(v2 + 200000) < 1, "reverse speeds wrong");
    }

    // 5) Переполнение int32 положения и uint32 времени не ломает скорость и приращения
    {
        SimPcnt p; EncoderTracker t; uint32_t now = 0xFFFFFF00u;       // время вот-вот переполнится
        t.reset(p.c, now, LIMIT, 5000);
        t.pos = 0x7FFFFF00;                                            // положение вот-вот переполнится
        for (int i = 0; i < 400; i++) t.pos_hist[i & LE_HIST_MASK] = t.pos;
        double v = 0;
        for (int i = 0; i < 400; i++) { for (int k = 0; k < 10; k++) p.step(1); now += 100; t.update(p.c, now); v = (double)t.d_win * 1e6 / t.dt_win; }
        printf("wraparound: pos=%d now=%u speed=%.0f counts/s (ожидается 100000)\n", t.pos, now, v);
        CHECK(fabs(v - 100000) < 1, "wraparound speed wrong");
    }

    // 6) Разные периоды опроса с дрожанием +-30%: окно остаётся ~20 мс, скорость точная
    for (uint32_t period : {50u, 100u, 250u, 1000u, 5000u}) {
        SimPcnt p; EncoderTracker t; uint32_t now = 0, frac = 0;
        t.reset(p.c, now, LIMIT, 20000);
        double err_max = 0; uint32_t win_min = 0xFFFFFFFFu, win_max = 0;
        srand(2);
        while (now < 500000) {
            uint32_t dt = period * 7 / 10 + rand() % (period * 6 / 10 + 1);
            now += dt; frac += dt;
            for (; frac >= 10; frac -= 10) p.step(1);      // 100000 отсчётов/с
            t.update(p.c, now);
            if (now > 100000) {
                err_max = fmax(err_max, fabs((double)t.d_win * 1e6 / t.dt_win - 100000.0));
                if (t.dt_win < win_min) win_min = t.dt_win;
                if (t.dt_win > win_max) win_max = t.dt_win;
            }
        }
        printf("period %u us: window %u..%u us, speed max error %.0f counts/s\n", period, win_min, win_max, err_max);
        CHECK(win_min >= 20000 && win_max <= 20000 + 625 + 3 * period, "window out of range at %u", period);
        CHECK(err_max <= 100.0, "speed error at period %u", period);   // +-1 отсчёт на 20 мс = 50
    }

    // 7) Пауза опроса длиннее окна: счёт и средняя скорость верны; peek() не меняет состояние
    {
        SimPcnt p; EncoderTracker t; uint32_t now = 0;
        t.reset(p.c, now, LIMIT, 20000);
        for (int i = 0; i < 400; i++) { for (int k = 0; k < 25; k++) p.step(1); now += 250; t.update(p.c, now); }
        for (int k = 0; k < 14000; k++) p.step(1);
        now += 140000;
        const int32_t before = t.pos;
        CHECK(t.peek(p.c) == 24000, "peek=%d", t.peek(p.c));
        CHECK(t.pos == before, "peek must not change state");
        t.update(p.c, now);
        CHECK(t.pos == 24000, "pos after stall = %d", t.pos);
        CHECK(t.max_abs_d == 14000, "max step = %d", t.max_abs_d);
        // окно начинается с последней записи истории до паузы (не позже неё на шаг + период)
        CHECK(t.dt_win >= 140000 && t.dt_win <= 140000 + 625 + 250 &&
              t.d_win == 14000 + (int32_t)(t.dt_win - 140000) / 10,
              "window after stall: %d / %u", t.d_win, t.dt_win);
    }

    printf(fails ? "\nTESTS FAILED (%d)\n" : "\nALL TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
