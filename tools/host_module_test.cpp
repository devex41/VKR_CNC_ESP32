// Тест самого модуля (src/linear_encoder.cpp) на ПК с моделью PCNT и esp_timer:
//   g++ -std=c++11 -O2 -I tools/fake_idf -I src tools/host_module_test.cpp src/linear_encoder.cpp -o /tmp/m && /tmp/m
// Проверяется логика и настройка каналов, но НЕ поведение реального железа.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "linear_encoder.h"

/* ---------------- модель ---------------- */
struct fake_chan { bool used; fake_unit *u; int edge, level; int pos, neg, high, low; };
struct fake_unit { bool used, enabled, running; int low, high, count; fake_chan ch[2]; };
struct fake_timer { esp_timer_cb_t cb; void *arg; bool running, skip; uint64_t period; int64_t next; };

int fake_lock_depth = 0;
static fake_unit units[8];
static fake_timer timer_obj;
static int64_t now_us = 1000;
static int gpio_level[40];
static int floating_calls = 0;
static int fail_channel_after = -1; // сколько каналов создать успешно до отказа

esp_err_t gpio_set_pull_mode(gpio_num_t, gpio_pull_mode_t) { floating_calls++; return ESP_OK; }

esp_err_t pcnt_new_unit(const pcnt_unit_config_t *c, pcnt_unit_handle_t *out)
{
    for (fake_unit &u : units) {
        if (u.used) continue;
        u = fake_unit(); u.used = true; u.low = c->low_limit; u.high = c->high_limit; *out = &u;
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}
esp_err_t pcnt_del_unit(pcnt_unit_handle_t u)
{
    if (u->enabled || u->ch[0].used || u->ch[1].used) return ESP_ERR_INVALID_STATE;
    u->used = false; return ESP_OK;
}
esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t u, const pcnt_glitch_filter_config_t *c)
{ return u->enabled ? ESP_ERR_INVALID_STATE : (c->max_glitch_ns > 12787 ? ESP_ERR_INVALID_ARG : ESP_OK); }
esp_err_t pcnt_new_channel(pcnt_unit_handle_t u, const pcnt_chan_config_t *c, pcnt_channel_handle_t *out)
{
    if (fail_channel_after == 0) return ESP_FAIL;
    if (fail_channel_after > 0) fail_channel_after--;
    for (fake_chan &h : u->ch) {
        if (h.used) continue;
        h = fake_chan(); h.used = true; h.u = u; h.edge = c->edge_gpio_num; h.level = c->level_gpio_num; *out = &h;
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}
esp_err_t pcnt_del_channel(pcnt_channel_handle_t h) { h->used = false; return ESP_OK; }
esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t h, pcnt_channel_edge_action_t p, pcnt_channel_edge_action_t n)
{ h->pos = p; h->neg = n; return ESP_OK; }
esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t h, pcnt_channel_level_action_t hi, pcnt_channel_level_action_t lo)
{ h->high = hi; h->low = lo; return ESP_OK; }
esp_err_t pcnt_unit_enable(pcnt_unit_handle_t u)  { if (u->enabled) return ESP_ERR_INVALID_STATE; u->enabled = true; return ESP_OK; }
esp_err_t pcnt_unit_disable(pcnt_unit_handle_t u) { if (!u->enabled || u->running) return ESP_ERR_INVALID_STATE; u->enabled = false; return ESP_OK; }
esp_err_t pcnt_unit_start(pcnt_unit_handle_t u)   { if (!u->enabled) return ESP_ERR_INVALID_STATE; u->running = true; return ESP_OK; }
esp_err_t pcnt_unit_stop(pcnt_unit_handle_t u)    { u->running = false; return ESP_OK; }
esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t u) { u->count = 0; return ESP_OK; }
esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t u, int *v) { *v = u->count; return ESP_OK; }

esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *out)
{ timer_obj = fake_timer(); timer_obj.cb = a->callback; timer_obj.arg = a->arg; timer_obj.skip = a->skip_unhandled_events; *out = &timer_obj; return ESP_OK; }
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t p)
{ if (t->running) return ESP_ERR_INVALID_STATE; t->running = true; t->period = p; t->next = now_us + (int64_t)p; return ESP_OK; }
esp_err_t esp_timer_stop(esp_timer_handle_t t) { if (!t->running) return ESP_ERR_INVALID_STATE; t->running = false; return ESP_OK; }
int64_t esp_timer_get_time(void) { return now_us; }

static void advance(int64_t us)
{
    const int64_t end = now_us + us;
    while (timer_obj.running && timer_obj.next <= end) {
        now_us = timer_obj.next;
        timer_obj.next += (int64_t)timer_obj.period;
        timer_obj.cb(timer_obj.arg);
    }
    now_us = end;
}
/* Задача опроса не выполнялась us мкс; затем один опрос (skip_unhandled_events) */
static void stall(int64_t us) { now_us += us; timer_obj.cb(timer_obj.arg); timer_obj.next = now_us + (int64_t)timer_obj.period; }

static void set_gpio(int pin, int lv)
{
    if (gpio_level[pin] == lv) return;
    gpio_level[pin] = lv;
    for (fake_unit &u : units) {
        if (!u.used || !u.running) continue;
        for (fake_chan &h : u.ch) {
            if (!h.used || h.edge != pin) continue;
            int act = lv ? h.pos : h.neg;
            const int lact = gpio_level[h.level] ? h.high : h.low;
            int d = act == PCNT_CHANNEL_EDGE_ACTION_INCREASE ? 1 : act == PCNT_CHANNEL_EDGE_ACTION_DECREASE ? -1 : 0;
            if (lact == PCNT_CHANNEL_LEVEL_ACTION_INVERSE) d = -d;
            if (lact == PCNT_CHANNEL_LEVEL_ACTION_HOLD) d = 0;
            u.count += d;
            if (u.count >= u.high || u.count <= u.low) u.count = 0;
        }
    }
}

/* Квадратура: n отсчётов x4; n > 0 - фаза A опережает B (пины 32/33) */
static int phase = 0;
static void move(long n)
{
    static const int A[4] = {0, 1, 1, 0}, B[4] = {0, 0, 1, 1};
    const int dir = n > 0 ? 1 : -1;
    for (long i = 0; i < labs(n); i++) {
        phase = (phase + dir + 4) % 4;
        set_gpio(32, A[phase]);
        set_gpio(33, B[phase]);
    }
}

static int used_units() { int n = 0; for (fake_unit &u : units) n += u.used; return n; }

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static LinearEncoderConfig config()
{
    LinearEncoderConfig c; c.pin_a = 32; c.pin_b = 33; return c;
}

int main()
{
    static LinearEncoder e[5];

    // неверные аргументы
    { LinearEncoderConfig c; CHECK(e[0].begin(c) == ESP_ERR_INVALID_ARG, "no pins");
      c = config(); c.um_per_count = 0; CHECK(e[0].begin(c) == ESP_ERR_INVALID_ARG, "scale");
      c = config(); c.speed_window_us = 0; CHECK(e[0].begin(c) == ESP_ERR_INVALID_ARG, "window");
      CHECK(used_units() == 0, "leak"); }

    // x4, направление, свежее и кэшированное чтение
    CHECK(e[0].begin(config()) == ESP_OK, "begin");
    CHECK(e[0].begin(config()) == ESP_ERR_INVALID_STATE, "double begin");
    CHECK(timer_obj.running && timer_obj.period == LE_SAMPLE_PERIOD_US && timer_obj.skip, "timer setup");
    move(4);
    CHECK(e[0].countsNow() == 4, "x4 forward: %d", e[0].countsNow());
    CHECK(e[0].counts() == 0, "cached must be old: %d", e[0].counts());
    advance(LE_SAMPLE_PERIOD_US);
    CHECK(e[0].counts() == 4, "cached: %d", e[0].counts());
    move(-7); CHECK(e[0].countsNow() == -3, "reverse: %d", e[0].countsNow());

    // инверсия
    { LinearEncoderConfig c = config(); c.invert = true; CHECK(e[1].begin(c) == ESP_OK, "inv begin");
      move(40); CHECK(e[1].countsNow() == -40, "invert: %d", e[1].countsNow()); e[1].end(); }

    // много сбросов PCNT, туда и обратно, с опросом
    advance(1000); e[0].zero(); CHECK(e[0].countsNow() == 0 && e[0].counts() == 0, "zero");
    for (int i = 0; i < 2000; i++) { move(100); advance(250); }
    CHECK(e[0].counts() == 200000, "long fwd: %d", e[0].counts());
    { const float v = e[0].speedMmPerS(); CHECK(std::fabs(v - 400.0f) < 1.0f, "speed: %f", v); }
    for (int i = 0; i < 3000; i++) { move(-100); advance(250); }
    CHECK(e[0].counts() == -100000, "long back: %d", e[0].counts());
    CHECK(e[0].maxStepCounts() == 100, "max step: %d", e[0].maxStepCounts());

    // задать положение, пока опрос ещё не видел движения
    move(10); e[0].setPositionCounts(5000);
    CHECK(e[0].countsNow() == 5000, "set: %d", e[0].countsNow());
    advance(250); CHECK(e[0].counts() == 5000, "set cached: %d", e[0].counts());

    // период: нижний предел, смена на ходу, статистика
    CHECK(LinearEncoder::setSamplePeriodUs(49) == ESP_ERR_INVALID_ARG, "too short");
    CHECK(LinearEncoder::setSamplePeriodUs(100) == ESP_OK && timer_obj.period == 100, "restart");
    advance(100000);
    { LinearEncoderSamplerStats s = LinearEncoder::samplerStats(true);
      CHECK(s.ticks == 1000 && s.min_dt_us == 100 && s.avg_dt_us == 100 && s.max_dt_us == 100 && s.late == 0,
            "stats %u %u %u %u %u", s.ticks, s.min_dt_us, s.avg_dt_us, s.max_dt_us, s.late); }

    // задержка опроса 140 мс при 100 мм/с: 14000 отсчётов, ничего не потеряно и видно в статистике
    e[0].zero(); move(14000); stall(140000);
    CHECK(e[0].counts() == 14000, "stall: %d", e[0].counts());
    { LinearEncoderSamplerStats s = LinearEncoder::samplerStats(true); CHECK(s.late == 1, "late=%u", s.late); }

    // четыре энкодера, пятый не помещается, освобождение и повторное занятие
    for (int i = 1; i < 4; i++) CHECK(e[i].begin(config()) == ESP_OK, "begin %d", i);
    CHECK(e[4].begin(config()) == ESP_ERR_NO_MEM, "5th");
    e[2].end(); CHECK(used_units() == 3, "units %d", used_units());
    CHECK(e[4].begin(config()) == ESP_OK, "slot reuse");
    move(123); advance(100);
    CHECK(e[1].counts() == 123 && e[3].counts() == 123 && e[4].counts() == 123, "all read");
    for (LinearEncoder &x : e) x.end();
    CHECK(used_units() == 0 && !timer_obj.running, "all released, timer stopped");

    // отказ драйвера на полпути не оставляет занятых ресурсов
    fail_channel_after = 1;
    CHECK(e[0].begin(config()) == ESP_FAIL && used_units() == 0 && !e[0].running(), "cleanup");
    fail_channel_after = -1;

    // подтяжки: по умолчанию не трогаем; pullup=false отключает
    CHECK(floating_calls == 0, "default keeps pull-ups");
    { LinearEncoderConfig c = config(); c.pullup = false; CHECK(e[0].begin(c) == ESP_OK, "nopull");
      CHECK(floating_calls == 2, "floating calls %d", floating_calls); e[0].end(); }
    CHECK(timer_obj.running == false, "timer");

    // запись для анализа резонансов: триггер, предыстория, точное восстановление траектории
    {
        static LeSample buf[1000];
        CHECK(e[0].startCapture(buf, 1000, 10, 100) == ESP_ERR_INVALID_STATE, "capture on stopped");
        CHECK(LinearEncoder::setSamplePeriodUs(250) == ESP_OK && e[0].begin(config()) == ESP_OK, "begin");
        move(500); advance(250); e[0].zero();
        CHECK(e[0].startCapture(nullptr, 10, 1, 0) == ESP_ERR_INVALID_ARG, "null buf");
        CHECK(e[0].startCapture(buf, 1000, 10, 100) == ESP_OK, "arm");
        advance(250 * 3000);
        CHECK(!e[0].captureTriggered() && !e[0].captureDone(), "no motion, no trigger");
        static int truth[2000]; int n = 0, p = 0;
        while (!e[0].captureDone() && n < 2000) {
            const int step = (n / 40) % 2 ? -3 : 7;       // колебания
            move(step); p += step; advance(250); truth[n++] = p;
        }
        const LeCapture &c = e[0].capture();
        CHECK(e[0].captureDone() && c.size() == 1000, "done, size %u", c.size());
        // до срабатывания 100 отсчётов (99 покоя + сработавший), дальше 900 движения
        int pos = e[0].captureStartCounts(), bad = 0; uint32_t t_us = 0;
        for (uint32_t i = 0; i < c.size(); i++) {
            if (i) { pos += c.at(i).dpos; t_us += c.at(i).dt_us; }
            const int k = (int)i - 98;                    // сдвиг на 10 достигнут на 2-м шаге
            bad += pos != (k < 0 ? 0 : truth[k]);
        }
        CHECK(bad == 0, "reconstruction: %d mismatches", bad);
        CHECK(t_us == 999 * 250, "time axis %u", t_us);
        move(100); advance(2500);
        CHECK(c.size() == 1000 && e[0].captureDone(), "frozen after done");

        CHECK(e[0].startCapture(buf, 50, 0, 0) == ESP_OK, "immediate");
        advance(250);
        CHECK(e[0].captureTriggered(), "trigger 0");
        stall(100000);                                    // пауза длиннее 65.5 мс видна как 65535
        advance(250 * 60);
        bool gap = false;
        for (uint32_t i = 1; i < e[0].capture().size(); i++) gap |= e[0].capture().at(i).dt_us == 65535;
        CHECK(e[0].captureDone() && gap, "gap marker");
        e[0].stopCapture(); e[0].end();
    }

    CHECK(fake_lock_depth == 0, "unbalanced lock %d", fake_lock_depth);
    printf(fails ? "\nMODULE TESTS FAILED (%d)\n" : "\nMODULE TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
