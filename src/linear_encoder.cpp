#include "linear_encoder.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define LE_TRY(x) do { esp_err_t _e = (x); if (_e != ESP_OK) return _e; } while (0)

/* ---------------------------------------------------------------------------------------------
 * Общий опрос: один периодический esp_timer обслуживает все энкодеры.
 * s_lock защищает слоты, трекеры и статистику; он берётся на каждый энкодер отдельно.
 * --------------------------------------------------------------------------------------------- */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static LinearEncoder *s_enc[LE_MAX_ENCODERS]; /* свободный слот - nullptr */
static esp_timer_handle_t s_timer = nullptr;
static uint32_t s_period_us = LE_SAMPLE_PERIOD_US;
static int s_count = 0; /* занятых слотов; меняется только из begin()/end() */

struct StatsAcc
{
    uint32_t ticks, intervals, min_dt, max_dt, late, max_cb, last_t;
    uint64_t sum_dt;
    bool have_last;
};
static StatsAcc s_st;

static void stats_clear_locked()
{
    s_st.ticks = s_st.intervals = s_st.max_dt = s_st.late = s_st.max_cb = 0;
    s_st.min_dt = UINT32_MAX;
    s_st.sum_dt = 0;
}

void LinearEncoder::samplerCallback(void *)
{
    const uint32_t start = (uint32_t)esp_timer_get_time();

    for (int i = 0; i < LE_MAX_ENCODERS; i++) {
        portENTER_CRITICAL(&s_lock);
        LinearEncoder *e = s_enc[i];
        if (e) {
            int raw = 0;
            pcnt_unit_get_count(e->_unit, &raw);
            const uint32_t t = (uint32_t)esp_timer_get_time();
            e->_trk.update(raw, t);
            e->_cap.push(e->_trk.pos, t);
            e->_t_us = t;
            e->_pos_raw = e->_trk.pos; /* одиночная 32-битная запись */
        }
        portEXIT_CRITICAL(&s_lock);
    }

    const uint32_t cb = (uint32_t)esp_timer_get_time() - start;

    portENTER_CRITICAL(&s_lock);
    s_st.ticks++;
    if (s_st.have_last) {
        const uint32_t dt = start - s_st.last_t;
        s_st.intervals++;
        s_st.sum_dt += dt;
        if (dt < s_st.min_dt) s_st.min_dt = dt;
        if (dt > s_st.max_dt) s_st.max_dt = dt;
        if (dt > 2 * s_period_us) s_st.late++;
    }
    s_st.last_t = start;
    s_st.have_last = true;
    if (cb > s_st.max_cb) s_st.max_cb = cb;
    portEXIT_CRITICAL(&s_lock);
}

static esp_err_t sampler_run()
{
    portENTER_CRITICAL(&s_lock);
    stats_clear_locked();
    s_st.have_last = false;
    portEXIT_CRITICAL(&s_lock);
    return esp_timer_start_periodic(s_timer, s_period_us);
}

esp_err_t LinearEncoder::setSamplePeriodUs(uint32_t period_us)
{
    if (period_us < LE_MIN_PERIOD_US) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_lock);
    s_period_us = period_us;
    portEXIT_CRITICAL(&s_lock);
    if (s_count > 0) {
        LE_TRY(esp_timer_stop(s_timer));
        LE_TRY(sampler_run());
    }
    return ESP_OK;
}

uint32_t LinearEncoder::samplePeriodUs() { return s_period_us; }

LinearEncoderSamplerStats LinearEncoder::samplerStats(bool reset)
{
    LinearEncoderSamplerStats r;
    portENTER_CRITICAL(&s_lock);
    r.ticks     = s_st.ticks;
    r.min_dt_us = s_st.intervals ? s_st.min_dt : 0;
    r.avg_dt_us = s_st.intervals ? (uint32_t)(s_st.sum_dt / s_st.intervals) : 0;
    r.max_dt_us = s_st.max_dt;
    r.late      = s_st.late;
    r.max_cb_us = s_st.max_cb;
    if (reset) stats_clear_locked();
    portEXIT_CRITICAL(&s_lock);
    return r;
}

/* ------------------------------------------------------------------------------------------- */

void LinearEncoder::release()
{
    for (int i = 0; i < 2; i++) {
        if (_chan[i]) pcnt_del_channel(_chan[i]);
        _chan[i] = nullptr;
    }
    if (_unit) pcnt_del_unit(_unit);
    _unit = nullptr;
}

esp_err_t LinearEncoder::begin(const LinearEncoderConfig &cfg)
{
    if (_running)                                                 return ESP_ERR_INVALID_STATE;
    if (cfg.pin_a < 0 || cfg.pin_b < 0 || cfg.pin_a == cfg.pin_b) return ESP_ERR_INVALID_ARG;
    if (!(cfg.um_per_count > 0.0f) || cfg.speed_window_us == 0)   return ESP_ERR_INVALID_ARG;

    int slot = -1;
    for (int i = LE_MAX_ENCODERS - 1; i >= 0; i--) {
        if (!s_enc[i]) slot = i;
    }
    if (slot < 0) return ESP_ERR_NO_MEM;

    if (!s_timer) {
        esp_timer_create_args_t ta = {};
        ta.callback = &LinearEncoder::samplerCallback;
        ta.dispatch_method = ESP_TIMER_TASK;
        ta.name = "linenc";
        ta.skip_unhandled_events = true; /* после задержки не выполнять пропущенные опросы пачкой */
        LE_TRY(esp_timer_create(&ta, &s_timer));
    }

    const int a = cfg.invert ? cfg.pin_b : cfg.pin_a;
    const int b = cfg.invert ? cfg.pin_a : cfg.pin_b;

/* При ошибке освобождаем всё уже занятое */
#define LE_STEP(x) do { esp_err_t _e = (x); if (_e != ESP_OK) { release(); return _e; } } while (0)

    pcnt_unit_config_t uc = {};
    uc.low_limit  = -LE_PCNT_LIMIT;
    uc.high_limit = LE_PCNT_LIMIT;
    LE_STEP(pcnt_new_unit(&uc, &_unit));

    if (cfg.glitch_ns > 0) {
        pcnt_glitch_filter_config_t fc = {};
        fc.max_glitch_ns = cfg.glitch_ns > 12700 ? 12700 : cfg.glitch_ns;
        LE_STEP(pcnt_unit_set_glitch_filter(_unit, &fc));
    }

    /* Квадратурное декодирование x4: два канала, у каждого фронт - один сигнал, уровень - другой */
    pcnt_chan_config_t c0 = {};
    c0.edge_gpio_num  = a;
    c0.level_gpio_num = b;
    LE_STEP(pcnt_new_channel(_unit, &c0, &_chan[0]));
    LE_STEP(pcnt_channel_set_edge_action(_chan[0], PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    LE_STEP(pcnt_channel_set_level_action(_chan[0], PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    pcnt_chan_config_t c1 = {};
    c1.edge_gpio_num  = b;
    c1.level_gpio_num = a;
    LE_STEP(pcnt_new_channel(_unit, &c1, &_chan[1]));
    LE_STEP(pcnt_channel_set_edge_action(_chan[1], PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    LE_STEP(pcnt_channel_set_level_action(_chan[1], PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    /* pcnt_new_channel сам включает подтяжки; выключаем по запросу (у входов 34..39 подтяжек нет) */
    if (!cfg.pullup) {
        if (GPIO_IS_VALID_OUTPUT_GPIO(cfg.pin_a)) gpio_set_pull_mode((gpio_num_t)cfg.pin_a, GPIO_FLOATING);
        if (GPIO_IS_VALID_OUTPUT_GPIO(cfg.pin_b)) gpio_set_pull_mode((gpio_num_t)cfg.pin_b, GPIO_FLOATING);
    }

    LE_STEP(pcnt_unit_enable(_unit));
    esp_err_t err = pcnt_unit_clear_count(_unit);
    if (err == ESP_OK) err = pcnt_unit_start(_unit);
    int raw0 = 0;
    if (err == ESP_OK) err = pcnt_unit_get_count(_unit, &raw0);
    if (err != ESP_OK) {
        pcnt_unit_stop(_unit);
        pcnt_unit_disable(_unit);
        release();
        return err;
    }
#undef LE_STEP

    /* Начальная точка: положение = 0 в этот момент */
    const uint32_t t0 = (uint32_t)esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    _cfg = cfg;
    _trk.reset(raw0, t0, LE_PCNT_LIMIT, cfg.speed_window_us);
    _t_us = t0;
    _pos_raw = 0;
    _origin = 0;
    _running = true;
    s_enc[slot] = this;
    portEXIT_CRITICAL(&s_lock);

    if (s_count++ == 0) {
        err = sampler_run();
        if (err != ESP_OK) {
            end();
            return err;
        }
    }
    return ESP_OK;
}

void LinearEncoder::end()
{
    if (!_running) return;

    /* После выхода из критической секции опрос этот объект уже не тронет */
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < LE_MAX_ENCODERS; i++) {
        if (s_enc[i] == this) s_enc[i] = nullptr;
    }
    _running = false;
    _cap.stop();
    portEXIT_CRITICAL(&s_lock);

    if (--s_count == 0) esp_timer_stop(s_timer);

    pcnt_unit_stop(_unit);
    pcnt_unit_disable(_unit);
    release();
}

int32_t LinearEncoder::countsNow() const
{
    portENTER_CRITICAL(&s_lock);
    int32_t pos = _pos_raw;
    if (_running) {
        int raw = 0;
        pcnt_unit_get_count(_unit, &raw);
        pos = _trk.peek(raw);
    }
    const int32_t r = (int32_t)((uint32_t)pos - (uint32_t)_origin);
    portEXIT_CRITICAL(&s_lock);
    return r;
}

void LinearEncoder::setPositionCounts(int32_t c)
{
    portENTER_CRITICAL(&s_lock);
    int32_t pos = _pos_raw;
    if (_running) {
        int raw = 0;
        pcnt_unit_get_count(_unit, &raw);
        pos = _trk.peek(raw);
    }
    _origin = (int32_t)((uint32_t)pos - (uint32_t)c);
    portEXIT_CRITICAL(&s_lock);
}

LinearEncoder::Snapshot LinearEncoder::snapshot() const
{
    Snapshot s;
    portENTER_CRITICAL(&s_lock);
    s.counts         = (int32_t)((uint32_t)_trk.pos - (uint32_t)_origin);
    s.window_dcounts = _trk.d_win;
    s.window_dt_us   = _trk.dt_win;
    s.t_us           = _t_us;
    portEXIT_CRITICAL(&s_lock);
    return s;
}

esp_err_t LinearEncoder::startCapture(LeSample *buf, uint32_t capacity, int32_t trigger_counts, uint32_t pretrigger)
{
    if (!_running) return ESP_ERR_INVALID_STATE;
    if (!buf || capacity < 2 || trigger_counts < 0) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_lock);
    _cap.arm(buf, capacity, trigger_counts, pretrigger, _trk.pos, _t_us);
    portEXIT_CRITICAL(&s_lock);
    return ESP_OK;
}

void LinearEncoder::stopCapture()
{
    portENTER_CRITICAL(&s_lock);
    _cap.stop();
    portEXIT_CRITICAL(&s_lock);
}

bool LinearEncoder::captureTriggered() const
{
    portENTER_CRITICAL(&s_lock);
    const bool r = _cap.triggered();
    portEXIT_CRITICAL(&s_lock);
    return r;
}

bool LinearEncoder::captureDone() const
{
    portENTER_CRITICAL(&s_lock);
    const bool r = _cap.done();
    portEXIT_CRITICAL(&s_lock);
    return r;
}

int32_t LinearEncoder::captureStartCounts() const
{
    return (int32_t)((uint32_t)_cap.firstPos() - (uint32_t)_origin);
}

int32_t LinearEncoder::maxStepCounts() const
{
    portENTER_CRITICAL(&s_lock);
    const int32_t m = _trk.max_abs_d;
    portEXIT_CRITICAL(&s_lock);
    return m;
}

float LinearEncoder::speedUmPerS(const Snapshot &s) const
{
    if (s.window_dt_us == 0) return 0.0f;
    return (float)s.window_dcounts * _cfg.um_per_count * 1.0e6f / (float)s.window_dt_us;
}
