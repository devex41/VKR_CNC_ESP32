#include "linear_encoder.h"

#include "sdkconfig.h"
#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "driver/gpio.h"
#include "driver/pcnt.h"
#include "driver/timer.h"
#include "soc/pcnt_struct.h"

#define LE_TRY(x) do { esp_err_t _e = (x); if (_e != ESP_OK) return _e; } while (0)

#define LE_TG   ((timer_group_t)LE_TIMER_GROUP)
#define LE_TIDX ((timer_idx_t)LE_TIMER_IDX)

#ifndef LE_APB_MHZ
#define LE_APB_MHZ 80            /* частота APB (для делителя таймера и фильтра PCNT) */
#endif

/* ---------------------------------------------------------------------------------------------
 * Чтение счётчика PCNT напрямую из регистра: pcnt_get_counter_value() лежит во flash (не IRAM),
 * а прерывание зарегистрировано с ESP_INTR_FLAG_IRAM и должно работать при записи во flash.
 * --------------------------------------------------------------------------------------------- */
static LE_FORCE_INLINE int le_read_pcnt(int unit)
{
#if defined(CONFIG_IDF_TARGET_ESP32)
    uint32_t v = *(volatile uint32_t *)&PCNT.cnt_unit[unit];
    return (int16_t)(v & 0xFFFFu);
#else
    int16_t c = 0;
    pcnt_get_counter_value((pcnt_unit_t)unit, &c);
    return c;
#endif
}

/* ---------------------------------------------------------------------------------------------
 * Общий таймер-сэмплер: одно прерывание обслуживает все зарегистрированные энкодеры.
 * --------------------------------------------------------------------------------------------- */
static LinearEncoder *volatile s_enc[LE_MAX_ENCODERS];
static volatile int           s_enc_count = 0;
static uint64_t               s_next_alarm = 0;
static bool                   s_timer_ready = false;

static bool IRAM_ATTR sampler_isr(void *)
{
    const uint64_t now = timer_group_get_counter_value_in_isr(LE_TG, LE_TIDX);
    const uint32_t t   = (uint32_t)now;

    const int n = s_enc_count;
    for (int i = 0; i < n; i++) {
        s_enc[i]->isrUpdate(t);
    }

    /* Следующее срабатывание отсчитываем от предыдущего номинала (без накопления дрейфа),
     * но если опоздали - не пытаемся "догонять". */
    uint64_t next = s_next_alarm + LE_SAMPLE_PERIOD_US;
    if ((int64_t)(next - now) <= 0) {
        next = now + LE_SAMPLE_PERIOD_US;
    }
    s_next_alarm = next;
    timer_group_set_alarm_value_in_isr(LE_TG, LE_TIDX, next);   /* драйвер сам заново взведёт alarm */
    return false;
}

static esp_err_t sampler_start()
{
    if (s_timer_ready) {
        return ESP_OK;
    }
    timer_config_t c = {};
    c.alarm_en     = TIMER_ALARM_EN;
    c.counter_en   = TIMER_PAUSE;
    c.intr_type    = TIMER_INTR_LEVEL;
    c.counter_dir  = TIMER_COUNT_UP;
    c.auto_reload  = TIMER_AUTORELOAD_DIS;     /* счётчик идёт непрерывно - он же служит часами */
    c.divider      = LE_APB_MHZ;               /* 1 тик = 1 мкс */

    LE_TRY(timer_init(LE_TG, LE_TIDX, &c));
    LE_TRY(timer_set_counter_value(LE_TG, LE_TIDX, 0));
    s_next_alarm = LE_SAMPLE_PERIOD_US;
    LE_TRY(timer_set_alarm_value(LE_TG, LE_TIDX, s_next_alarm));
    LE_TRY(timer_enable_intr(LE_TG, LE_TIDX));
    LE_TRY(timer_isr_callback_add(LE_TG, LE_TIDX, sampler_isr, nullptr, ESP_INTR_FLAG_IRAM));
    LE_TRY(timer_start(LE_TG, LE_TIDX));
    s_timer_ready = true;
    return ESP_OK;
}

/* ------------------------------------------------------------------------------------------- */

esp_err_t LinearEncoder::begin(const LinearEncoderConfig& cfg)
{
    if (_running)                                        return ESP_ERR_INVALID_STATE;
    if (cfg.pin_a < 0 || cfg.pin_b < 0 || cfg.pin_a == cfg.pin_b) return ESP_ERR_INVALID_ARG;
    if (cfg.pcnt_unit < 0 || cfg.pcnt_unit >= (int)PCNT_UNIT_MAX) return ESP_ERR_INVALID_ARG;
    if (!(cfg.um_per_count > 0.0f))                      return ESP_ERR_INVALID_ARG;
    if (s_enc_count >= LE_MAX_ENCODERS)                  return ESP_ERR_NO_MEM;
    for (int i = 0; i < s_enc_count; i++) {
        if (s_enc[i]->_unit == cfg.pcnt_unit)            return ESP_ERR_INVALID_STATE;
    }

    const int a = cfg.invert ? cfg.pin_b : cfg.pin_a;
    const int b = cfg.invert ? cfg.pin_a : cfg.pin_b;
    const pcnt_unit_t unit = (pcnt_unit_t)cfg.pcnt_unit;

    /* Квадратурное декодирование x4: два канала PCNT, у каждого фронт - один сигнал, уровень - другой */
    pcnt_config_t pc = {};
    pc.pulse_gpio_num = a;
    pc.ctrl_gpio_num  = b;
    pc.channel        = PCNT_CHANNEL_0;
    pc.lctrl_mode     = PCNT_MODE_REVERSE;
    pc.hctrl_mode     = PCNT_MODE_KEEP;
    pc.pos_mode       = PCNT_COUNT_DEC;
    pc.neg_mode       = PCNT_COUNT_INC;
    pc.counter_h_lim  = LE_PCNT_LIMIT;
    pc.counter_l_lim  = -LE_PCNT_LIMIT;
    pc.unit           = unit;
    LE_TRY(pcnt_unit_config(&pc));

    pc.pulse_gpio_num = b;
    pc.ctrl_gpio_num  = a;
    pc.channel        = PCNT_CHANNEL_1;
    pc.pos_mode       = PCNT_COUNT_INC;
    pc.neg_mode       = PCNT_COUNT_DEC;
    LE_TRY(pcnt_unit_config(&pc));

    if (cfg.pullup) {
        gpio_set_pull_mode((gpio_num_t)cfg.pin_a, GPIO_PULLUP_ONLY);
        gpio_set_pull_mode((gpio_num_t)cfg.pin_b, GPIO_PULLUP_ONLY);
    }

    /* Аппаратный фильтр помех: задаётся в тактах APB (1..1023) */
    if (cfg.glitch_ns > 0) {
        uint32_t cyc = (uint32_t)(((uint64_t)cfg.glitch_ns * LE_APB_MHZ) / 1000u);
        if (cyc < 1)    cyc = 1;
        if (cyc > 1023) cyc = 1023;
        LE_TRY(pcnt_set_filter_value(unit, (uint16_t)cyc));
        LE_TRY(pcnt_filter_enable(unit));
    } else {
        LE_TRY(pcnt_filter_disable(unit));
    }

    LE_TRY(pcnt_counter_pause(unit));
    LE_TRY(pcnt_counter_clear(unit));
    LE_TRY(pcnt_counter_resume(unit));

    LE_TRY(sampler_start());

    /* Начальная точка: положение = 0 в этот момент */
    uint64_t t0 = 0;
    LE_TRY(timer_get_counter_value(LE_TG, LE_TIDX, &t0));
    int16_t raw0 = 0;
    LE_TRY(pcnt_get_counter_value(unit, &raw0));

    _cfg  = cfg;
    _unit = cfg.pcnt_unit;
    _trk.reset(raw0, (uint32_t)t0, LE_PCNT_LIMIT, cfg.speed_window_us / LE_SAMPLE_PERIOD_US);
    _pos_raw = 0;
    _origin  = 0;
    _snap_counts = 0;
    _snap_d  = 0;
    _snap_dt = 0;
    _snap_t  = (uint32_t)t0;

    /* Регистрация в списке прерывания: сначала запись элемента, потом увеличение счётчика */
    s_enc[s_enc_count] = this;
    __sync_synchronize();
    s_enc_count = s_enc_count + 1;

    _running = true;
    return ESP_OK;
}

void LinearEncoder::end()
{
    if (!_running) {
        return;
    }
    /* Останавливаем таймер на время изменения списка, чтобы ISR не читал его на ходу */
    timer_pause(LE_TG, LE_TIDX);
    int j = 0;
    for (int i = 0; i < s_enc_count; i++) {
        if (s_enc[i] != this) {
            s_enc[j++] = s_enc[i];
        }
    }
    s_enc_count = j;
    timer_start(LE_TG, LE_TIDX);
    pcnt_counter_pause((pcnt_unit_t)_unit);
    _running = false;
}

void IRAM_ATTR LinearEncoder::isrUpdate(uint32_t t_us)
{
    _trk.update(le_read_pcnt(_unit), t_us);
    _pos_raw = _trk.pos;                 /* одиночная 32-битная запись - атомарна */

    portENTER_CRITICAL_ISR(&_lock);
    _snap_counts = _trk.pos;
    _snap_d      = _trk.d_win;
    _snap_dt     = _trk.dt_win;
    _snap_t      = t_us;
    portEXIT_CRITICAL_ISR(&_lock);
}

LinearEncoder::Snapshot LinearEncoder::snapshot() const
{
    Snapshot s;
    portENTER_CRITICAL_SAFE(&_lock);
    s.counts         = (int32_t)((uint32_t)_snap_counts - (uint32_t)_origin);
    s.window_dcounts = _snap_d;
    s.window_dt_us   = _snap_dt;
    s.t_us           = _snap_t;
    portEXIT_CRITICAL_SAFE(&_lock);
    return s;
}

float LinearEncoder::speedUmPerS(const Snapshot& s) const
{
    if (s.window_dt_us == 0) {
        return 0.0f;
    }
    return (float)s.window_dcounts * _cfg.um_per_count * 1.0e6f / (float)s.window_dt_us;
}
