#include "linear_encoder.h"

#include "sdkconfig.h"
#include "esp_idf_version.h"
#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/pcnt.h"
#include "soc/pcnt_struct.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_periph.h"
#include "hal/timer_ll.h"

/* ---------------------------------------------------------------------------------------------
 * Контроль версии IDF. Проверено по заголовкам: 4.4.7, 5.4, 5.5.4.
 * --------------------------------------------------------------------------------------------- */
#if ESP_IDF_VERSION_MAJOR >= 6
#error "IDF >= 6: driver/pcnt.h (legacy) удалён. Нужен порт счётчика на hal/pcnt_ll.h или pulse_cnt.h."
#endif
#if !((ESP_IDF_VERSION_MAJOR == 4 && ESP_IDF_VERSION_MINOR == 4) || \
      (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR >= 4))
#warning "linear_encoder: эта версия IDF не проверялась (проверены 4.4.x, 5.4, 5.5). Сверьте сигнатуры hal/timer_ll.h."
#endif

static_assert(LE_TIMER_GROUP == 0 || LE_TIMER_GROUP == 1, "LE_TIMER_GROUP: 0 или 1");
static_assert(LE_TIMER_IDX == 0 || LE_TIMER_IDX == 1,     "LE_TIMER_IDX: 0 или 1");
static_assert(!(LE_TIMER_GROUP == 0 && LE_TIMER_IDX == 0), "TG0/T0 занят шаговым движком FluidNC (esp32/StepTimer.cpp)");

#define LE_TRY(x) do { esp_err_t _e = (x); if (_e != ESP_OK) return _e; } while (0)

#ifndef LE_APB_MHZ
#define LE_APB_MHZ 80            /* частота APB (делитель таймера и фильтр PCNT). Проверяется самопроверкой в begin(). */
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
 * Тонкий слой над hal/timer_ll.h. Названия функций в IDF 4.4 и 5.x разные, поэтому все различия
 * собраны здесь. Всё, что вызывается из прерывания (now / clear / set_alarm), - always_inline в обеих
 * версиях (проверено по заголовкам), то есть в IRAM попадает целиком.
 * --------------------------------------------------------------------------------------------- */
static LE_FORCE_INLINE timg_dev_t *le_hw() { return (LE_TIMER_GROUP == 0) ? &TIMERG0 : &TIMERG1; }

#if ESP_IDF_VERSION_MAJOR < 5
#define LE_TIDX ((timer_idx_t)LE_TIMER_IDX)

static LE_FORCE_INLINE uint64_t le_tmr_now()
{
    uint64_t v = 0;
    timer_ll_get_counter_value(le_hw(), LE_TIDX, &v);           /* внутри: update + ожидание + чтение */
    return v;
}
static LE_FORCE_INLINE void le_tmr_clear_intr()               { timer_ll_clear_intr_status(le_hw(), LE_TIDX); }
static LE_FORCE_INLINE void le_tmr_set_alarm(uint64_t v)      { timer_ll_set_alarm_value(le_hw(), LE_TIDX, v); timer_ll_set_alarm_enable(le_hw(), LE_TIDX, true); }

static void le_tmr_config()
{
    timg_dev_t *hw = le_hw();
    timer_ll_intr_disable(hw, LE_TIDX);
    timer_ll_set_counter_enable(hw, LE_TIDX, false);
    timer_ll_set_counter_value(hw, LE_TIDX, 0);
    timer_ll_set_divider(hw, LE_TIDX, LE_APB_MHZ);                /* 1 тик = 1 мкс */
    timer_ll_set_counter_increase(hw, LE_TIDX, true);
    timer_ll_clear_intr_status(hw, LE_TIDX);
    timer_ll_set_alarm_enable(hw, LE_TIDX, false);
    timer_ll_set_auto_reload(hw, LE_TIDX, false);                 /* счётчик идёт непрерывно - он же часы */
}
static void le_tmr_counter_enable(bool en)                    { timer_ll_set_counter_enable(le_hw(), LE_TIDX, en); }
static void le_tmr_intr_enable()                              { timer_ll_intr_enable(le_hw(), LE_TIDX); }
static esp_err_t le_tmr_intr_alloc(intr_handle_t *h, void (*isr)(void *))
{
    /* t0_irq_id - линия первого таймера группы; линии таймеров идут подряд */
    return esp_intr_alloc_intrstatus(timer_group_periph_signals.groups[LE_TIMER_GROUP].t0_irq_id + LE_TIMER_IDX,
                                     ESP_INTR_FLAG_IRAM | LE_ISR_LEVEL_FLAG,
                                     timer_ll_get_intr_status_reg(le_hw()), 1u << LE_TIMER_IDX, isr, nullptr, h);
}

#else  /* IDF 5.x */
#define LE_TMASK TIMER_LL_EVENT_ALARM(LE_TIMER_IDX)

static LE_FORCE_INLINE uint64_t le_tmr_now()
{
    timer_ll_trigger_soft_capture(le_hw(), LE_TIMER_IDX);
    return timer_ll_get_counter_value(le_hw(), LE_TIMER_IDX);
}
static LE_FORCE_INLINE void le_tmr_clear_intr()               { timer_ll_clear_intr_status(le_hw(), LE_TMASK); }
static LE_FORCE_INLINE void le_tmr_set_alarm(uint64_t v)      { timer_ll_set_alarm_value(le_hw(), LE_TIMER_IDX, v); timer_ll_enable_alarm(le_hw(), LE_TIMER_IDX, true); }

static void le_tmr_config()
{
    timg_dev_t *hw = le_hw();
    timer_ll_enable_intr(hw, LE_TMASK, false);
    timer_ll_enable_counter(hw, LE_TIMER_IDX, false);
    timer_ll_set_clock_prescale(hw, LE_TIMER_IDX, LE_APB_MHZ);    /* 1 тик = 1 мкс */
    timer_ll_set_count_direction(hw, LE_TIMER_IDX, GPTIMER_COUNT_UP);
    timer_ll_set_reload_value(hw, LE_TIMER_IDX, 0);
    timer_ll_trigger_soft_reload(hw, LE_TIMER_IDX);               /* счётчик = 0 */
    timer_ll_clear_intr_status(hw, LE_TMASK);
    timer_ll_enable_alarm(hw, LE_TIMER_IDX, false);
    timer_ll_enable_auto_reload(hw, LE_TIMER_IDX, false);         /* счётчик идёт непрерывно - он же часы */
}
static void le_tmr_counter_enable(bool en)                    { timer_ll_enable_counter(le_hw(), LE_TIMER_IDX, en); }
static void le_tmr_intr_enable()                              { timer_ll_enable_intr(le_hw(), LE_TMASK, true); }
static esp_err_t le_tmr_intr_alloc(intr_handle_t *h, void (*isr)(void *))
{
    return esp_intr_alloc_intrstatus(timer_group_periph_signals.groups[LE_TIMER_GROUP].timer_irq_id[LE_TIMER_IDX],
                                     ESP_INTR_FLAG_IRAM | LE_ISR_LEVEL_FLAG,
                                     (uint32_t)timer_ll_get_intr_status_reg(le_hw()), LE_TMASK, isr, nullptr, h);
}
#endif

/* ---------------------------------------------------------------------------------------------
 * Общий таймер-сэмплер: одно прерывание обслуживает все зарегистрированные энкодеры.
 * Слот освобождённого энкодера = nullptr (список не уплотняется, поэтому ISR можно не останавливать).
 * --------------------------------------------------------------------------------------------- */
static LinearEncoder *volatile s_enc[LE_MAX_ENCODERS];
static volatile int           s_enc_count = 0;      /* число занятых позиций с начала массива (включая пустые слоты) */
static uint64_t               s_next_alarm = 0;
static bool                   s_timer_ready = false;
static intr_handle_t          s_intr = nullptr;

static void IRAM_ATTR sampler_isr(void *)
{
    le_tmr_clear_intr();
    const uint64_t now = le_tmr_now();
    const uint32_t t   = (uint32_t)now;

    const int n = s_enc_count;
    for (int i = 0; i < n; i++) {
        LinearEncoder *e = s_enc[i];
        if (e) {
            e->isrUpdate(t);
        }
    }

    /* Следующее срабатывание отсчитываем от предыдущего номинала (без накопления дрейфа),
     * но если опоздали - не пытаемся "догонять". */
    uint64_t next = s_next_alarm + LE_SAMPLE_PERIOD_US;
    if ((int64_t)(next - now) <= 0) {
        next = now + LE_SAMPLE_PERIOD_US;
    }
    s_next_alarm = next;
    le_tmr_set_alarm(next);               /* бит разрешения alarm сбрасывается железом при срабатывании - взводим заново */
}

static esp_err_t sampler_start()
{
    if (s_timer_ready) {
        return ESP_OK;
    }
    le_tmr_config();
    le_tmr_counter_enable(true);

    /* Самопроверка: счётчик должен идти ~1 МГц (клок TG включён, APB = 80 МГц). Допуск +-15 %. */
    const int64_t  e0 = esp_timer_get_time();
    const uint64_t c0 = le_tmr_now();
    while (esp_timer_get_time() - e0 < 1000) { }
    const uint64_t c1 = le_tmr_now();
    const int64_t  e1 = esp_timer_get_time();
    const int64_t  dc = (int64_t)(c1 - c0);
    const int64_t  de = e1 - e0;
    if (dc < de * 85 / 100 || dc > de * 115 / 100) {
        le_tmr_counter_enable(false);
        return ESP_ERR_INVALID_STATE;
    }

    LE_TRY(le_tmr_intr_alloc(&s_intr, sampler_isr));
    s_next_alarm = le_tmr_now() + LE_SAMPLE_PERIOD_US;
    le_tmr_set_alarm(s_next_alarm);
    le_tmr_intr_enable();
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

    int slot = -1;
    for (int i = 0; i < LE_MAX_ENCODERS; i++) {
        LinearEncoder *e = s_enc[i];
        if (e) {
            if (e->_unit == cfg.pcnt_unit)               return ESP_ERR_INVALID_STATE;
        } else if (slot < 0) {
            slot = i;
        }
    }
    if (slot < 0)                                        return ESP_ERR_NO_MEM;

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
    const uint32_t t0 = (uint32_t)le_tmr_now();
    int16_t raw0 = 0;
    LE_TRY(pcnt_get_counter_value(unit, &raw0));

    _cfg  = cfg;
    _unit = cfg.pcnt_unit;
    _trk.reset(raw0, t0, LE_PCNT_LIMIT, cfg.speed_window_us / LE_SAMPLE_PERIOD_US);
    _pos_raw = 0;
    _origin  = 0;
    _box.init(0, 0, 0, t0);

    /* Регистрация в списке прерывания: сначала запись элемента, потом увеличение счётчика */
    s_enc[slot] = this;
    __sync_synchronize();
    if (slot >= s_enc_count) {
        s_enc_count = slot + 1;
    }

    _running = true;
    return ESP_OK;
}

void LinearEncoder::end()
{
    if (!_running) {
        return;
    }
    /* Слот просто обнуляется: ISR пропускает пустые слоты. Если прерывание в этот момент выполняется
     * на другом ядре, оно успеет обновить этот объект в последний раз - объект статический, это безопасно. */
    for (int i = 0; i < LE_MAX_ENCODERS; i++) {
        if (s_enc[i] == this) {
            s_enc[i] = nullptr;
        }
    }
    pcnt_counter_pause((pcnt_unit_t)_unit);
    _running = false;
}

void IRAM_ATTR LinearEncoder::isrUpdate(uint32_t t_us)
{
    _trk.update(le_read_pcnt(_unit), t_us);
    _pos_raw = _trk.pos;                 /* одиночная 32-битная запись - атомарна */
    _box.publish(_trk.pos, _trk.d_win, _trk.dt_win, t_us);
}

LinearEncoder::Snapshot LinearEncoder::snapshot() const
{
    const LeSnapBox::Copy c = _box.read();
    Snapshot s;
    s.counts         = (int32_t)((uint32_t)c.counts - (uint32_t)_origin);
    s.window_dcounts = c.d_win;
    s.window_dt_us   = c.dt_win;
    s.t_us           = c.t_us;
    return s;
}

float LinearEncoder::speedUmPerS(const Snapshot& s) const
{
    if (s.window_dt_us == 0) {
        return 0.0f;
    }
    return (float)s.window_dcounts * _cfg.um_per_count * 1.0e6f / (float)s.window_dt_us;
}
