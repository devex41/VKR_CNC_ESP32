#pragma once
/*
 * LinearEncoder - квадратурная оптическая линейка на ESP32 (PCNT + таймер с прерыванием).
 *
 * Версии ESP-IDF (проверено по заголовкам, см. STATE.md): 4.4.x (Arduino-ESP32 2.x), 5.4, 5.5.4 (pioarduino).
 *  - Счёт: "старый" драйвер driver/pcnt.h (есть в 4.4 и 5.x; в IDF 6 удалён - там нужен порт).
 *  - Сэмплер: свой таймер через hal/timer_ll.h (как StepTimer.cpp во FluidNC), БЕЗ драйверов
 *    driver/timer.h и gptimer: в IDF 5.x legacy-таймер делает abort() при старте, если в прошивку
 *    попал gptimer. Занимает таймер LE_TIMER_IDX группы LE_TIMER_GROUP (по умолчанию TG1/T0).
 *    TG0/T0 нельзя: он принадлежит шаговому движку FluidNC.
 *  - Снимок состояния - без блокировок (linear_encoder_snapshot.h), шаговое прерывание не задерживается.
 *
 * Пример:
 *     static LinearEncoder x;
 *     LinearEncoderConfig cfg;
 *     cfg.pin_a = 32;  cfg.pin_b = 33;  cfg.um_per_count = 1.0f;
 *     x.begin(cfg);
 *     ...
 *     float pos_mm = x.positionMm();           // из любого контекста, в т.ч. из ISR (см. ниже)
 */
#include <stdint.h>
#include "esp_err.h"
#include "linear_encoder_tracker.h"
#include "linear_encoder_snapshot.h"

/* ------- Общие настройки (можно переопределить через build_flags: -DLE_SAMPLE_PERIOD_US=250) ------- */
#ifndef LE_TIMER_GROUP
#define LE_TIMER_GROUP        1      /* группа таймеров 0/1. TG0/T0 занят шагами FluidNC. */
#endif
#ifndef LE_TIMER_IDX
#define LE_TIMER_IDX          0      /* таймер 0/1 внутри группы */
#endif
#ifndef LE_SAMPLE_PERIOD_US
#define LE_SAMPLE_PERIOD_US   100    /* период опроса PCNT, мкс. Один таймер обслуживает все энкодеры. Для FluidNC хватит 250. */
#endif
#ifndef LE_MAX_ENCODERS
#define LE_MAX_ENCODERS       4
#endif
#ifndef LE_ISR_LEVEL_FLAG
#define LE_ISR_LEVEL_FLAG     ESP_INTR_FLAG_LEVEL1   /* уровень 1: шаговое прерывание FluidNC (уровень 3) вытесняет сэмплер */
#endif
#define LE_PCNT_LIMIT         30000  /* пределы счётчика PCNT: +-30000 */

struct LinearEncoderConfig {
    int      pin_a           = -1;
    int      pin_b           = -1;
    float    um_per_count    = 1.0f;     /* цена одного отсчёта ПОСЛЕ декодирования x4, мкм */
    bool     invert          = false;    /* инвертировать направление */
    bool     pullup          = false;    /* внутренняя подтяжка к 3.3 В (для выходов с открытым коллектором) */
    uint32_t glitch_ns       = 100;      /* аппаратный фильтр помех, 0 - выключен, максимум ~12700 нс */
    int      pcnt_unit       = 0;        /* блок PCNT 0..7 (у каждого энкодера свой) */
    uint32_t speed_window_us = 20000;    /* окно усреднения скорости, мкс */
};

class LinearEncoder {
public:
    /* Атомарный снимок состояния. Целочисленный, поэтому годится для чтения из ISR. */
    struct Snapshot {
        int32_t  counts;          /* положение, отсчётов (относительно zero()) */
        int32_t  window_dcounts;  /* приращение за окно скорости */
        uint32_t window_dt_us;    /* длительность окна, мкс */
        uint32_t t_us;            /* метка времени опроса (счётчик таймера, мкс, переполняется за 71 мин) */
    };

    /* ESP_ERR_INVALID_STATE также возвращается, если тактовая частота таймера не ~1 МГц (самопроверка). */
    esp_err_t begin(const LinearEncoderConfig& cfg);
    void      end();
    bool      running() const { return _running; }

    /* ---- положение ---- */
    int32_t  counts() const { return (int32_t)((uint32_t)_pos_raw - (uint32_t)_origin); }   /* без блокировок, ISR-safe */
    float    positionUm() const { return (float)counts() * _cfg.um_per_count; }
    float    positionMm() const { return positionUm() * 0.001f; }
    void     zero()                      { _origin = _pos_raw; }                              /* текущее положение = 0 */
    void     setPositionCounts(int32_t c) { _origin = (int32_t)((uint32_t)_pos_raw - (uint32_t)c); }

    /* ---- скорость ---- */
    Snapshot snapshot() const;           /* ISR-safe, не блокируется */
    float    speedUmPerS(const Snapshot& s) const;
    float    speedMmPerS(const Snapshot& s) const { return speedUmPerS(s) * 0.001f; }
    float    speedUmPerS() const { return speedUmPerS(snapshot()); }
    float    speedMmPerS() const { return speedUmPerS() * 0.001f; }

    /* ---- преобразования ---- */
    float    countsToMm(int32_t c) const { return (float)c * _cfg.um_per_count * 0.001f; }
    int32_t  mmToCounts(float mm) const  { return (int32_t)(mm * 1000.0f / _cfg.um_per_count + (mm >= 0 ? 0.5f : -0.5f)); }
    float    umPerCount() const { return _cfg.um_per_count; }

    /* Служебное: вызывается из прерывания таймера. Не вызывать из пользовательского кода. */
    void isrUpdate(uint32_t t_us);

private:
    LinearEncoderConfig _cfg;
    int                 _unit    = 0;
    bool                _running = false;
    EncoderTracker      _trk;                    /* владеет прерывание */

    volatile int32_t    _pos_raw = 0;            /* положение от старта, пишет ISR (атомарная 32-бит запись) */
    volatile int32_t    _origin  = 0;            /* смещение нуля */

    LeSnapBox           _box;                    /* снимок для читателей, пишет ISR */
};
