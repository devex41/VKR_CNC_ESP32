#pragma once
/*
 * LinearEncoder - квадратурная оптическая линейка на ESP32.
 *
 * Счёт x4 ведёт аппаратный PCNT (новый драйвер driver/pulse_cnt.h, ESP-IDF 5.x), периодический
 * esp_timer (диспетчеризация в задачу) переносит приращения в 32-битное положение и считает скорость.
 * Аппаратные таймеры групп (TIMERG0/1) не используются - шаговому таймеру FluidNC ничего не мешает.
 *
 * Два способа читать положение:
 *   counts()    - значение последнего опроса: без блокировок, можно из прерывания, возраст до периода опроса;
 *   countsNow() - свежее чтение счётчика: только из задачи (не из ISR), не зависит от периода опроса.
 *
 * Пример:
 *     static LinearEncoder x;
 *     LinearEncoderConfig cfg;
 *     cfg.pin_a = 32;  cfg.pin_b = 33;
 *     x.begin(cfg);
 *     float pos_mm = x.countsToMm(x.countsNow());
 */
#include <stdint.h>
#include "driver/pulse_cnt.h"
#include "esp_err.h"
#include "linear_encoder_capture.h"
#include "linear_encoder_tracker.h"

/* ------- Общие настройки (-D...) ------- */
#ifndef LE_SAMPLE_PERIOD_US
#define LE_SAMPLE_PERIOD_US 250 /* период опроса по умолчанию; меняется setSamplePeriodUs() */
#endif
#define LE_MIN_PERIOD_US 50     /* нижний предел периодического esp_timer */
#ifndef LE_MAX_ENCODERS
#define LE_MAX_ENCODERS 4
#endif
#define LE_PCNT_LIMIT 30000     /* пределы счётчика PCNT: +-30000 */

struct LinearEncoderConfig
{
    int pin_a = -1;
    int pin_b = -1;
    float um_per_count = 1.0f;        /* цена одного отсчёта ПОСЛЕ декодирования x4, мкм */
    bool invert = false;              /* инвертировать направление */
    bool pullup = true;               /* внутренняя подтяжка к 3.3 В (прежний драйвер включал её всегда) */
    uint32_t glitch_ns = 100;         /* аппаратный фильтр помех, 0 - выключен, максимум 12700 нс */
    uint32_t speed_window_us = 20000; /* окно усреднения скорости, мкс */
};

/* Диагностика опроса: по ней решать, хватает ли esp_timer. */
struct LinearEncoderSamplerStats
{
    uint32_t ticks;     /* число опросов */
    uint32_t min_dt_us; /* интервалы между опросами */
    uint32_t avg_dt_us;
    uint32_t max_dt_us;
    uint32_t late;      /* интервалов длиннее двух периодов */
    uint32_t max_cb_us; /* самая долгая обработка опроса */
};

class LinearEncoder
{
public:
    /* Согласованный снимок состояния на момент последнего опроса. */
    struct Snapshot
    {
        int32_t counts;         /* положение, отсчётов (относительно zero()) */
        int32_t window_dcounts; /* приращение за окно скорости */
        uint32_t window_dt_us;  /* фактическая длительность окна, мкс */
        uint32_t t_us;          /* метка времени опроса (esp_timer, мкс, переполняется за 71 мин) */
    };

    esp_err_t begin(const LinearEncoderConfig &cfg);
    void end();
    bool running() const { return _running; }

    /* ---- положение ---- */
    int32_t counts() const { return (int32_t)((uint32_t)_pos_raw - (uint32_t)_origin); } /* ISR-safe */
    int32_t countsNow() const;                                                           /* не из ISR */
    float positionUm() const { return (float)counts() * _cfg.um_per_count; }
    float positionMm() const { return positionUm() * 0.001f; }
    void zero() { setPositionCounts(0); }  /* не из ISR */
    void setPositionCounts(int32_t c);     /* не из ISR */

    /* ---- скорость ---- */
    Snapshot snapshot() const; /* не из ISR */
    float speedUmPerS(const Snapshot &s) const;
    float speedMmPerS(const Snapshot &s) const { return speedUmPerS(s) * 0.001f; }
    float speedUmPerS() const { return speedUmPerS(snapshot()); }
    float speedMmPerS() const { return speedUmPerS() * 0.001f; }

    /* ---- запись каждого опроса (резонансы); буфер принадлежит вызывающему ---- */
    /* Начать запись, когда положение уйдёт на trigger_counts (0 - со следующего опроса). */
    esp_err_t startCapture(LeSample *buf, uint32_t capacity, int32_t trigger_counts, uint32_t pretrigger);
    void stopCapture(); /* после возврата буфер больше не пишется */
    bool captureTriggered() const;
    bool captureDone() const;
    const LeCapture &capture() const { return _cap; } /* читать только после captureDone() */
    int32_t captureStartCounts() const;               /* положение первого отсчёта относительно zero() */

    /* Наибольшее приращение между опросами с begin(); потеря счёта - от LE_PCNT_LIMIT/2. */
    int32_t maxStepCounts() const;

    /* ---- преобразования ---- */
    float countsToMm(int32_t c) const { return (float)c * _cfg.um_per_count * 0.001f; }
    int32_t mmToCounts(float mm) const { return (int32_t)(mm * 1000.0f / _cfg.um_per_count + (mm >= 0 ? 0.5f : -0.5f)); }
    float umPerCount() const { return _cfg.um_per_count; }

    /* ---- общий опрос всех энкодеров ---- */
    static esp_err_t setSamplePeriodUs(uint32_t period_us); /* >= LE_MIN_PERIOD_US, можно на ходу */
    static uint32_t samplePeriodUs();
    static LinearEncoderSamplerStats samplerStats(bool reset);

private:
    static void samplerCallback(void *);
    void release(); /* освобождает ресурсы PCNT */

    LinearEncoderConfig _cfg;
    bool _running = false;
    EncoderTracker _trk; /* под общим спинлоком */
    LeCapture _cap;      /* под общим спинлоком, после done() только чтение */
    uint32_t _t_us = 0;  /* время последнего опроса, под спинлоком */

    pcnt_unit_handle_t _unit = nullptr;
    pcnt_channel_handle_t _chan[2] = {nullptr, nullptr};

    volatile int32_t _pos_raw = 0; /* положение от старта на момент опроса */
    volatile int32_t _origin = 0;  /* смещение нуля */
};
