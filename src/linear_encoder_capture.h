#pragma once
/*
 * Запись положения на каждом опросе в буфер вызывающего (для поиска резонансов).
 * Без зависимостей от ESP-IDF. На отсчёт 4 байта: интервал времени и приращение.
 *
 * arm() -> пишем по кольцу -> положение ушло на trigger отсчётов -> дописываем буфер -> done().
 * В буфере остаётся до pretrigger отсчётов ДО срабатывания, остальное - после.
 */
#include <stdint.h>

struct LeSample {
    uint16_t dt_us; /* мкс с предыдущего отсчёта; 65535 = пауза не короче этого, ось времени неверна */
    int16_t  dpos;  /* приращение положения, отсчётов */
};

class LeCapture
{
public:
    void arm(LeSample *buf, uint32_t capacity, int32_t trigger, uint32_t pretrigger, int32_t pos, uint32_t t_us)
    {
        _buf = buf;
        _cap = capacity;
        _trigger = trigger;
        _pre = pretrigger < capacity ? pretrigger : capacity - 1;
        _head = _filled = _remain = 0;
        _arm_pos = _last_pos = pos;
        _last_t = t_us;
        _state = ARMED;
    }
    void stop() { _state = IDLE; }

    void push(int32_t pos, uint32_t t_us)
    {
        if (_state != ARMED && _state != RUNNING) return;

        uint32_t dt = t_us - _last_t;
        const int32_t d = (int32_t)((uint32_t)pos - (uint32_t)_last_pos);
        _last_t = t_us;
        _last_pos = pos;

        _buf[_head].dt_us = (uint16_t)(dt > 65535u ? 65535u : dt);
        _buf[_head].dpos = (int16_t)d; /* трекер гарантирует |d| <= 15000 */
        _head = (_head + 1 == _cap) ? 0 : _head + 1;
        if (_filled < _cap) _filled++;

        if (_state == ARMED) {
            const int32_t moved = (int32_t)((uint32_t)pos - (uint32_t)_arm_pos);
            if (moved >= _trigger || moved <= -_trigger) {
                _remain = _cap - (_pre ? _pre : 1);
                _state = _remain ? RUNNING : DONE;
            }
        } else if (--_remain == 0) {
            _state = DONE;
        }
    }

    bool triggered() const { return _state == RUNNING || _state == DONE; }
    bool done() const { return _state == DONE; }

    /* ---- чтение, только после done() ---- */
    uint32_t size() const { return _filled; }
    LeSample at(uint32_t i) const { return _buf[(_head + _cap - _filled + i) % _cap]; }
    int32_t firstPos() const /* положение в отсчёте 0 */
    {
        uint32_t p = (uint32_t)_last_pos;
        for (uint32_t i = 1; i < _filled; i++) p -= (uint32_t)(int32_t)at(i).dpos;
        return (int32_t)p;
    }

private:
    enum State { IDLE, ARMED, RUNNING, DONE };
    State _state = IDLE;
    LeSample *_buf = nullptr;
    uint32_t _cap = 0, _pre = 0, _head = 0, _filled = 0, _remain = 0, _last_t = 0;
    int32_t _trigger = 0, _arm_pos = 0, _last_pos = 0;
};
