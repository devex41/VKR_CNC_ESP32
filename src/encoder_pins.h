#pragma once
/*
 * ЕДИНСТВЕННОЕ место с пинами энкодеров. ВСЕ ЗНАЧЕНИЯ ПРИМЕРНЫЕ.
 * Аппаратную часть (разводку, буфер 5 В -> 3,3 В, выбор пинов) делает владелец проекта сам;
 * когда пины утверждены, их достаточно поправить здесь. Код модуля от них не зависит.
 *
 * По умолчанию - пины СТЕНДА (одна ось, как было при проверке на отладочной плате).
 * Для MKS DLC32 собирать с -DLE_PINS_DLC32 (build_flags в platformio.ini).
 */

struct EncoderPinDef {
    const char *name;   /* имя оси */
    int         a;      /* GPIO канала A */
    int         b;      /* GPIO канала B */
    int         unit;   /* блок PCNT 0..7 */
};

#if defined(LE_PINS_DLC32)
/* ПРИМЕРНО, не утверждено. Пины выбраны из заведомо входных линий разъёмов EXP1/EXP2/I2C платы. */
static const EncoderPinDef ENC_PINS[] = {
    { "x", 33, 18, 0 },
    { "y", 23, 19, 1 },
    { "z",  4, 22, 2 },
};
#else
/* Стенд: одна ось */
static const EncoderPinDef ENC_PINS[] = {
    { "x", 32, 33, 0 },
};
#endif

#define ENC_AXES ((int)(sizeof(ENC_PINS) / sizeof(ENC_PINS[0])))
