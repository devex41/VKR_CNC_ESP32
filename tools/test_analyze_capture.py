#!/usr/bin/env python3
"""Тест разбора на синтетике:  python tools/test_analyze_capture.py"""
import numpy as np

from analyze_capture import analyze, read_captures

rng = np.random.default_rng(1)


def synth(freq, amp_um, decay=3.0, v=100e3, acc=1000e3):
    """Разгон - равномерно - торможение, после каждого рывка затухающие колебания; 1 мкм, 250 мкс +-30%."""
    t = np.cumsum(rng.uniform(175, 325, 16384)) * 1e-6
    ta = v / acc
    starts, a = [0.5, 0.5 + ta, 2.0, 2.0 + ta], [acc, -acc, -acc, acc]
    p = sum(0.5 * ai * np.clip(t - s, 0, None) ** 2 for s, ai in zip(starts, a))
    for s, ai in zip(starts, a):
        u = t - s
        on = u > 0
        p[on] += np.sign(ai) * amp_um * np.exp(-u[on] * decay) * np.sin(2 * np.pi * freq * u[on])
    return t, np.floor(p)


fails = 0
# частота, затухание 1/с (15 при 37 Гц - демпфирование около 6 %).
# Точность: по участку после остановки +-1 Гц; по всей записи только +-5 Гц, потому что начало и конец
# разгона складываются в противофазе или в фазе (при 140 Гц и разгоне 0.1 с гасят друг друга).
for freq, decay in ((23.0, 3.0), (37.0, 3.0), (71.0, 3.0), (140.0, 3.0), (37.0, 15.0), (55.0, 25.0)):
    t, p = synth(freq, 40.0, decay)
    for part in ((None, None), (2.2, 3.5)):   # вся запись и только после остановки
        pk = analyze(t, p, *part)[-1]
        ok = bool(pk) and abs(pk[0][0] - freq) < (5.0 if part[0] is None else 1.0)
        print(f"{freq:5.0f} Hz decay {decay:4.0f} {'full ' if part[0] is None else 'after'}: "
              + ", ".join(f"{f:.1f}/{v:.1f}um" for f, v in pk) + ("" if ok else "  FAIL"))
        fails += not ok

# без колебаний: то, что найдётся, - артефакт разгона; он должен быть мал рядом с настоящими пиками
t, p = synth(37.0, 0.0)
pk = analyze(t, p)[-1]
print("no oscillation:", ", ".join(f"{f:.1f}/{v:.1f}um" for f, v in pk) or "no peaks")
fails += any(v > 3.0 for _, v in pk)

log = ["noise", "# capture begin n=3 um_per_count=1.0000 gaps=0", "# t_us,pos_counts",
       "C,0,-5", "C,250,-5", "# stat junk", "C,500,-4", "# capture end"]
c = list(read_captures(log))
if len(c) != 1 or c[0]["p"] != [-5, -5, -4] or c[0]["t"][2] != 500e-6:
    print("FAIL parser", c)
    fails += 1

print("TESTS FAILED" if fails else "ALL TESTS PASSED")
raise SystemExit(1 if fails else 0)
