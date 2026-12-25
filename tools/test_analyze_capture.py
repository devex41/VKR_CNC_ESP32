#!/usr/bin/env python3
"""Тест разбора на синтетике:  python tools/test_analyze_capture.py"""
import numpy as np

from analyze_capture import analyze, read_captures


def strongest(r):
    """Пики средних и высоких частот по убыванию амплитуды."""
    return sorted(r["peaks"]["mid"] + r["peaks"]["high"], key=lambda q: -q[1])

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
    for part in ((0.0, 10.0), (2.2, 3.5)):   # вся запись и только после остановки
        pk = strongest(analyze(t, p, *part))
        ok = bool(pk) and abs(pk[0][0] - freq) < (5.0 if part[0] == 0.0 else 1.0)
        print(f"{freq:5.0f} Hz decay {decay:4.0f} {'full ' if part[0] == 0.0 else 'after'}: "
              + ", ".join(f"{f:.1f}/{v:.1f}um" for f, v in pk) + ("" if ok else "  FAIL"))
        fails += not ok

# без колебаний: то, что найдётся, - артефакт разгона; он должен быть мал рядом с настоящими пиками
t, p = synth(37.0, 0.0)
pk = strongest(analyze(t, p))
print("no oscillation:", ", ".join(f"{f:.1f}/{v:.1f}um" for f, v in pk) or "no peaks")
fails += any(v > 3.0 for _, v in pk)

def cruise(v_um_s, seconds=4.1, start=0.5):
    """Покой, затем равномерный ход: биение винта 1 мм (+-20 мкм) и рябь 20 мкм пути (0.3 мкм)."""
    t = np.cumsum(rng.uniform(245, 255, int(seconds * 4000))) * 1e-6
    x = v_um_s * np.clip(t - start, 0, None)
    p = x + 20.0 * np.sin(2 * np.pi * x / 1000.0 + 1.0) + 0.3 * np.sin(2 * np.pi * x / 20.0)
    return t, np.floor(p)


# низкие: оборот винта на 60, 120, 240 мм/мин; высокие/средние: рябь 20 мкм пути
for mm_min in (60, 120, 180, 240):
    v = mm_min / 60.0 * 1000.0
    r = analyze(*cruise(v))
    rev, ripple = v / 1000.0, v / 20.0
    low = r["peaks"]["low"]
    hi = strongest(r)
    ok = (bool(low) and abs(low[0][0] - rev) < 0.1 and abs(low[0][1] - 20.0) < 2.0 and len(low) == 1
          and r["speed"] and abs(r["speed"] - v) < 0.02 * v
          and any(abs(f - ripple) < 1.5 for f, _ in hi))
    print(f"{mm_min:3d} mm/min: speed {r['speed'] / 1000:.3f} mm/s, low "
          + ", ".join(f"{f:.2f}Hz/{a:.1f}um" for f, a in low)
          + " | " + ", ".join(f"{f:.1f}Hz/{a:.2f}um" for f, a in hi[:3]) + ("" if ok else "  FAIL"))
    fails += not ok

# слабое колебание 63 Гц на ходу не должно теряться из-за резкого старта в той же записи
t, p = cruise(3000.0)
r = analyze(t, np.floor(p + 0.4 * np.sin(2 * np.pi * 63.0 * t) * (t > 0.5)))
found = any(abs(f - 63.0) < 1.5 for f, _ in r["peaks"]["mid"])
print("63 Hz 0.4um on the move:", "found" if found else "MISSING  FAIL")
fails += not found

# 30 мм/мин: оборот 0.5 Гц в 4 с не помещается 2.5 раза - пика быть не должно, но предел сообщается
r = analyze(*cruise(500.0))
print(f" 30 mm/min: low from {r['low']['fmin']:.2f} Hz:",
      ", ".join(f"{f:.2f}Hz/{a:.1f}um" for f, a in r["peaks"]["low"]) or "no peaks")
fails += not (r["low"]["fmin"] > 0.5 and not r["peaks"]["low"])

# покой после остановки: низкие считаются, ложных пиков нет
t = np.arange(0, 4.0, 250e-6)
r = analyze(t, np.full(len(t), 123.0))
fails += not (r["speed"] == 0.0 and not r["peaks"]["low"] and not strongest(r))

# участок целиком из разгона: низкие не считаются, а не выдают мусор
t = np.arange(0, 1.2, 250e-6)
r = analyze(t, np.floor(20000.0 * t ** 2))
print("acceleration only: low", "skipped" if r["low"] is None else "computed  FAIL")
fails += r["low"] is not None

log = ["noise", "# capture begin n=3 um_per_count=1.0000 gaps=0", "# t_us,pos_counts",
       "C,0,-5", "C,250,-5", "# stat junk", "C,500,-4", "# capture end"]
c = list(read_captures(log))
if len(c) != 1 or c[0]["p"] != [-5, -5, -4] or c[0]["t"][2] != 500e-6:
    print("FAIL parser", c)
    fails += 1

print("TESTS FAILED" if fails else "ALL TESTS PASSED")
raise SystemExit(1 if fails else 0)
