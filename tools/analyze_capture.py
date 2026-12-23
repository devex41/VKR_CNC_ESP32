#!/usr/bin/env python3
"""Спектр колебаний по записи энкодера (блоки "# capture begin ... # capture end" из лога serial).

  python tools/analyze_capture.py log.txt                  # все записи из лога
  python tools/analyze_capture.py log.txt --from 1.8 --to 3.5   # только участок, например после остановки

Нужен numpy; с matplotlib рядом с логом сохраняются графики PNG.
"""
import argparse
import re
import sys

import numpy as np

FS = 4000.0      # частота равномерной сетки, Гц
SIGMA_S = 0.02   # сглаживание, которым выделяется само перемещение; ниже ~15 Гц колебания подавляются
WIN_S = 0.5      # окно спектра (разрешение около 2 Гц)


def read_captures(lines):
    cap = None
    for line in lines:
        line = line.strip()
        if "# capture begin" in line:
            um = float(re.search(r"um_per_count=([\d.]+)", line).group(1))
            gaps = int(re.search(r"gaps=(\d+)", line).group(1))
            n = int(re.search(r" n=(\d+)", line).group(1))
            cap = {"um": um, "gaps": gaps, "n": n, "t": [], "p": []}
        elif "# capture end" in line and cap:
            yield cap
            cap = None
        elif cap:
            m = re.fullmatch(r"C,(\d+),(-?\d+)", line)
            if m:
                cap["t"].append(int(m.group(1)) * 1e-6)
                cap["p"].append(int(m.group(2)) * cap["um"])


def residual(t, p):
    """Равномерная сетка и вычитание плавного перемещения (гауссово сглаживание)."""
    grid = np.arange(t[0], t[-1], 1.0 / FS)
    pos = np.interp(grid, t, p)
    half = int(4 * SIGMA_S * FS)
    k = np.exp(-0.5 * (np.arange(-half, half + 1) / (SIGMA_S * FS)) ** 2)
    k /= k.sum()
    # на краях продолжаем прямой по конечной скорости, чтобы не получить ложный всплеск
    ext = np.pad(pos, half, mode="reflect", reflect_type="odd")
    return grid, pos, pos - np.convolve(ext, k, mode="valid")


def spectrum(res):
    """Наибольшая амплитуда по коротким окнам: разные толчки в записи не интерферируют."""
    n = min(len(res), int(WIN_S * FS))
    w = np.hanning(n)
    nfft = 1 << (int(np.ceil(np.log2(n))) + 3)
    starts = list(range(0, len(res) - n, n // 8)) + [len(res) - n]
    amp = np.zeros(nfft // 2 + 1)
    for s in starts:
        seg = res[s:s + n]
        amp = np.maximum(amp, 2.0 * np.abs(np.fft.rfft((seg - seg.mean()) * w, nfft)) / w.sum())
    return np.fft.rfftfreq(nfft, 1.0 / FS), amp


def peaks(f, amp, fmin=18.0, fmax=300.0, count=3, min_um=0.3, apart=4.0, rise=2.5):
    """Выделяющиеся локальные максимумы по убыванию амплитуды: [(Гц, мкм)].
    rise - во сколько раз пик выше медианы в полосе +-15 Гц (отсекает пологий спад от разгона)."""
    i = np.arange(1, len(amp) - 1)
    i = i[(amp[i] > amp[i - 1]) & (amp[i] >= amp[i + 1]) & (f[i] >= fmin) & (f[i] <= fmax) & (amp[i] >= min_um)]
    out = []
    for j in i[np.argsort(-amp[i])]:
        if amp[j] < rise * np.median(amp[(f > f[j] - 15.0) & (f < f[j] + 15.0)]):
            continue
        if all(abs(f[j] - q) >= apart for q, _ in out):
            out.append((float(f[j]), float(amp[j])))
        if len(out) == count:
            break
    return out


def analyze(t, p, t_from=None, t_to=None):
    grid, pos, res = residual(np.asarray(t), np.asarray(p))
    sel = (grid >= (t_from if t_from is not None else grid[0])) & (grid <= (t_to if t_to is not None else grid[-1]))
    if sel.sum() < FS * WIN_S:
        raise ValueError(f"участок короче {WIN_S} с")
    f, amp = spectrum(res[sel])
    return grid, pos, res, sel, f, amp, peaks(f, amp)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--from", dest="t_from", type=float, help="начало участка, с")
    ap.add_argument("--to", dest="t_to", type=float, help="конец участка, с")
    a = ap.parse_args()
    with open(a.log, encoding="utf-8", errors="replace") as fh:
        caps = list(read_captures(fh))
    if not caps:
        sys.exit("в логе нет полных блоков capture")
    for num, c in enumerate(caps, 1):
        print(f"--- запись {num}: {len(c['t'])} отсчётов, {c['t'][-1]:.2f} с")
        if len(c["t"]) != c["n"]:
            print(f"ВНИМАНИЕ: в логе {len(c['t'])} строк из {c['n']} - часть потеряна при передаче")
        if c["gaps"]:
            print(f"ВНИМАНИЕ: {c['gaps']} пауз опроса длиннее 65 мс, ось времени неверна")
        dt = np.diff(c["t"]) * 1e6
        print(f"интервал опроса, мкс: медиана {np.median(dt):.0f}, макс {dt.max():.0f}")
        grid, pos, res, sel, f, amp, pk = analyze(c["t"], c["p"], a.t_from, a.t_to)
        print("пики: " + (", ".join(f"{q:.1f} Гц ({v:.1f} мкм)" for q, v in pk) if pk else "нет"))
        if a.t_from is None:
            print("по всей записи частоты приблизительные; для точных задайте --from/--to после остановки (время - по графику)")
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            continue
        fig, ax = plt.subplots(3, 1, figsize=(10, 9))
        ax[0].plot(grid, pos / 1000.0); ax[0].set_ylabel("position, mm")
        ax[1].plot(grid[sel], res[sel]); ax[1].set_ylabel("residual, um"); ax[1].set_xlabel("t, s")
        m = f <= 300
        ax[2].plot(f[m], amp[m]); ax[2].set_ylabel("amplitude, um"); ax[2].set_xlabel("f, Hz")
        fig.tight_layout()
        name = f"{a.log}.capture{num}.png"
        fig.savefig(name, dpi=110); plt.close(fig)
        print("график:", name)


if __name__ == "__main__":
    main()
