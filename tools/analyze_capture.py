#!/usr/bin/env python3
"""Спектры по записи энкодера (блоки "# capture begin ... # capture end" из лога serial).

  python tools/analyze_capture.py log.txt                        # все записи из лога
  python tools/analyze_capture.py log.txt --from 1.6 --to 2.6    # только участок, например после остановки

Три диапазона:
  низкие   1-20 Гц    обороты винта, биение: отклонение от равномерного хода, на участке постоянной скорости
  средние  20-100 Гц  резонансы механики
  высокие  100-500 Гц мотор, шаг штрихов линейки

Для каждого пика при равномерном ходе печатается, через сколько пути он повторяется (скорость / частота):
период, не зависящий от скорости, - это периодика по пути, а не резонанс.
Нужен numpy; с matplotlib рядом с логом сохраняются графики PNG.
"""
import argparse
import re
import sys

import numpy as np

FS = 4000.0      # частота равномерной сетки, Гц
SIGMA_S = 0.02   # сглаживание, которым выделяется перемещение для средних и высоких частот
WIN_S = 0.5      # окно спектра средних и высоких (разрешение около 2 Гц)
LOW_MAX = 20.0
BANDS = (("mid", "средние", 20.0, 100.0), ("high", "высокие", 100.0, 500.0))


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


def smooth(x, sigma_s):
    """Гауссово сглаживание; на краях сигнал продолжается по конечной скорости."""
    half = min(int(4 * sigma_s * FS), len(x) - 1)
    k = np.exp(-0.5 * (np.arange(-half, half + 1) / (sigma_s * FS)) ** 2)
    k /= k.sum()
    ext = np.pad(x, half, mode="reflect", reflect_type="odd")
    n = 1 << int(np.ceil(np.log2(len(ext) + len(k))))
    full = np.fft.irfft(np.fft.rfft(ext, n) * np.fft.rfft(k, n), n)
    return full[2 * half:2 * half + len(x)]


def steady_segment(pos):
    """Самый длинный участок равномерного хода: (начало, конец, скорость мкм/с). Покой - вся запись, 0."""
    v = smooth(np.gradient(pos) * FS, 0.1)
    moving = np.abs(v) > 50.0
    if not moving.any():
        return 0, len(pos), 0.0
    med = float(np.median(v[moving]))
    good = np.abs(v - med) < 0.3 * abs(med)
    edges = np.flatnonzero(np.diff(np.concatenate(([0], good.view(np.int8), [0]))))
    if len(edges) == 0:
        return None
    a, b = max(zip(edges[::2], edges[1::2]), key=lambda r: r[1] - r[0])
    a, b = a + int(0.2 * FS), b - int(0.2 * FS)      # отступ от разгона и торможения
    return (int(a), int(b), med) if b - a >= FS else None


def low_spectrum(t, y, fmin):
    """Амплитуда синусоиды частоты f, подогнанной вместе с прямой (равномерным ходом), с весами Ханна.
    Обычное вычитание прямой с последующим БПФ искажает амплитуду, когда периодов в записи всего 2-4."""
    t = t - t.mean()
    w = np.hanning(len(t))
    freqs = np.arange(fmin, LOW_MAX + 2.0, 0.05)
    amp = np.empty(len(freqs))
    for i, f in enumerate(freqs):
        ph = 2 * np.pi * f * t
        m = np.column_stack((np.ones_like(t), t, np.cos(ph), np.sin(ph)))
        c = np.linalg.solve(m.T @ (m * w[:, None]), m.T @ (y * w))
        amp[i] = np.hypot(c[2], c[3])
    return freqs, amp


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


def peaks(f, amp, fmin, fmax, count=3, min_um=0.15, apart=4.0, rise=2.5, around=15.0):
    """Выделяющиеся локальные максимумы по убыванию амплитуды: [(Гц, мкм)].
    rise - во сколько раз пик выше медианы в полосе +-around Гц (отсекает пологий спад от разгона)."""
    i = np.arange(1, len(amp) - 1)
    i = i[(amp[i] > amp[i - 1]) & (amp[i] >= amp[i + 1]) & (f[i] >= fmin) & (f[i] <= fmax) & (amp[i] >= min_um)]
    out = []
    for j in i[np.argsort(-amp[i])]:
        if amp[j] < rise * np.median(amp[(f > f[j] - around) & (f < f[j] + around)]):
            continue
        if all(abs(f[j] - q) >= apart for q, _ in out):
            out.append((float(f[j]), float(amp[j])))
        if len(out) == count:
            break
    return out


def analyze(t, p, t_from=None, t_to=None):
    t, p = np.asarray(t), np.asarray(p, dtype=float)
    grid = np.arange(t[0], t[-1], 1.0 / FS)
    pos = np.interp(grid, t, p)
    res = pos - smooth(pos, SIGMA_S)
    sel = (grid >= (t_from if t_from is not None else grid[0])) & (grid <= (t_to if t_to is not None else grid[-1]))
    if sel.sum() < FS * WIN_S:
        raise ValueError(f"участок короче {WIN_S} с")
    r = {"grid": grid, "pos": pos, "res": res, "sel": sel, "speed": None, "low": None, "peaks": {}}

    idx = np.flatnonzero(sel)
    seg = steady_segment(pos[idx])
    if seg:
        a, b, speed = seg
        part = idx[a:b]
        step = 10                                            # 400 Гц для низких частот достаточно
        m = len(part) // step * step
        tl = grid[part][:m].reshape(-1, step).mean(axis=1)
        pl = pos[part][:m].reshape(-1, step).mean(axis=1)
        fmin = max(0.5, 2.5 / (tl[-1] - tl[0]))              # нужно хотя бы 2.5 периода
        line = np.polyfit(tl, pl, 1)
        dev = pl - np.polyval(line, tl)
        r["speed"] = float(line[0]) if speed else 0.0        # наклон прямой точнее медианы скорости
        f, amp = low_spectrum(tl, pl - pl.mean(), fmin)
        # меньше 1 мкм здесь - в основном "утечка" от того, что длиннее записи
        pk = peaks(f, amp, fmin, LOW_MAX, min_um=1.0, apart=1.0, rise=2.0, around=LOW_MAX)
        pk = [q for q in pk if q[1] >= 0.1 * pk[0][1]]
        r["low"] = {"t": tl, "dev": dev, "f": f, "amp": amp, "fmin": fmin}
        r["peaks"]["low"] = pk

    # Без --from/--to: равномерный ход, чтобы резкий старт или остановка не забивали весь диапазон
    if t_from is None and t_to is None and seg and seg[1] - seg[0] >= FS * WIN_S:
        fast = idx[seg[0]:seg[1]]
    else:
        fast = idx
    r["fast_range"] = (float(grid[fast[0]]), float(grid[fast[-1]]))
    f, amp = spectrum(res[fast])
    r["f"], r["amp"] = f, amp
    for key, _, lo, hi in BANDS:
        r["peaks"][key] = peaks(f, amp, lo, hi)
    return r


def path_text(speed, f):
    if not speed:
        return ""
    um = abs(speed) / f
    return f", каждые {um / 1000:.2f} мм" if um >= 500 else f", каждые {um:.1f} мкм"


def report(r):
    def fmt(pk):
        return "; ".join(f"{f:.1f} Гц ({a:.1f} мкм{path_text(r['speed'], f)})" for f, a in pk) or "нет"

    if r["low"]:
        low = r["low"]
        state = f"{abs(r['speed']) / 1000:.2f} мм/с" if r["speed"] else "каретка стоит"
        print(f"участок для низких: {low['t'][0]:.2f}-{low['t'][-1]:.2f} с, {state}")
        half = (np.percentile(low["dev"], 99) - np.percentile(low["dev"], 1)) / 2
        print(f"низкие {low['fmin']:.1f}-{LOW_MAX:.0f} Гц (отклонение от равномерного хода +-{half:.1f} мкм): "
              + fmt(r["peaks"]["low"]))
        if not r["peaks"]["low"] and half > 3.0:
            print(f"  отклонение есть, но пиков нет: вероятно, период длиннее {1 / low['fmin']:.1f} с - "
                  "возьмите скорость побольше")
    else:
        print("низкие: не считаются, на участке нет хотя бы 1.4 с равномерного хода или покоя")
    print("участок для средних и высоких: %.2f-%.2f с" % r["fast_range"])
    for key, name, lo, hi in BANDS:
        print(f"{name} {lo:.0f}-{hi:.0f} Гц: " + fmt(r["peaks"][key]))


def plot(r, name):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(14, 11))
    gs = fig.add_gridspec(4, 3)
    grid, sel = r["grid"], r["sel"]
    ax = fig.add_subplot(gs[0, :]); ax.plot(grid, r["pos"] / 1000.0); ax.set_ylabel("position, mm")
    ax = fig.add_subplot(gs[1, :]); ax.set_ylabel("from straight line, um"); ax.set_xlim(grid[0], grid[-1])
    if r["low"]:
        ax.plot(r["low"]["t"], r["low"]["dev"])
    ax = fig.add_subplot(gs[2, :]); ax.plot(grid[sel], r["res"][sel]); ax.set_xlim(grid[0], grid[-1])
    ax.axvspan(*r["fast_range"], alpha=0.08, color="green")    # участок спектров mid и high
    inside = (grid >= r["fast_range"][0]) & (grid <= r["fast_range"][1])
    lim = 1.3 * max(np.abs(r["res"][inside]).max(), 1.0)       # всплеск на старте не должен сжимать масштаб
    ax.set_ylim(-lim, lim)
    ax.set_ylabel("fast residual, um"); ax.set_xlabel("t, s")

    panels = [("low", "low", 0.0, LOW_MAX)] + [(k, k, lo, hi) for k, _, lo, hi in BANDS]
    for col, (key, title, lo, hi) in enumerate(panels):
        ax = fig.add_subplot(gs[3, col])
        ax.set_title(f"{title}: {lo:.0f}-{hi:.0f} Hz"); ax.set_xlabel("f, Hz"); ax.set_xlim(lo, hi)
        if key == "low" and not r["low"]:
            continue
        f, amp = (r["low"]["f"], r["low"]["amp"]) if key == "low" else (r["f"], r["amp"])
        m = (f >= lo) & (f <= hi)
        ax.plot(f[m], amp[m]); ax.set_ylim(bottom=0)
        for q, a in r["peaks"].get(key, []):
            ax.annotate(f"{q:.1f}", (q, a), ha="center", va="bottom", fontsize=8)
    fig.axes[-3].set_ylabel("amplitude, um")
    fig.tight_layout()
    fig.savefig(name, dpi=100)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--from", dest="t_from", type=float, help="начало участка, с")
    ap.add_argument("--to", dest="t_to", type=float, help="конец участка, с")
    a = ap.parse_args()
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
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
        r = analyze(c["t"], c["p"], a.t_from, a.t_to)
        report(r)
        if a.t_from is None:
            print("колебания после остановки здесь не учтены: задайте --from/--to на участок после неё")
        try:
            name = f"{a.log}.capture{num}.png"
            plot(r, name)
            print("график:", name)
        except ImportError:
            print("графика нет: не установлен matplotlib")


if __name__ == "__main__":
    main()
