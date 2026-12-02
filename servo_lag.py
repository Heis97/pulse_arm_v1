"""
Разбор лога слежения (servo_logs/servo_*.csv, пишет PulseRobotExt при выключении servo и при смене режима).

    python servo_lag.py                      - последний файл в servo_logs
    python servo_lag.py servo_logs/a.csv ... - указанные файлы
    python servo_lag.py --plot               - ещё и графики (нужен matplotlib)

Цепочка внутри PulseApp:
    приём позы по TCP (rx) -> GUI-поток Qt -> цель в цикле servo (tgt) -> сглаживатель -> уставка servoj (set)
    -> контроллер и приводы -> фактические углы (act)
Для каждого звена считается задержка: сдвиг по времени, при котором один сигнал лучше всего совпадает с другим.
Задержка камеры и основного ПО (до отправки позы) здесь не видна.
"""
import glob
import os
import sys

import numpy as np


def load(path):
    h, rx = [], []
    with open(path, encoding="utf-8") as f:
        f.readline()
        for line in f:
            p = line.rstrip("\n").split(",")
            if p[0] == "h":
                h.append([float(v) for v in p[1:]])
            elif p[0] == "rx":
                try:
                    rx.append([float(p[1])] + [float(v) for v in p[6:12]])
                except ValueError:
                    pass
    h = np.array(h)
    rx = np.array(rx) if rx else np.zeros((0, 7))
    return h, rx


def stats(x, unit="мс", k=1000.0):
    x = np.asarray(x) * k
    if len(x) == 0:
        return "нет данных"
    return "медиана %.1f, 95%% %.1f, макс %.1f %s" % (np.median(x), np.percentile(x, 95), x.max(), unit)


def best_lag(t, a, b, max_lag=0.6, step=0.002):
    """b(t) ~ a(t - lag): задержка b относительно a, с; RMS расхождения при ней и без сдвига, град"""
    tg = np.arange(t[0] + max_lag, t[-1], step)
    if len(tg) < 50:
        return None
    B = np.stack([np.interp(tg, t, b[:, j]) for j in range(6)], 1)
    best = None
    for lag in np.arange(0.0, max_lag, step):
        A = np.stack([np.interp(tg - lag, t, a[:, j]) for j in range(6)], 1)
        e = float(np.sqrt(np.mean((A - B) ** 2)))
        if lag == 0.0:
            e0 = e
        if best is None or e < best[1]:
            best = (lag, e)
    return best[0], best[1], e0


def velocity(t, q, win=0.02):
    """скорость суставов, град/с, со сглаживанием по окну win"""
    tg = np.arange(t[0], t[-1], 0.001)
    Q = np.stack([np.interp(tg, t, q[:, j]) for j in range(q.shape[1])], 1)
    n = max(1, int(win / 0.001))
    k = np.ones(n) / n
    Qs = np.stack([np.convolve(Q[:, j], k, mode="same") for j in range(Q.shape[1])], 1)
    V = np.gradient(Qs, 0.001, axis=0)
    return V[n:-n] if len(V) > 2 * n else V


def analyze(path, plot=False):
    h, rx = load(path)
    print("=" * 78)
    print(os.path.basename(path))
    if len(h) < 100:
        print("  слишком короткий лог")
        return
    t = h[:, 0]
    direct, speed, queued = h[:, 1], h[:, 2], h[:, 3]
    tgt, sset, act = h[:, 5:11], h[:, 11:17], h[:, 17:23]
    print("  длительность %.1f с, тактов %d, режим: %s, speed %.2f"
          % (t[-1] - t[0], len(t), "жёсткий" if direct.mean() > 0.5 else "мягкий", np.median(speed)))

    # 1. цикл servo в PulseApp
    dt = np.diff(t)
    print("\n  цикл servo (опрос робота + досылка точек):", stats(dt))
    print("    пауз > 10 мс: %d, очередь контроллера пустела: %d раз (%.1f%% тактов)"
          % (int((dt > 0.010).sum()), int((queued <= 0).sum()), 100.0 * (queued <= 0).mean()))

    # 2. приход целей по TCP
    if len(rx) > 2:
        drx = np.diff(rx[:, 0])
        print("\n  приход поз по TCP:", stats(drx), "(основное ПО шлёт раз в 10 мс)")
        print("    пауз > 30 мс: %d" % int((drx > 0.030).sum()))
        # GUI-поток: от приёма до появления этой цели в цикле servo
        d_gui = []
        j0 = 0
        for r in rx:
            j = np.searchsorted(t, r[0], side="left")
            j = max(j, j0)
            while j < len(t) and t[j] - r[0] < 0.5:
                if np.max(np.abs(tgt[j] - r[1:7])) < 2e-4:
                    d_gui.append(t[j] - r[0])
                    j0 = j
                    break
                j += 1
        if d_gui:
            print("    приём -> цикл servo (через GUI-поток Qt):", stats(d_gui))
    else:
        print("\n  приход поз по TCP: нет данных")

    # 3. задержки звеньев
    rng = np.ptp(tgt, axis=0)
    print("\n  размах движения цели по суставам, град:", " ".join("%.1f" % v for v in rng))
    if rng.max() < 1.0:
        print("  цель почти не двигалась - задержки не оценить (подвигайте деталь)")
        return
    print("\n  задержка (сдвиг, при котором сигналы лучше всего совпадают; RMS расхождения со сдвигом / без):")
    for name, a, b in (("цель -> уставка (сглаживатель)", tgt, sset),
                       ("уставка -> факт (контроллер, приводы)", sset, act),
                       ("цель -> факт (всё в PulseApp)", tgt, act)):
        r = best_lag(t, a, b)
        if r is None:
            continue
        print("    %-40s %6.0f мс   (%.3f / %.3f град)" % (name, r[0] * 1000, r[1], r[2]))

    err = np.abs(tgt - act)
    print("\n  отставание факта от цели, град: макс по суставам", " ".join("%.2f" % v for v in err.max(0)))
    vt, va = velocity(t, tgt), velocity(t, act)
    print("  макс скорость, град/с:  цель", " ".join("%.0f" % v for v in np.abs(vt).max(0)))
    print("                          факт", " ".join("%.0f" % v for v in np.abs(va).max(0)))
    at = np.gradient(velocity(t, act, 0.04), 0.001, axis=0)
    print("  макс ускорение факта, град/с^2:", " ".join("%.0f" % v for v in np.abs(at).max(0)))

    if plot:
        import matplotlib.pyplot as plt
        j = int(np.argmax(rng))
        plt.figure(figsize=(12, 5))
        plt.plot(t, tgt[:, j], label="цель")
        plt.plot(t, sset[:, j], label="уставка")
        plt.plot(t, act[:, j], label="факт")
        if len(rx):
            plt.plot(rx[:, 0], rx[:, 1 + j], ".", ms=3, label="приём по TCP")
        plt.title("%s: сустав %d" % (os.path.basename(path), j + 1))
        plt.xlabel("с"); plt.ylabel("град"); plt.legend(); plt.grid(True)
        plt.show()


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    plot = "--plot" in sys.argv
    files = args or sorted(glob.glob(os.path.join("servo_logs", "servo_*.csv")))[-1:]
    if not files:
        print("нет файлов servo_logs/servo_*.csv")
        return
    for f in files:
        analyze(f, plot)


if __name__ == "__main__":
    main()
