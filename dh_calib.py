"""
Уточнение DH-параметров RC5 по данным лазерной калибровки TCP и (необязательно) кадрам hand-eye.

Данные:
  - лазер: laser_tcp_runs/debug_*.json (копии отладки каждого запуска laser_tcp.py, режим "axial"):
    в каждом касании записаны углы суставов, а в уравнениях - направления и константы;
  - hand-eye: папки вида navig_fl_cal_1311 из основного ПО: имя файла - углы суставов (град, через запятую),
    внутри - матрица 4x4 маркера в системе камер (мм).

Модель: номинальные DH контроллера (как в rc5_reach.RC5_DH, позы контроллера совпадают с ними до 0.05 мм)
плюс поправки: нули суставов 2-6 и скрутки alpha 1-5 (по умолчанию), с --full ещё длины a2..a5 и d2..d5.
Неизвестные каждого набора данных подбираются вместе с поправками:
  - лазерный запуск: TCP во фланце и центр лучей (6);
  - набор hand-eye: маркер во фланце и база робота в системе камер (12).
Поправки сустава 1 и последнего звена не подбираются: они неотличимы от положения базы / TCP / маркера.

Запуск (в папке pulse_arm_v1):
    python dh_calib.py                                  # все laser_tcp_runs/*.json
    python dh_calib.py --handeye navig_fl_cal_1311      # плюс кадры hand-eye (можно несколько папок)
    python dh_calib.py --laser "laser_tcp_runs/*.json" --full
Нужен только numpy.

Результат: таблица DH (в формате get_param_rc5() Python и real_dh в RobotFrame.cs основного ПО),
невязки до/после и проверка на отложенных наборах (каждый набор по очереди исключается из подбора).
Сохраняется в dh_calib_result.json.
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

# номинальные DH контроллера: alpha (рад), a (мм), d (мм); theta = q + offset
NOM_DH = [
    (1.570796, 0.0, 172.5),
    (0.0, -405.0, 156.0),
    (0.0, -372.2, -148.5),
    (1.570796, 0.0, 139.8),
    (-1.570796, 0.0, 139.8),
    (0.0, 0.0, 139.8),
]
# "реальные" DH из PulseUtil.get_param_rc5_0525_00_00003 (для сравнения): alpha, a (м), d (м), offset
REAL_DH_PULSEUTIL = [
    [1.57076, -0.00316453, 0.172515, -0.00521167],
    [0.00474843, -0.405234, 0.156134, -0.00815129],
    [0.00250139, -0.371217, -0.148534, 0.00631864],
    [1.57062, -0.00310482, 0.139763, -0.00083325],
    [-1.57085, 0.00456482, 0.139429, -0.00064089],
    [0, 0, 0.141079, 0],
]

W_ROT = 100.0           # мм на радиан для поворотной части невязок hand-eye


# ---------------- кинематика ----------------
def table_from(dp):
    """dp: поправки (4 x 6): dtheta, dalpha, da, dd -> таблица [(alpha, a, d, offset)]"""
    return [(NOM_DH[i][0] + dp[1][i], NOM_DH[i][1] + dp[2][i], NOM_DH[i][2] + dp[3][i], dp[0][i]) for i in range(6)]


def fk(q, table):
    M = np.eye(4)
    for i in range(6):
        al, a, d, off = table[i]
        th = q[i] + off
        c, s, ca, sa = math.cos(th), math.sin(th), math.cos(al), math.sin(al)
        M = M @ np.array([[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s], [0, sa, ca, d], [0, 0, 0, 1.0]])
    return M


def rotvec(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    ang = math.acos(c)
    if ang < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if ang > math.pi - 1e-6:
        w, V = np.linalg.eigh((R + R.T) / 2)
        return V[:, np.argmax(w)] * ang
    return v / (2 * math.sin(ang)) * ang


def from_rotvec(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def T6(x):
    M = np.eye(4)
    M[:3, :3] = from_rotvec(x[:3])
    M[:3, 3] = x[3:6]
    return M


# ---------------- загрузка ----------------
def load_laser(fn):
    d = json.load(open(fn, encoding="utf-8"))
    if not d.get("passes"):
        return None
    T = [t for t in d.get("touches", []) if t.get("label") and "joints_deg" in t]
    P = d["passes"][-1]
    A, b, labels = np.array(P["A"]), np.array(P["b"]), P["labels"]
    if not labels or len(labels) != len(b):
        return None
    groups = []
    for t in T:
        pair = ("поперёк" in t["label"]) or ("вдоль луча" in t["label"])
        if groups and groups[-1][0] == t["label"] and pair and len(groups[-1][1]) < 2:
            groups[-1][1].append(t)
        else:
            groups.append((t["label"], [t]))
    gi = {}
    for g in groups:
        gi.setdefault(g[0], []).append(g[1])
    rows, used = [], {}
    for i, lb in enumerate(labels):
        k = used.get(lb, 0)
        used[lb] = k + 1
        if lb not in gi or k >= len(gi[lb]):
            return None
        ts = gi[lb][k]
        dirv = -A[i, 3:6]
        p_old = np.mean([np.array(t["flange_mm"])[:3, 3] for t in ts], axis=0)
        rows.append((dirv, [np.radians(t["joints_deg"]) for t in ts], b[i] + dirv @ p_old))
    for lb in gi:                                   # контрольный замер сверху в конце
        if lb.startswith("контроль"):
            base = lb.replace("контроль сверху", "сверху")
            if base in labels:
                j = labels.index(base)
                ts = gi[lb][0]
                rows.append((rows[j][0], [np.radians(t["joints_deg"]) for t in ts], rows[j][2]))
    r = d.get("result") or {}
    x0 = np.r_[r.get("tcp_mm", d.get("tcp_guess_mm", [0, 0, 0])), r.get("center_mm", [0, 0, 0])]
    return {"kind": "laser", "name": os.path.basename(fn), "rows": rows, "x0": np.asarray(x0, float), "n": 6}


def load_handeye(folder):
    Ms, Qs = [], []
    for f in sorted(glob.glob(os.path.join(folder, "*.txt"))):
        try:
            q = [float(v) for v in os.path.basename(f)[:-4].split(",")]
            vals = open(f, encoding="utf-8-sig").read().split()
            M = np.array([float(v) for v in vals[2:18]]).reshape(4, 4)
        except Exception:
            continue
        if len(q) >= 6:
            Ms.append(M)
            Qs.append(np.radians(q[:6]))
    if len(Ms) < 4:
        return None
    return {"kind": "handeye", "name": os.path.basename(os.path.normpath(folder)), "Ms": Ms, "Qs": Qs, "n": 12}


def init_handeye(ds, table):
    """начальное приближение: поворот маркера во фланце по относительным движениям (A X = X B)"""
    F = [fk(q, table) for q in ds["Qs"]]
    Ms = ds["Ms"]
    al, be = [], []
    for i in range(len(F)):
        for j in range(i + 1, len(F)):
            A = np.linalg.inv(F[i]) @ F[j]
            B = np.linalg.inv(Ms[i]) @ Ms[j]
            a, b = rotvec(A[:3, :3]), rotvec(B[:3, :3])
            if np.linalg.norm(a) > 0.05:
                al.append(a)
                be.append(b)
    H = np.array(be).T @ np.array(al)
    U, S, Vt = np.linalg.svd(H)
    R = Vt.T @ np.diag([1, 1, np.linalg.det(Vt.T @ U.T)]) @ U.T
    X = np.eye(4)
    X[:3, :3] = R
    Y = Ms[0] @ np.linalg.inv(F[0] @ X)
    return np.r_[rotvec(X[:3, :3]), 0, 0, 0, rotvec(Y[:3, :3]), Y[:3, 3]]


# ---------------- невязки ----------------
def residuals_ds(ds, x, table, sig):
    out = []
    if ds["kind"] == "laser":
        t, C = x[:3], x[3:6]
        for dirv, qs, k in ds["rows"]:
            Fs = [fk(q, table) for q in qs]
            p = np.mean([F[:3, 3] for F in Fs], axis=0)
            R = Fs[0][:3, :3]
            out.append((dirv @ (p + R @ t) - dirv @ C - k) / sig["laser"])
    else:
        X, Y = T6(x[:6]), T6(x[6:12])
        for M, q in zip(ds["Ms"], ds["Qs"]):
            E = np.linalg.inv(Y @ fk(q, table) @ X) @ M
            out += list(E[:3, 3] / sig["he_pos"]) + list(rotvec(E[:3, :3]) * W_ROT / (sig["he_rot"] * W_ROT))
    return out


def unpack(z, spec):
    dp = np.zeros((4, 6))
    for (kind, j), v in zip(spec, z):
        dp[kind][j] = v
    return dp


def solve(datasets, spec, x_ds, sig, fix_dh=None, ridge=None, iters=40, log=None):
    """Левенберг-Марквардт; fix_dh - заданные поправки (подбираются только параметры наборов)"""
    nd = 0 if fix_dh is not None else len(spec)
    z = np.r_[np.zeros(nd), np.concatenate(x_ds)] if nd else np.concatenate(x_ds)
    sizes = [ds["n"] for ds in datasets]

    def res(z):
        dp = fix_dh if fix_dh is not None else unpack(z[:nd], spec)
        table = table_from(dp)
        out, k = [], nd
        for ds, n in zip(datasets, sizes):
            out += residuals_ds(ds, z[k:k + n], table, sig)
            k += n
        if nd and ridge is not None:
            out += list(z[:nd] / ridge)
        return np.array(out)

    lam = 1e-3
    r = res(z)
    cost = r @ r
    for it in range(iters):
        J = np.zeros((len(r), len(z)))
        for i in range(len(z)):
            h = 1e-6 if i < nd and spec[i][0] < 2 else 1e-4
            zz = z.copy()
            zz[i] += h
            J[:, i] = (res(zz) - r) / h
        g = J.T @ r
        Hm = J.T @ J
        improved = False
        for _ in range(10):
            try:
                step = -np.linalg.solve(Hm + lam * np.diag(np.diag(Hm) + 1e-9), g)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            r2 = res(z + step)
            c2 = r2 @ r2
            if c2 < cost:
                z, r, lam = z + step, r2, max(lam / 3, 1e-9)
                improved = cost - c2 > 1e-10 * cost
                cost = c2
                break
            lam *= 10
        if log:
            log(it, math.sqrt(cost / len(r)))
        if not improved:
            break
    dp = fix_dh if fix_dh is not None else unpack(z[:nd], spec)
    xs, k = [], nd
    for n in sizes:
        xs.append(z[k:k + n])
        k += n
    return dp, xs


def report(datasets, dp, xs, sig):
    """СКО по наборам в мм (и град для hand-eye)"""
    table = table_from(dp)
    out = []
    for ds, x in zip(datasets, xs):
        r = np.array(residuals_ds(ds, x, table, {"laser": 1, "he_pos": 1, "he_rot": 1}))
        if ds["kind"] == "laser":
            out.append("%.3f мм" % math.sqrt(np.mean(r ** 2)))
        else:
            r = r.reshape(-1, 6)
            pos = np.linalg.norm(r[:, :3], axis=1)
            rot = np.degrees(np.linalg.norm(r[:, 3:], axis=1))
            out.append("%.3f мм / %.3f°" % (math.sqrt(np.mean(pos ** 2)), math.sqrt(np.mean(rot ** 2))))
    return out


def init_x(ds, table):
    return ds["x0"].copy() if ds["kind"] == "laser" else init_handeye(ds, table)


def fit_sets_only(datasets, dp, sig):
    table = table_from(dp)
    return solve(datasets, [], [init_x(ds, table) for ds in datasets], sig, fix_dh=dp)


def main():
    ap = argparse.ArgumentParser(description="уточнение DH RC5 по лазерной калибровке и hand-eye")
    ap.add_argument("--laser", default="laser_tcp_runs/*.json", help="маска файлов отладки лазерных запусков")
    ap.add_argument("--handeye", nargs="*", default=[], help="папки кадров hand-eye (имя файла = углы суставов)")
    ap.add_argument("--full", action="store_true", help="подбирать ещё длины a2..a5 и d2..d5")
    ap.add_argument("--sigma-laser", type=float, default=0.03, help="шум лазерных уравнений, мм")
    ap.add_argument("--sigma-he-pos", type=float, default=0.15, help="шум положения маркера hand-eye, мм")
    ap.add_argument("--sigma-he-rot", type=float, default=0.05, help="шум поворота маркера hand-eye, град")
    ap.add_argument("--no-cv", action="store_true", help="без проверки на отложенных наборах")
    ap.add_argument("--out", default="dh_calib_result.json")
    a = ap.parse_args()

    sig = {"laser": a.sigma_laser, "he_pos": a.sigma_he_pos, "he_rot": math.radians(a.sigma_he_rot)}
    datasets = []
    for f in sorted(glob.glob(a.laser)):
        ds = load_laser(f)
        if ds:
            datasets.append(ds)
        else:
            print("пропущен (нет данных для подбора):", f)
    for folder in a.handeye:
        ds = load_handeye(folder)
        if ds:
            datasets.append(ds)
        else:
            print("пропущена папка hand-eye (меньше 4 кадров):", folder)
    if not datasets:
        print("нет данных")
        return 1
    print("наборов: %d (лазер %d, hand-eye %d)" % (len(datasets), sum(d["kind"] == "laser" for d in datasets),
                                                 sum(d["kind"] == "handeye" for d in datasets)))

    TH, AL, A_, D_ = 0, 1, 2, 3
    spec = [(TH, j) for j in range(1, 6)] + [(AL, j) for j in range(0, 5)]
    if a.full:
        spec += [(A_, j) for j in (1, 2, 3, 4)] + [(D_, j) for j in (1, 2, 3, 4)]
    # мягкое ограничение: поправки порядка 1 град / 3 мм, чтобы плохо определённые не уходили в бессмыслицу
    ridge = np.array([math.radians(3.0) if k < 2 else 5.0 for k, j in spec])

    zero = np.zeros((4, 6))
    _, xs0 = fit_sets_only(datasets, zero, sig)
    before = report(datasets, zero, xs0, sig)

    real_dp = np.zeros((4, 6))
    for i in range(6):
        al, am, dm, off = REAL_DH_PULSEUTIL[i]
        if i < 5:
            real_dp[0][i] = off
            real_dp[1][i] = al - NOM_DH[i][0]
            real_dp[2][i] = am * 1000 - NOM_DH[i][1]
            real_dp[3][i] = dm * 1000 - NOM_DH[i][2]
    _, xs_r = fit_sets_only(datasets, real_dp, sig)
    real_rep = report(datasets, real_dp, xs_r, sig)

    print("подбор %d поправок..." % len(spec))
    table0 = table_from(zero)
    dp, xs = solve(datasets, spec, [init_x(ds, table0) for ds in datasets], sig, ridge=ridge,
                   log=lambda it, rms: print("  итерация %d, СКО (в единицах шума) %.3f" % (it + 1, rms)))
    after = report(datasets, dp, xs, sig)

    cv = ["-"] * len(datasets)
    if not a.no_cv and len(datasets) > 1:
        print("проверка на отложенных наборах...")
        for k in range(len(datasets)):
            tr = [d for i, d in enumerate(datasets) if i != k]
            dpk, _ = solve(tr, spec, [init_x(d, table0) for d in tr], sig, ridge=ridge)
            _, xk = fit_sets_only([datasets[k]], dpk, sig)
            cv[k] = report([datasets[k]], dpk, xk, sig)[0]

    print("\nНевязки по наборам (СКО):")
    print("  %-34s %-20s %-20s %-20s %-20s" % ("набор", "номинал", "real DH PulseUtil", "уточнённые DH", "отложенный"))
    for i, ds in enumerate(datasets):
        print("  %-34s %-20s %-20s %-20s %-20s" % (ds["name"][:34], before[i], real_rep[i], after[i], cv[i]))

    names = ["dθ", "dα", "da", "dd"]
    print("\nПоправки к номиналу:")
    for (k, j), v in zip(spec, [dp[k][j] for k, j in spec]):
        print("  %s%d = %s" % (names[k], j + 1, ("%+.4f°" % math.degrees(v)) if k < 2 else ("%+.3f мм" % v)))

    table = table_from(dp)
    print("\nPython (как get_param_rc5(): [alpha, a (м), d (м), смещение угла (рад)]):")
    print("    aadt = [")
    for al, aa, dd, off in table:
        print("        [%.8f, %.8f, %.8f, %.8f]," % (al, aa / 1000, dd / 1000, off))
    print("    ]")
    print("\nC# (RobotFrame.comp_forv_kinem, RC5, real_dh: {theta, alpha, a (мм), d (мм)}):")
    print("    dh_params = new double[][] {")
    for i, (al, aa, dd, off) in enumerate(table):
        print("        new double[]{ q[%d] %s %.8f, %.8f, %.5f, %.5f }," % (i, "+" if off >= 0 else "-", abs(off), al, aa, dd))
    print("    };")
    print("\nВнимание: d6 = %.1f мм - фланец контроллера (TCP из laser_tcp.py считается от него)." % NOM_DH[5][2])

    res = {"table_alpha_a_d_offset_mm": [list(map(float, r)) for r in table],
           "corrections": {"%s%d" % (names[k], j + 1): float(dp[k][j]) for k, j in spec},
           "datasets": [{"name": ds["name"], "kind": ds["kind"], "rms_nominal": before[i], "rms_real_dh": real_rep[i],
                         "rms_fitted": after[i], "rms_holdout": cv[i],
                         "params": xs[i].tolist()} for i, ds in enumerate(datasets)]}
    for i, ds in enumerate(datasets):
        if ds["kind"] == "laser":
            print("TCP по уточнённой модели, %s: %s мм" % (ds["name"], np.round(xs[i][:3], 3).tolist()))
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(res, f, ensure_ascii=False, indent=1)
    print("\nсохранено:", a.out)
    return 0


if __name__ == "__main__":
    print("start")
    sys.exit(main())
