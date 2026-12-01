"""
Проверка поз робота RC5 без движения: достижимость, пределы суставов, особые положения, самопересечения.

Модель - номинальные DH-параметры RC5 (те же, что в API контроллера, DhParamsManager), звенья робота и
инструмент - капсулы (отрезок + радиус). Положение фланца модели подгоняется к фактическому по текущей позе
робота (align), поэтому небольшие отличия номинальной модели от калиброванной не мешают проверке.

Все длины - миллиметры, углы суставов - радианы (снаружи модуля - градусы там, где сказано).
"""
import math
import numpy as np

# номинальные DH RC5 (alpha, a, d) - api/robot_api_rc5v15/.../dh_models.py
RC5_DH = (
    (1.570796, 0.0, 172.5),
    (0.0, -405.0, 156.0),
    (0.0, -372.2, -148.5),
    (1.570796, 0.0, 139.8),
    (-1.570796, 0.0, 139.8),
    (0.0, 0.0, 139.8),
)

# капсулы звеньев: имя, радиус, мм (примерные наружные размеры RC5)
LINK_NAMES = ("основание", "плечо (вынос)", "плечо", "локоть (вынос)", "предплечье",
              "запястье 1", "запястье 2", "запястье 3", "инструмент")
LINK_RADII = (75.0, 65.0, 55.0, 55.0, 45.0, 45.0, 45.0, 42.0, 35.0)


def _dh(theta, alpha, a, d):
    ct, st, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0, sa, ca, d],
                     [0, 0, 0, 1.0]])


def _log_rot(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    if a > math.pi - 1e-6:
        w, V = np.linalg.eigh((R + R.T) / 2)
        return V[:, np.argmax(w)] * a
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(a)) * a


def _exp_rot(v):
    a = np.linalg.norm(v)
    if a < 1e-12:
        return np.eye(3)
    k = v / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * (K @ K)


def seg_seg_dist(p1, q1, p2, q2):
    """наименьшее расстояние между отрезками p1q1 и p2q2"""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a < 1e-12 and e < 1e-12:
        return float(np.linalg.norm(r))
    if a < 1e-12:
        s, t = 0.0, min(1.0, max(0.0, f / e))
    else:
        c = d1 @ r
        if e < 1e-12:
            t, s = 0.0, min(1.0, max(0.0, -c / a))
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = min(1.0, max(0.0, (b * f - c * e) / den)) if den > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0:
                t, s = 0.0, min(1.0, max(0.0, -c / a))
            elif t > 1:
                t, s = 1.0, min(1.0, max(0.0, (b - c) / a))
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


class Rc5Model:
    def __init__(self, dh=RC5_DH):
        self.dh = dh
        self.flange_corr = np.eye(4)      # фланец контроллера = фланец модели * flange_corr
        self.q_min = np.full(6, -2 * math.pi)
        self.q_max = np.full(6, 2 * math.pi)

    # ---------- кинематика ----------
    def frames(self, q):
        """системы 0..6 (0 - основание) в базе"""
        T = np.eye(4)
        out = [T]
        for i in range(6):
            row = self.dh[i]
            al, a, d = row[0], row[1], row[2]
            off = row[3] if len(row) > 3 else 0.0       # смещение нуля сустава (уточнённые DH), рад
            T = T @ _dh(q[i] + off, al, a, d)
            out.append(T)
        return out

    def flange(self, q):
        return self.frames(q)[6] @ self.flange_corr

    def align(self, q_rad, M_flange_actual):
        """подогнать фланец модели к фактическому (по текущей позе робота)"""
        self.flange_corr = np.linalg.inv(self.frames(q_rad)[6]) @ M_flange_actual
        return np.linalg.norm(self.flange_corr[:3, 3]), math.degrees(np.linalg.norm(_log_rot(self.flange_corr[:3, :3])))

    def jacobian(self, q):
        F = self.frames(q)
        pe = (F[6] @ self.flange_corr)[:3, 3]
        J = np.zeros((6, 6))
        for i in range(6):
            z, o = F[i][:3, 2], F[i][:3, 3]
            J[:3, i] = np.cross(z, pe - o)
            J[3:, i] = z
        return J

    def ik(self, M, q_seed, iters=60, tol_mm=0.01, tol_rad=1e-4):
        """численная обратная задача (демпфированные наименьшие квадраты) из ближайшего решения q_seed"""
        q = np.array(q_seed, float).copy()
        for _ in range(iters):
            Mq = self.flange(q)
            ep = M[:3, 3] - Mq[:3, 3]
            er = _log_rot(M[:3, :3] @ Mq[:3, :3].T)
            if np.linalg.norm(ep) < tol_mm and np.linalg.norm(er) < tol_rad:
                return q
            e = np.concatenate([ep, er * 200.0])           # 1 рад ~ 200 мм
            J = self.jacobian(q)
            J[3:, :] *= 200.0
            lam = 5.0
            dq = J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(6), e)
            n = np.linalg.norm(dq)
            if n > 0.3:
                dq *= 0.3 / n
            q += dq
        return None

    # ---------- геометрия ----------
    def capsules(self, q, tool_tip_in_flange=None, tool_len_from_tip=0.0):
        """отрезки звеньев (и инструмента) в базе: список (p, q)"""
        F = self.frames(q)
        O = [f[:3, 3] for f in F]
        Z = [f[:3, 2] for f in F]
        d2, d3 = self.dh[1][2], self.dh[2][2]
        P1 = O[1] + Z[1] * d2
        P2 = O[2] + Z[2] * d3
        segs = [
            (O[0], O[1]),        # основание
            (O[1], P1),          # плечо, вынос
            (P1, O[2]),          # плечо
            (O[2], P2),          # локоть, вынос
            (P2, O[3]),          # предплечье
            (O[3], O[4]),        # запястье 1
            (O[4], O[5]),        # запястье 2
            (O[5], O[6]),        # запястье 3 (до фланца)
        ]
        if tool_tip_in_flange is not None:
            Fl = F[6] @ self.flange_corr
            tip = Fl[:3, :3] @ tool_tip_in_flange + Fl[:3, 3]
            fl = Fl[:3, 3]
            v = tip - fl
            L = np.linalg.norm(v)
            # корпус инструмента - от фланца до tool_len_from_tip от кончика (сама фреза тонкая)
            end = fl + v * max(0.0, (L - tool_len_from_tip) / max(L, 1e-9))
            segs.append((fl, end))
        return segs


# пары капсул, которые проверяются на пересечение (соседние звенья не проверяются)
CHECK_PAIRS = [(i, j) for i in range(9) for j in range(i + 3, 9)]


class ReachChecker:
    def __init__(self, model: Rc5Model, log=print):
        self.m = model
        self.log = log
        self.margin_mm = 20.0          # запас между капсулами
        self.joint_margin_deg = 10.0   # запас до пределов суставов
        self.sing_margin_deg = 12.0    # запас до особых положений (запястье q5, локоть q3)
        self.min_sigma = 30.0          # наименьшее сингулярное число якобиана (см. check_q)
        self.max_jump_deg = 15.0       # поворот сустава на одном шаге пути больше этого - смена конфигурации
        self.step_mm = 10.0            # шаг проверки пути, мм
        self.step_deg = 3.0            # шаг проверки пути, град
        self.floor_z_mm = None         # пол/стол в базе робота: звенья и инструмент не ниже (None - не проверять)
        self.link_radii = list(LINK_RADII)
        self.tool_tip_in_flange = None
        self.tool_len_from_tip = 40.0  # длина тонкой части (фреза) от кончика, не входит в корпус инструмента

    def check_q(self, q, sing=True):
        """список нарушений для позы суставов (пусто - всё в порядке) и наименьший запас, мм-эквивалент.
        sing=False - без проверки особых положений (для движения по суставам они не мешают)"""
        bad = []
        margin = 1e9
        jm = math.radians(self.joint_margin_deg)
        for i in range(6):
            lo, hi = self.m.q_min[i] + jm, self.m.q_max[i] - jm
            if q[i] < lo or q[i] > hi:
                bad.append("сустав %d: %.0f град у предела (%.0f..%.0f)" % (
                    i + 1, math.degrees(q[i]), math.degrees(self.m.q_min[i]), math.degrees(self.m.q_max[i])))
        sm = math.sin(math.radians(self.sing_margin_deg))
        if sing and abs(math.sin(q[4])) < sm:
            bad.append("запястье близко к особому положению (сустав 5 = %.0f град)" % math.degrees(q[4]))
        if sing and abs(math.sin(q[2])) < sm:
            bad.append("рука почти выпрямлена - предел досягаемости (сустав 3 = %.0f град)" % math.degrees(q[2]))
        # общий признак близости к особому положению (в том числе плечевому): наименьшее сингулярное число
        # якобиана (1 рад ~ 200 мм); у RC5 около 110 в обычных позах, 30 - примерно 7-8 град до особого положения
        J = self.m.jacobian(q)
        J[3:, :] *= 200.0
        smin = np.linalg.svd(J, compute_uv=False)[-1]
        if sing and smin < self.min_sigma:
            bad.append("близко к особому положению (запас подвижности %.0f, нужно не меньше %.0f)" % (smin, self.min_sigma))
        segs = self.m.capsules(q, self.tool_tip_in_flange, self.tool_len_from_tip)
        for i, j in CHECK_PAIRS:
            if i >= len(segs) or j >= len(segs):
                continue
            dist = seg_seg_dist(np.asarray(segs[i][0]), np.asarray(segs[i][1]),
                                np.asarray(segs[j][0]), np.asarray(segs[j][1]))
            gap = dist - self.link_radii[i] - self.link_radii[j]
            margin = min(margin, gap)
            if gap < self.margin_mm:
                bad.append("самопересечение: %s и %s (зазор %.0f мм, нужно не меньше %.0f)"
                           % (LINK_NAMES[i], LINK_NAMES[j], gap, self.margin_mm))
        if self.floor_z_mm is not None:
            for k, (a, b) in enumerate(segs):
                zmin = min(a[2], b[2]) - self.link_radii[k]
                if k > 0 and zmin < self.floor_z_mm + self.margin_mm:
                    bad.append("%s ниже стола (%.0f мм)" % (LINK_NAMES[k], zmin))
        return bad, margin

    def check_path(self, poses, q_start, stop_at_first=True):
        """
        poses - список (M_фланца 4x4 мм, подпись) в порядке выполнения; q_start - текущие углы (рад).
        Между соседними позами путь проходится мелкими шагами (step_mm, step_deg): на каждом шаге - обратная
        задача от предыдущего решения; резкий поворот сустава на шаге - смена конфигурации или особое положение.
        Возвращает (ok, список проблем, решения q в заданных позах).
        """
        problems, qs = [], []
        q = np.array(q_start, float)
        mj = math.radians(self.max_jump_deg)
        M_prev = None
        for M, label in poses:
            sub = [M]
            if M_prev is not None:
                dp = M[:3, 3] - M_prev[:3, 3]
                w = _log_rot(M[:3, :3] @ M_prev[:3, :3].T)
                n = max(1, int(math.ceil(max(np.linalg.norm(dp) / self.step_mm,
                                             math.degrees(np.linalg.norm(w)) / self.step_deg))))
                sub = []
                for k in range(1, n + 1):
                    f = k / n
                    Rk = _exp_rot(w * f) @ M_prev[:3, :3]
                    Mk = np.eye(4); Mk[:3, :3] = Rk; Mk[:3, 3] = M_prev[:3, 3] + dp * f
                    sub.append(Mk)
            fail = None
            for k, Mk in enumerate(sub):
                qn = self.m.ik(Mk, q)
                if qn is None:
                    fail = "точка недостижима"
                    break
                if M_prev is not None and np.max(np.abs(qn - q)) > mj:
                    i = int(np.argmax(np.abs(qn - q)))
                    fail = "сустав %d резко поворачивается (%.0f град на шаге) - особое положение или смена конфигурации" \
                           % (i + 1, math.degrees(abs(qn[i] - q[i])))
                    break
                if k < len(sub) - 1:
                    bad, _ = self.check_q(qn)
                    if bad:
                        fail = "по пути: " + bad[0]
                        q = qn
                        break
                q = qn
            M_prev = M
            if fail:
                problems.append("%s: %s" % (label, fail))
                if stop_at_first:
                    return False, problems, qs
                continue
            bad, _ = self.check_q(q)
            for b in bad:
                problems.append("%s: %s" % (label, b))
            qs.append(q.copy())
            if problems and stop_at_first:
                return False, problems, qs
        return not problems, problems, qs

    def check_joint_path(self, q_a, q_b, step_deg=2.0, extra=None):
        """движение по суставам по прямой от q_a к q_b: самопересечения, стол, пределы (без особых положений);
        extra(q) -> текст нарушения или None - дополнительная проверка (например, препятствие)"""
        q_a = np.asarray(q_a, float); q_b = np.asarray(q_b, float)
        n = max(1, int(math.ceil(math.degrees(np.max(np.abs(q_b - q_a))) / step_deg)))
        for k in range(n + 1):
            q = q_a + (q_b - q_a) * k / n
            bad, _ = self.check_q(q, sing=False)
            if not bad and extra is not None:
                e = extra(q)
                if e:
                    bad = [e]
            if bad:
                return False, "переход по суставам (%d%% пути): %s" % (100 * k // n, bad[0])
        return True, ""

    def unwrap_near(self, q, q_ref):
        """углы q (+-360) ближе всего к q_ref и в пределах суставов"""
        q = np.array(q, float)
        for i in range(6):
            best = None
            for k in range(-2, 3):
                v = q[i] + 2 * math.pi * k
                if v < self.m.q_min[i] or v > self.m.q_max[i]:
                    continue
                if best is None or abs(v - q_ref[i]) < abs(best - q_ref[i]):
                    best = v
            if best is not None:
                q[i] = best
        return q

    def solutions(self, M, q_now, extra_seeds=()):
        """разные решения обратной задачи (конфигурации) для положения фланца M"""
        seeds = [np.asarray(q_now, float)] + [np.asarray(x, float) for x in extra_seeds]
        p = M[:3, 3]
        a = math.atan2(p[1], p[0])
        for q1 in (a, a + math.pi, q_now[0], q_now[0] + math.pi):
            for q2 in (-45.0, -135.0):
                for q3 in (90.0, -90.0):
                    for q4 in (-90.0, 90.0):
                        for q5 in (90.0, -90.0):
                            seeds.append(np.array([q1, math.radians(q2), math.radians(q3),
                                                   math.radians(q4), math.radians(q5), q_now[5]]))
        sols = []
        for sd in seeds:
            q = self.m.ik(M, sd, iters=100)
            if q is None:
                continue
            q = self.unwrap_near(q, q_now)
            if all(np.max(np.abs(np.angle(np.exp(1j * (q - s_))))) > math.radians(15) for s_ in sols):
                sols.append(q)
        return sols
