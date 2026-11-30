import sys, math, numpy as np
sys.path.insert(0, '.')
from laser_tcp import LaserTcpCalibrator, axis_angle, make_M, rot_log, LaserTcpError

def seg_line_dist(a, b, p, u):
    # расстояние от отрезка ab до прямой (p,u)
    d = b - a; w0 = a - p
    A = d @ d; B = d @ u; C = u @ u; D = d @ w0; E = u @ w0
    den = A * C - B * B
    s = 0.0 if den < 1e-12 else (B * E - C * D) / den
    s = min(1, max(0, s))
    q = a + s * d
    v = q - p
    return np.linalg.norm(v - u * (v @ u))

def line_hits_cylinder(c, up, L, rs, p, u):
    # прямая p+s*u пересекает сплошной цилиндр: ось c + a*up, a в [0, L], радиус rs
    w = p - c
    uu = u - up * (u @ up); ww = w - up * (w @ up)
    A = uu @ uu; B = 2 * uu @ ww; Cq = ww @ ww - rs * rs
    if A < 1e-12:
        if Cq > 0: return False
        return True   # луч параллелен оси и внутри - считаем перекрытым
    D = B * B - 4 * A * Cq
    if D < 0: return False
    s1 = (-B - math.sqrt(D)) / (2 * A); s2 = (-B + math.sqrt(D)) / (2 * A)
    a1 = (w + u * s1) @ up; a2 = (w + u * s2) @ up
    lo, hi = min(a1, a2), max(a1, a2)
    return hi >= 0 and lo <= L

def line_hits_cone(c, up, L, tan_a, p, u, a_min=0.0):
    # сплошной конус: вершина c, ось up, радиус a*tan_a при 0 <= a <= L
    w = p - c; k = up
    a0, ak = w @ k, u @ k
    t2 = 1 + tan_a * tan_a
    A = 1 - t2 * ak * ak; B = 2 * (w @ u - t2 * a0 * ak); C = w @ w - t2 * a0 * a0
    # интервалы s, где A s^2 + B s + C <= 0 и 0 <= a0 + ak s <= L
    if abs(ak) > 1e-12:
        s_lo, s_hi = sorted(((a_min - a0) / ak, (L - a0) / ak))
    else:
        if a0 < a_min or a0 > L: return False
        s_lo, s_hi = -1e9, 1e9
    def neg(s): return A * s * s + B * s + C <= 0
    if neg(s_lo) or neg(s_hi): return True
    if abs(A) < 1e-15:
        return False
    D = B * B - 4 * A * C
    if D < 0: return A < 0 and False
    r1 = (-B - math.sqrt(D)) / (2 * A); r2 = (-B + math.sqrt(D)) / (2 * A)
    for r in (r1, r2, (r1 + r2) / 2):
        if s_lo <= r <= s_hi and neg(r): return True
    return False

class SimRobot:
    def __init__(s, M0, t_true, C_true, r, rs, latency=0.005, noise=0.003, beam2_dz=0.3, seed=0, tip='sphere', axis=(0,0,1)):
        s.tip = tip; s.axis = np.array(axis, float) / np.linalg.norm(axis)
        s.M = M0.copy(); s.t = 0.0; s.q = []; s.speed = 1
        s.t_true = np.array(t_true, float); s.C = np.array(C_true, float); s.r = r; s.rs = rs
        s.lat = latency; s.noise = noise; s.hist = [(0.0, s.M.copy())]
        s.beams = [(s.C, np.array([1., 0, 0])), (s.C + np.array([0, 0, beam2_dz]), np.array([0., 1, 0]))]
        s.rng = np.random.default_rng(seed)
    def now(s): return s.t
    def sleep(s, dt):
        end = s.t + dt
        while s.t < end - 1e-12:
            h = min(0.001, end - s.t); s._step(h); s.t += h
            s.hist.append((s.t, s.M.copy()))
            if len(s.hist) > 200: s.hist = s.hist[-100:]
    def _step(s, h):
        rem = h
        while s.q and rem > 0:
            T = s.q[0]
            dp = T[:3, 3] - s.M[:3, 3]; w = rot_log(T[:3, :3] @ s.M[:3, :3].T)
            dist = max(np.linalg.norm(dp), np.linalg.norm(w) * 150)  # поворот: ~150 мм рычаг
            step = s.speed * rem
            if dist <= step:
                s.M = T.copy(); s.q.pop(0); rem -= dist / s.speed
            else:
                f = step / dist
                R = axis_angle(w, np.linalg.norm(w) * f) @ s.M[:3, :3] if np.linalg.norm(w) > 1e-12 else s.M[:3, :3]
                s.M = make_M(R, s.M[:3, 3] + dp * f); rem = 0
    def move_linear(s, Ms, speed):
        if isinstance(Ms, np.ndarray): Ms = [Ms]
        s.q = [m.copy() for m in Ms]; s.speed = speed
    def is_done(s): return not s.q
    def stop(s): s.q = []
    def get_flange(s):
        M = s.M.copy(); M[:3, 3] += s.rng.normal(0, s.noise, 3); return M
    def _M_at(s, t):
        for tt, M in reversed(s.hist):
            if tt <= t: return M
        return s.hist[0][1]
    def get_input(s, i):
        M = s._M_at(s.t - s.lat)
        c = M[:3, 3] + M[:3, :3] @ s.t_true
        up = -(M[:3, :3] @ s.axis)          # от кончика к фланцу
        p, u = s.beams[i]
        if s.tip == 'flat':
            return line_hits_cylinder(c, up, 80.0, s.rs, p, u)
        if s.tip == 'pen':
            # шарик радиуса s.r (центр в c), касательный к нему конус с половиной угла s.rs градусов
            v = p - c
            if np.linalg.norm(v - u * (v @ u)) < s.r: return True
            al = math.radians(s.rs); ta = math.tan(al)
            apex = c - up * (s.r / math.sin(al))
            a_t = (s.r / math.sin(al)) * math.cos(al) ** 2
            if line_hits_cone(apex, up, 12.0, ta, p, u, a_min=a_t): return True
            return line_hits_cylinder(apex + up * 12.0, up, 70.0, 12.0 * ta, p, u)
        if s.tip == 'cone':
            # ручка: конус (половина угла s.rs градусов) 10 мм, дальше корпус-цилиндр
            ta = math.tan(math.radians(s.rs))
            return line_hits_cone(c, up, 10.0, ta, p, u) or line_hits_cylinder(c + up * 10.0, up, 70.0, 10.0 * ta, p, u)
        v = c - p
        if np.linalg.norm(v - u * (v @ u)) < s.r: return True
        a = c + up * math.sqrt(max(s.r**2 - s.rs**2, 0)); b = c + up * 80
        return seg_line_dist(a, b, p, u) < s.rs

def run(axis_guess=None, probe=False, calib=None, cross_depth=0.5, tip='sphere', axis=(0,0,1), beam_rot_deg=0.0, r=1.5, rs=1.2, t_true=(2.3, -1.7, 151.4), t_guess=(0, 0, 150), C_true=(400, 50, 100), C_guess=(401.5, 48.8, 101.2), seed=0, quiet=True):
    R0 = axis_angle([1, 0, 0], math.pi) @ axis_angle([0,0,1], 0.3)   # инструмент вниз, примерно
    R0 = axis_angle([0.3, 1, 0], math.radians(3)) @ R0                # не совсем вертикально
    p0 = np.array(C_guess) + np.array([0, 0, 40]) - R0 @ np.array(t_guess)
    sim = SimRobot(make_M(R0, p0), t_true, C_true, r, rs, seed=seed, tip=tip, axis=axis)
    a = math.radians(beam_rot_deg); b1 = np.array([math.cos(a), math.sin(a), 0]); b2 = np.array([-math.sin(a), math.cos(a), 0])
    sim.beams = [(sim.C, b1), (sim.C + np.array([0, 0, 0.3]), b2)]
    cal = LaserTcpCalibrator(sim, log=(lambda *a: None) if quiet else print)
    cal.beam1_dir = tuple(b1); cal.beam2_dir = tuple(b2)
    cal.ball_radius = r; cal.tip = 'sphere' if tip == 'cone' else tip; cal.tool_radius = rs; cal.tool_axis = axis
    if tip == 'cone': cal.ball_radius = 0.0
    if tip == 'pen': cal.tip = 'sphere'; cal.ball_radius = r; cal.cross_depth = cross_depth
    if calib == 'auto': cal.tip = 'auto'
    if axis_guess is not None: cal.tool_axis = axis_guess
    if probe:
        cal.axis_probe = True; cal.coarse_tilted = False
        cal.size_guess = 4.0; cal.clear = 4.0; cal.side_off = 6.0
        cal.coarse_span = 10.0; cal.coarse_depth = 3.0; cal.search_range = 6.0
    res = cal.calibrate(t_guess, C_guess)
    t_exp = np.array(t_true, float)
    if calib == 'auto' and tip in ('pen', 'sphere'):
        t_exp = t_exp + np.array(axis, float) / np.linalg.norm(axis) * r   # конец оси - низ шарика
    err = np.array(res['tcp_mm']) - t_exp
    if probe: print('  ось найдена', np.round(cal.axis_f, 5), ' истинная', np.round(np.array(axis)/np.linalg.norm(axis), 5))
    print(f"r={r} seed={seed}: TCP {np.round(res['tcp_mm'],3)}  ошибка {np.round(err,3)} |{np.linalg.norm(err):.3f}| мм, СКО {res['rms_mm']:.4f}, центр {np.round(res['center_mm'],3)}, время {sim.t/60:.1f} мин")
    return err

if __name__ == '__main__':
    run(quiet=False)
