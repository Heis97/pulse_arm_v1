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

class SimRobot:
    def __init__(s, M0, t_true, C_true, r, rs, latency=0.005, noise=0.003, beam2_dz=0.05, seed=0):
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
        up = -M[:3, 2]                      # от кончика к фланцу
        p, u = s.beams[i]
        v = c - p
        if np.linalg.norm(v - u * (v @ u)) < s.r: return True
        a = c + up * math.sqrt(max(s.r**2 - s.rs**2, 0)); b = c + up * 80
        return seg_line_dist(a, b, p, u) < s.rs

def run(beam_rot_deg=0.0, r=1.5, rs=1.2, t_true=(2.3, -1.7, 151.4), t_guess=(0, 0, 150), C_true=(400, 50, 100), C_guess=(401.5, 48.8, 101.2), seed=0, quiet=True):
    R0 = axis_angle([1, 0, 0], math.pi) @ axis_angle([0,0,1], 0.3)   # инструмент вниз, примерно
    R0 = axis_angle([0.3, 1, 0], math.radians(3)) @ R0                # не совсем вертикально
    p0 = np.array(C_guess) + np.array([0, 0, 40]) - R0 @ np.array(t_guess)
    sim = SimRobot(make_M(R0, p0), t_true, C_true, r, rs, seed=seed)
    a = math.radians(beam_rot_deg); b1 = np.array([math.cos(a), math.sin(a), 0]); b2 = np.array([-math.sin(a), math.cos(a), 0])
    sim.beams = [(sim.C, b1), (sim.C + np.array([0, 0, 0.05]), b2)]
    cal = LaserTcpCalibrator(sim, log=(lambda *a: None) if quiet else print)
    cal.beam1_dir = tuple(b1); cal.beam2_dir = tuple(b2)
    cal.ball_radius = r
    res = cal.calibrate(t_guess, C_guess)
    err = np.array(res['tcp_mm']) - np.array(t_true)
    print(f"r={r} seed={seed}: TCP {np.round(res['tcp_mm'],3)}  ошибка {np.round(err,3)} |{np.linalg.norm(err):.3f}| мм, СКО {res['rms_mm']:.4f}, центр {np.round(res['center_mm'],3)}, время {sim.t/60:.1f} мин")
    return err

if __name__ == '__main__':
    run(quiet=False)
