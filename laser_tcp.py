"""
Калибровка TCP инструмента лазерной системой позиционирования.

Система: два горизонтальных луча под 90 градусов друг к другу, пересекаются в точке C (центр системы).
Луч 1 идёт вдоль направления u1, луч 2 - вдоль u2 (по умолчанию оси X и Y базы робота).
Входы робота: input_beam1, input_beam2; blocked_level - значение входа, когда луч перекрыт.

Кончик инструмента считается сферой радиуса ball_radius (0 - острый кончик). TCP = центр этой сферы
во фланце робота. Для каждой ориентации инструмента (сверху и с наклоном 45 град вокруг u1 и u2):
  A. грубо по высоте: сверху вниз до перекрытия луча;
  B. луч 1: касание с обеих сторон (движение вдоль u2) -> середина = положение центра поперёк луча 1;
  C. луч 2: то же вдоль u1;
  D. точно по высоте: в центре сверху вниз до перекрытия.
Каждое касание - как в принтере: быстрый поиск, отход на backoff, медленный поиск. Позиция
фиксируется в момент срабатывания входа (до остановки), поэтому торможение робота не влияет.

Из каждой ориентации получается 3 уравнения (R - поворот фланца, p - положение фланца при касании):
  u2 . (R t) - u2 . C = -u2 . m1          (m1 - середина касаний луча 1)
  u1 . (R t) - u1 . C = -u1 . m2          (m2 - середина касаний луча 2)
  n  . (R t) - n  . C =  r - n . pz       (pz - касание сверху, r - радиус сферы)
Неизвестны TCP t и точка C (6 чисел); три ориентации дают 9 уравнений, решение - наименьшие квадраты.
Это тот же принцип, что "TCP по 4 точкам" (фланцы в разных ориентациях с кончиком в одной точке лежат
на сфере вокруг этой точки), только точку задают лучи, а не глаз оператора.

Постоянные ошибки датчика (ширина луча, запаздывание по высоте) одинаковы для всех ориентаций:
ширина луча сокращается в середине касаний, сдвиг по высоте уходит в высоту точки C и на TCP не влияет.

Все величины в интерфейсе модуля - миллиметры, мм/с и градусы. Положения фланца - матрицы 4x4 в базе робота.
Перед калибровкой на контроллере устанавливается нулевой инструмент (фланец), после - прежний возвращается.
"""
import math
import time
import numpy as np


class LaserTcpError(Exception):
    pass


# ======================================================================================
#  углы Эйлера контроллера <-> матрица
# ======================================================================================
def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def euler_to_rot(rx, ry, rz, conv):
    """'xyz': R = Rx*Ry*Rz (как pulse_rot_matrix), 'zyx': R = Rz*Ry*Rx (как pulse_rot_matrix_v3)"""
    if conv == "xyz":
        return _rx(rx) @ _ry(ry) @ _rz(rz)
    return _rz(rz) @ _ry(ry) @ _rx(rx)


def rot_to_euler(R, conv):
    if conv == "xyz":
        ry = math.asin(max(-1.0, min(1.0, R[0, 2])))
        rx = math.atan2(-R[1, 2], R[2, 2])
        rz = math.atan2(-R[0, 1], R[0, 0])
    else:
        ry = math.asin(max(-1.0, min(1.0, -R[2, 0])))
        rx = math.atan2(R[2, 1], R[2, 2])
        rz = math.atan2(R[1, 0], R[0, 0])
    return rx, ry, rz


def axis_angle(axis, ang_rad):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang_rad) * K + (1 - math.cos(ang_rad)) * (K @ K)


def rot_log(R):
    """вектор оси-угла (рад) для матрицы поворота"""
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    if a > math.pi - 1e-6:
        w, V = np.linalg.eigh((R + R.T) / 2)
        ax = V[:, np.argmax(w)]
        return ax * a
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(a))
    return v * a


def make_M(R, p):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


# ======================================================================================
#  адаптер к роботу RC5 (PulseRobotExt, контроллер v36b)
# ======================================================================================
class PulseRc5Iface:
    """Всё общение с роботом. Миллиметры и матрицы снаружи, метры и углы Эйлера - внутри."""

    def __init__(self, arm, conv=None):
        self.arm = arm
        self.api = arm.robot_v36b
        self.conv = conv          # None - определить по роботу (detect_convention)
        self.accel = 0.1          # м/с^2

    # время (в симуляторе подменяется)
    def now(self):
        return time.perf_counter()

    def sleep(self, s):
        time.sleep(s)

    # инструмент
    def get_tool(self):
        return list(self.api.tool.get("rad"))

    def set_tool(self, tool6):
        self.api.tool.set(list(tool6), "rad")
        time.sleep(0.2)

    def _actual(self):
        return list(self.api.motion.linear.get_actual_position("rad"))

    def detect_convention(self):
        """
        Какое правило углов Эйлера у контроллера: ставим инструмент со смещением 0.1 м по Z, затем по X
        фланца и смотрим, куда сдвигается TCP. Робот стоит, движения нет.
        """
        old = self.get_tool()
        try:
            self.set_tool([0, 0, 0, 0, 0, 0])
            f = self._actual()
            self.set_tool([0, 0, 0.1, 0, 0, 0])
            pz = self._actual()
            self.set_tool([0.1, 0, 0, 0, 0, 0])
            px = self._actual()
        finally:
            self.set_tool(old)
        col_z = (np.array(pz[:3]) - np.array(f[:3])) / 0.1
        col_x = (np.array(px[:3]) - np.array(f[:3])) / 0.1
        best, best_err = None, 1e9
        for conv in ("xyz", "zyx"):
            R = euler_to_rot(f[3], f[4], f[5], conv)
            err = np.linalg.norm(R[:, 2] - col_z) + np.linalg.norm(R[:, 0] - col_x)
            if err < best_err:
                best, best_err = conv, err
        if best_err > 1e-3:
            raise LaserTcpError("не удалось определить правило углов Эйлера контроллера (ошибка %.4f)" % best_err)
        self.conv = best
        return best

    # положение фланца (при нулевом инструменте)
    def get_flange(self):
        a = self._actual()
        R = euler_to_rot(a[3], a[4], a[5], self.conv)
        return make_M(R, np.array(a[:3]) * 1000.0)

    def move_linear(self, Ms, speed_mm_s):
        """Ms - одна матрица или список (несколько точек подряд); движение начинается сразу"""
        if isinstance(Ms, np.ndarray):
            Ms = [Ms]
        self.api.motion.mode.set("hold")          # hold сбрасывает остаток прошлой траектории
        for M in Ms:
            rx, ry, rz = rot_to_euler(M[:3, :3], self.conv)
            p = M[:3, 3] / 1000.0
            self.api.motion.linear.add_new_waypoint([p[0], p[1], p[2], rx, ry, rz],
                                                    speed=speed_mm_s / 1000.0, accel=self.accel,
                                                    orientation_units="rad")
        self.api.motion.mode.set("move")
        self._t_move = time.perf_counter()

    def is_done(self):
        # данные о буфере точек приходят с задержкой: сразу после команды буфер может казаться пустым
        if time.perf_counter() - getattr(self, "_t_move", 0.0) < 0.15:
            return False
        return self.api.motion.check_waypoint_completion(0)

    def stop(self):
        self.api.motion.mode.set("hold")

    def get_input(self, i):
        return bool(self.api.io.digital.get_input(i))


# ======================================================================================
#  калибровка
# ======================================================================================
class LaserTcpCalibrator:
    def __init__(self, robot, log=print):
        self.robot = robot
        self.log = log
        # --- лазерная система ---
        self.input_beam1 = 0               # вход луча 1 (вдоль beam1_dir)
        self.input_beam2 = 1               # вход луча 2 (вдоль beam2_dir)
        self.blocked_level = True          # значение входа, когда луч перекрыт
        self.beam1_dir = (1.0, 0.0, 0.0)   # направление луча 1 в базе робота
        self.beam2_dir = (0.0, 1.0, 0.0)   # направление луча 2 в базе робота
        # --- инструмент ---
        self.ball_radius = 1.0             # радиус сферы на кончике, мм (0 - острый кончик)
        self.tilt_deg = 45.0               # наклон для боковых ориентаций
        self.make_vertical = True          # начальную ориентацию выровнять осью Z фланца строго вниз
        # --- геометрия поиска, мм ---
        self.clear = 5.0                   # зазор над лучами при переездах
        self.reorient_lift = 30.0          # подъём над лучами при смене ориентации
        self.reorient_step_deg = 5.0       # смена ориентации шагами не больше этого угла
        self.side_off = 8.0                # отступ вдоль луча от точки пересечения при поиске краёв
        self.cross_depth = 0.5             # на какой высоте над низом кончика луч режет кончик при поиске краёв
        self.search_range = 10.0           # запас поиска за ожидаемым положением луча
        self.backoff = 1.0                 # отход перед медленным поиском
        self.coarse = True                 # грубый поиск лучей в плане перед точными касаниями (первый проход)
        self.coarse_depth = 4.0            # на сколько ниже лучей опускается оценка кончика при грубом поиске, мм
        self.coarse_span = 10.0            # с какого расстояния от луча начинается грубый поиск, мм
        # --- скорости, мм/с ---
        self.v_move = 20.0
        self.v_fast = 3.0
        self.v_slow = 0.3
        self.poll_s = 0.002
        self.passes = 2                    # проходов (второй - с уточнённым TCP)

    # ---------------- вспомогательное ----------------
    def _blocked(self, inputs):
        return any(self.robot.get_input(i) == self.blocked_level for i in inputs)

    def _wait_done(self, timeout=120.0):
        t0 = self.robot.now()
        while not self.robot.is_done():
            if self.robot.now() - t0 > timeout:
                self.robot.stop()
                raise LaserTcpError("движение не завершилось за %.0f с" % timeout)
            self.robot.sleep(self.poll_s)

    def _move(self, Ms, speed=None):
        self.robot.move_linear(Ms, speed or self.v_move)
        self._wait_done()

    def _search(self, M_from, direction, dist, inputs, speed):
        """
        Линейное движение от M_from на dist вдоль direction; возвращает положение фланца в момент
        перекрытия луча (или None, если не перекрылся).
        """
        M_to = M_from.copy()
        M_to[:3, 3] = M_from[:3, 3] + np.asarray(direction) * dist
        self.robot.move_linear(M_to, speed)
        t0 = self.robot.now()
        timeout = dist / speed * 1.5 + 5.0
        while True:
            if self._blocked(inputs):
                M_hit = self.robot.get_flange()      # сразу, до остановки
                self.robot.stop()
                self._wait_done()
                return M_hit
            if self.robot.is_done():
                return None
            if self.robot.now() - t0 > timeout:
                self.robot.stop()
                raise LaserTcpError("поиск луча: превышено время")
            self.robot.sleep(self.poll_s)

    def _touch(self, M_start, direction, dist, inputs, slow=True):
        """
        Касание луча как в принтере: подъезд к M_start, быстрый поиск, отход на backoff, медленный поиск,
        отход. Возвращает положение фланца при срабатывании в медленном поиске.
        """
        direction = np.asarray(direction, float)
        direction = direction / np.linalg.norm(direction)
        self._move(M_start)
        if self._blocked(inputs):
            raise LaserTcpError("луч перекрыт уже в начальной точке поиска (входы %s)" % (inputs,))
        M_fast = self._search(M_start, direction, dist, inputs, self.v_fast)
        if M_fast is None:
            raise LaserTcpError("луч не найден: инструмент прошёл %.1f мм без перекрытия (входы %s). "
                                "Проверьте предполагаемый TCP и центр системы" % (dist, inputs))
        # отход до свободного луча
        M_back = M_fast.copy()
        for k in range(1, 6):
            M_back = M_fast.copy()
            M_back[:3, 3] -= direction * self.backoff * k
            self._move(M_back, self.v_fast)
            self.robot.sleep(0.05)
            if not self._blocked(inputs):
                break
        else:
            raise LaserTcpError("после касания луч остаётся перекрытым")
        if not slow:
            return M_fast
        M_hit = self._search(M_back, direction, self.backoff * 6, inputs, self.v_slow)
        if M_hit is None:
            raise LaserTcpError("медленный поиск не нашёл луч")
        # отходим назад, чтобы следующий переезд начинался со свободным лучом
        M_away = M_hit.copy()
        M_away[:3, 3] -= direction * self.backoff * 2
        self._move(M_away, self.v_fast)
        return M_hit

    # ---------------- одна ориентация ----------------
    def _measure_orientation(self, R, t_hat, C_hat, label, coarse=False):
        u1, u2, n = self.u1, self.u2, self.n
        C_hat = np.asarray(C_hat, float).copy()
        r = self.ball_radius
        inputs_all = (self.input_beam1, self.input_beam2)

        def flange_for(center):
            """фланец, при котором оценка центра кончика находится в точке center"""
            return make_M(R, center - R @ t_hat)

        def safe(center_xy_from):
            """та же точка в плане, но на высоте переездов"""
            c = np.asarray(center_xy_from, float).copy()
            c += n * ((n @ C_hat) + r + self.clear - (n @ c))
            return c

        def goto(center):
            """переезд: подъём на безопасную высоту, по горизонтали, опускание"""
            cur = self.robot.get_flange()
            cur_center = cur[:3, 3] + R @ t_hat
            path = [flange_for(safe(cur_center)), flange_for(safe(center)), flange_for(center)]
            self._move(path)

        # 0. грубо в плане: оценка кончика ниже лучей на coarse_depth, луч перекрывает тело инструмента
        #    при любой ошибке по высоте меньше coarse_depth; только быстрый поиск
        if coarse:
            low = n * (r - self.coarse_depth)
            dist = 2 * self.coarse_span + self.search_range
            for beam_u, move_u, inp in ((u1, u2, self.input_beam1), (u2, u1, self.input_beam2)):
                pts = []
                for sgn in (+1, -1):
                    c0 = C_hat + beam_u * self.side_off + move_u * (sgn * self.coarse_span) + low
                    goto(c0)
                    pts.append(self._touch(flange_for(c0), -sgn * move_u, dist, (inp,), slow=False))
                m = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
                # луч задел тело инструмента на (coarse_depth - r) выше центра кончика; при наклоне ось там
                # смещена в плане от кончика - убираем это смещение по оси инструмента
                up = -R[:, 2]
                shift = (move_u @ up) / max(1e-6, n @ up) * (self.coarse_depth - r)
                C_hat += move_u * (move_u @ (m + R @ t_hat) + shift - move_u @ C_hat)
            self.log("  %s: грубо в плане - центр системы по оценке %s мм" % (label, np.round(C_hat, 2)))

        # A. грубо по высоте
        above = C_hat + n * (r + self.clear)
        goto(above)
        M = self._touch(flange_for(above), -n, self.clear + self.search_range, inputs_all)
        dz = n @ (M[:3, 3] + R @ t_hat) - r - n @ C_hat      # на сколько оценка центра выше настоящего
        cross_h = n * (r - self.cross_depth + dz)              # высота оценки центра при поиске краёв (от C)

        # B. луч 1 (вдоль u1): касания с двух сторон движением вдоль u2
        span = r + self.clear
        dist = 2 * span + self.search_range
        pts = []
        for sgn in (+1, -1):
            c0 = C_hat + u1 * self.side_off + u2 * (sgn * span) + cross_h
            goto(c0)
            pts.append(self._touch(flange_for(c0), -sgn * u2, dist, (self.input_beam1,)))
        m1 = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
        half1 = (u2 @ (pts[0][:3, 3] - pts[1][:3, 3])) / 2
        d2 = u2 @ (m1 + R @ t_hat) - u2 @ C_hat                # поправка оценки центра поперёк луча 1

        # C. луч 2 (вдоль u2): касания с двух сторон движением вдоль u1
        pts = []
        for sgn in (+1, -1):
            c0 = C_hat + u2 * self.side_off + u1 * (sgn * span) + cross_h
            goto(c0)
            pts.append(self._touch(flange_for(c0), -sgn * u1, dist, (self.input_beam2,)))
        m2 = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
        half2 = (u1 @ (pts[0][:3, 3] - pts[1][:3, 3])) / 2
        d1 = u1 @ (m2 + R @ t_hat) - u1 @ C_hat

        # D. точно по высоте над центром
        above = C_hat + u1 * d1 + u2 * d2 + n * (r + self.clear + dz)
        goto(above)
        Mz = self._touch(flange_for(above), -n, self.clear + self.search_range, inputs_all)
        pz = Mz[:3, 3]
        goto(safe(above))

        # поправка для острого кончика: середина касаний - точка оси на высоте cross_depth, а не сам кончик
        corr1 = corr2 = 0.0
        if r <= 0:
            d = R[:, 2]                                         # ось инструмента (от фланца к кончику)
            k = self.cross_depth / max(1e-6, -(d @ n))
            corr2 = (u2 @ d) * k
            corr1 = (u1 @ d) * k

        rows = np.zeros((3, 6))
        rhs = np.zeros(3)
        rows[0, :3] = u2 @ R; rows[0, 3:] = -u2; rhs[0] = -(u2 @ m1) + corr2
        rows[1, :3] = u1 @ R; rows[1, 3:] = -u1; rhs[1] = -(u1 @ m2) + corr1
        rows[2, :3] = n @ R;  rows[2, 3:] = -n;  rhs[2] = r - n @ pz
        self.log("  %s: поперёк луча 1 %.3f мм, луча 2 %.3f мм, по высоте %.3f мм; полуширина сечения %.3f / %.3f мм"
                 % (label, d2, d1, dz, half1, half2))
        if r > 0 and max(half1, half2) > r + 0.2:
            self.log("  ВНИМАНИЕ: сечение шире сферы (%.2f > %.2f мм) - луч задел не только сферу. "
                     "Уменьшите cross_depth или проверьте ball_radius" % (max(half1, half2), r))
        return rows, rhs

    def _reorient(self, R_from, R_to, t_hat, C_hat):
        """смена ориентации над системой: подъём, поворот шагами вокруг оценки кончика"""
        n = self.n
        center = C_hat + n * (self.ball_radius + self.reorient_lift)
        cur = self.robot.get_flange()
        cur_center = cur[:3, 3] + R_from @ t_hat
        lift = cur_center + n * ((n @ center) - (n @ cur_center))
        path = [make_M(R_from, lift - R_from @ t_hat), make_M(R_from, center - R_from @ t_hat)]
        w = rot_log(R_to @ R_from.T)
        ang = np.linalg.norm(w)
        steps = max(1, int(math.ceil(math.degrees(ang) / self.reorient_step_deg)))
        for k in range(1, steps + 1):
            Rk = (axis_angle(w, ang * k / steps) if ang > 1e-9 else np.eye(3)) @ R_from
            path.append(make_M(Rk, center - Rk @ t_hat))
        self._move(path)

    # ---------------- основная функция ----------------
    def calibrate(self, tcp_guess_mm, center_mm, orientations=None):
        """
        tcp_guess_mm - предполагаемый TCP во фланце (x, y, z), мм, например из CAD;
        center_mm    - точка пересечения лучей в базе робота (x, y, z), мм (примерно).
        orientations - список (ось, угол град): ось 'u1', 'u2' или None; по умолчанию
                       сверху, наклон tilt_deg вокруг луча 1, наклон вокруг луча 2.
        Начальная ориентация - текущая ориентация фланца (инструмент примерно вниз).
        Возвращает dict: tcp_mm, center_mm, rms_mm, residuals_mm, ...
        """
        u1 = np.asarray(self.beam1_dir, float); u1 /= np.linalg.norm(u1)
        u2 = np.asarray(self.beam2_dir, float); u2 -= u1 * (u1 @ u2); u2 /= np.linalg.norm(u2)
        n = np.cross(u1, u2)
        if n[2] < 0:
            n = -n                                               # n - вверх
        self.u1, self.u2, self.n = u1, u2, n
        if orientations is None:
            orientations = [(None, 0.0), ("u1", self.tilt_deg), ("u2", self.tilt_deg)]

        t_hat = np.asarray(tcp_guess_mm, float).copy()
        C_hat = np.asarray(center_mm, float).copy()

        old_tool = None
        if hasattr(self.robot, "get_tool"):
            old_tool = self.robot.get_tool()
        try:
            if hasattr(self.robot, "detect_convention") and getattr(self.robot, "conv", None) is None:
                self.log("правило углов контроллера: " + self.robot.detect_convention())
            if hasattr(self.robot, "set_tool"):
                self.robot.set_tool([0, 0, 0, 0, 0, 0])

            R0 = self.robot.get_flange()[:3, :3]
            if self.make_vertical:
                z = R0[:, 2]                                     # ось инструмента - к -n
                ax = np.cross(z, -n)
                s = np.linalg.norm(ax)
                ang = math.atan2(s, z @ (-n))
                if s > 1e-9:
                    R0 = axis_angle(ax, ang) @ R0
            Rs = []
            for axis, deg in orientations:
                if axis is None:
                    Rs.append((R0, "сверху"))
                else:
                    a = u1 if axis == "u1" else u2
                    Rs.append((axis_angle(a, math.radians(deg)) @ R0, "наклон %g вокруг %s" % (deg, axis)))

            result = None
            for pas in range(self.passes):
                self.log("проход %d: TCP %s мм, центр %s мм" % (pas + 1, np.round(t_hat, 3), np.round(C_hat, 3)))
                A, b = [], []
                R_prev = self.robot.get_flange()[:3, :3]
                for R, label in Rs:
                    self._reorient(R_prev, R, t_hat, C_hat)
                    rows, rhs = self._measure_orientation(R, t_hat, C_hat, label, coarse=self.coarse and pas == 0)
                    A.append(rows); b.append(rhs)
                    R_prev = R
                A = np.vstack(A); b = np.concatenate(b)
                sv = np.linalg.svd(A, compute_uv=False)
                if sv[-1] < 1e-3 * sv[0]:
                    raise LaserTcpError("ориентации не дают решения (вырожденная система), добавьте наклоны")
                x, *_ = np.linalg.lstsq(A, b, rcond=None)
                res = A @ x - b
                t_new, C_new = x[:3], x[3:]
                result = {
                    "tcp_mm": t_new.tolist(),
                    "center_mm": C_new.tolist(),
                    "rms_mm": float(np.sqrt(np.mean(res ** 2))),
                    "residuals_mm": res.tolist(),
                    "change_mm": float(np.linalg.norm(t_new - t_hat)),
                }
                self.log("  TCP %s мм (изменение %.3f мм), центр %s мм, СКО невязок %.4f мм"
                         % (np.round(t_new, 3), result["change_mm"], np.round(C_new, 3), result["rms_mm"]))
                t_hat, C_hat = t_new, C_new
                if result["change_mm"] < 0.05:
                    break
            # вернуться в исходную ориентацию над системой
            self._reorient(self.robot.get_flange()[:3, :3], R0, t_hat, C_hat)
            return result
        except Exception:
            try:
                self.robot.stop()
            except Exception:
                pass
            raise
        finally:
            if old_tool is not None and hasattr(self.robot, "set_tool"):
                self.robot.set_tool(old_tool)
