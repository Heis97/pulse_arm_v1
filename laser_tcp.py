"""
Калибровка TCP инструмента лазерной системой позиционирования.

Система: два горизонтальных луча под 90 градусов друг к другу, пересекаются в точке C (центр системы).
Луч 1 идёт вдоль направления u1, луч 2 - вдоль u2 (по умолчанию оси X и Y базы робота).
Входы робота: input_beam1, input_beam2; blocked_level - значение входа, когда луч перекрыт.

Форма кончика (tip):
  "sphere" - шарик радиуса ball_radius, TCP = центр шарика;
  "flat"   - цилиндр радиуса tool_radius с плоским торцом (фреза), TCP = центр торца на оси.
Ось инструмента во фланце - tool_axis (по умолчанию ось Z фланца). Начальная ориентация - как стоит робот
(ось инструмента выравнивается строго вниз, поворот вокруг оси сохраняется).
Для каждой ориентации инструмента (сверху и с наклоном 45 град вокруг u1 и u2):
  0. грубо в плане: инструмент ниже лучей, касание телом с двух сторон (только в первом проходе);
  A. грубо по высоте: нижняя точка кончика над лучом, сверху вниз до перекрытия;
  B. луч 1: касание с обеих сторон (движение вдоль u2) -> середина = ось инструмента на высоте луча;
  C. луч 2: то же вдоль u1;
  D. точно по высоте. При наклоне высота меряется лучом, идущим вдоль направления наклона (край торца
     лежит вдоль луча, и небольшой сдвиг в плане почти не меняет высоту касания); сверху - лучом 1 и
     лучом 2: так измеряется разница высот лучей.
Для фрезы луч при поиске краёв режет только боковую поверхность (выше всего торца на cross_depth), середина
касаний - точка оси на высоте луча; до центра торца она пересчитывается по оси инструмента.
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

    def get_joints_deg(self):
        return list(self.api.motion.joint.get_actual_position("deg"))

    def get_joint_limits_deg(self):
        try:
            lo, hi = self.api.configuration.get_joints_position_limits("deg")
            return list(lo), list(hi)
        except Exception:
            return None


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
        self.tip = "sphere"                # форма кончика: "sphere" - шарик, "flat" - цилиндр с плоским торцом (фреза)
        self.ball_radius = 1.0             # "sphere": радиус шарика, мм (0 - острый кончик); TCP - центр шарика
        self.tool_radius = 1.5             # "flat": радиус цилиндра, мм; TCP - центр торца на оси
        self.tool_axis = (0.0, 0.0, 1.0)   # ось инструмента во фланце (от фланца к кончику)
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
        # --- предварительная проверка поз (rc5_reach) ---
        self.precheck = True               # проверить все позы до начала движения
        self.reach_extra_mm = 30.0         # запас объёма поиска во все стороны, мм
        self.reach_extra_deg = 10.0        # запас угла наклона, град
        self.reach_search_mm = 300.0       # где искать другое место для лазерной системы (по горизонтали), мм
        self.reach_search_z_mm = 150.0     # то же по высоте, мм
        self.reach_step_mm = 50.0
        self.reach_margin_mm = 20.0        # запас между звеньями робота и инструментом, мм
        self.reach_floor_z_mm = None       # стол в базе робота (Z, мм): звенья не ниже; None - не проверять
        self.reach_tool_body_radius = 35.0 # радиус корпуса инструмента (шпинделя), мм
        self.reach_tool_thin_len = 40.0    # длина тонкой части от кончика (фреза), не входит в корпус, мм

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
    def _tip_geometry(self, R):
        """
        Для ориентации R: d - ось инструмента в базе (от фланца к кончику), b - на сколько TCP выше нижней точки
        кончика, cb - на сколько TCP ниже луча при поиске краёв, wr - радиус кончика, sym - сечение кончика
        симметрично относительно TCP (сфера), cos_t - косинус наклона оси от вертикали.
        """
        n = self.n
        d = R @ self.axis_f
        cos_t = max(1e-6, -(d @ n))
        sin_t = math.sqrt(max(0.0, 1.0 - cos_t * cos_t))
        low_h = np.zeros(3)      # сдвиг нижней точки кончика от TCP в плане
        if self.tip == "flat":
            # цилиндр с плоским торцом, TCP - центр торца; нижняя точка - край торца, ниже центра на rs*sin;
            # луч ставится выше всего торца (2*rs*sin + cross_depth над нижней точкой) - режет только боковую
            # поверхность, сечение - эллипс с центром на оси
            wr = self.tool_radius
            b = wr * sin_t
            cb = b + self.cross_depth
            sym = False
            if sin_t > 1e-6:
                w = -n + d * (d @ n)
                w /= np.linalg.norm(w)
                low = wr * w
                low_h = low - n * (low @ n)
        else:
            wr = self.ball_radius
            b = wr
            cb = self.cross_depth - wr
            sym = wr > 0
        return d, b, cb, wr, sym, cos_t, sin_t, low_h

    def _expected_half(self, d, move_u, wr, cos_t, sin_t):
        """ожидаемая полуширина сечения кончика лучом вдоль move_u (цилиндр: эллипс wr и wr/cos)"""
        if self.tip != "flat" or sin_t < 1e-6:
            return wr
        n = self.n
        e_par = d - n * (d @ n)
        e_par /= np.linalg.norm(e_par)
        a_par = move_u @ e_par
        return math.sqrt((wr / cos_t) ** 2 * a_par ** 2 + wr ** 2 * (1 - a_par ** 2))

    # ---------------- одна ориентация ----------------
    def _measure_orientation(self, R, t_hat, C_hat, label, coarse=False):
        u1, u2, n = self.u1, self.u2, self.n
        C_hat = np.asarray(C_hat, float).copy()
        d, b, cb, wr, sym, cos_t, sin_t, low_h = self._tip_geometry(R)
        # луч для касаний по высоте: при наклоне - тот, что идёт вдоль направления наклона (край торца лежит
        # вдоль луча, высота касания почти не зависит от небольшого сдвига в плане); сверху - луч 1
        zb = 1
        if self.tip == "flat" and sin_t > 0.05:
            e_par = d - n * (d @ n)
            zb = 1 if abs(u1 @ e_par) >= abs(u2 @ e_par) else 2
        z_inp = self.input_beam1 if zb == 1 else self.input_beam2
        z_along = u1 if zb == 1 else u2                       # вдоль луча (отступ от точки пересечения)
        z_dh = 0.0 if zb == 1 else self.beam_dh               # высота этого луча над лучом 1

        def flange_for(center):
            """фланец, при котором оценка TCP находится в точке center"""
            return make_M(R, center - R @ t_hat)

        def safe(center_xy_from):
            """та же точка в плане, но на высоте переездов"""
            c = np.asarray(center_xy_from, float).copy()
            c += n * ((n @ C_hat) + b + self.clear - (n @ c))
            return c

        def goto(center):
            """переезд: подъём на безопасную высоту, по горизонтали, опускание"""
            cur = self.robot.get_flange()
            cur_center = cur[:3, 3] + R @ t_hat
            path = [flange_for(safe(cur_center)), flange_for(safe(center)), flange_for(center)]
            self._move(path)

        # 0. грубо в плане: нижняя точка кончика ниже лучей на coarse_depth, луч перекрывает тело инструмента
        #    при любой ошибке по высоте меньше coarse_depth; только быстрый поиск
        if coarse:
            low = n * (b - self.coarse_depth)
            dist = 2 * self.coarse_span + self.search_range
            for beam_u, move_u, inp in ((u1, u2, self.input_beam1), (u2, u1, self.input_beam2)):
                pts = []
                for sgn in (+1, -1):
                    c0 = C_hat + beam_u * self.side_off + move_u * (sgn * self.coarse_span) + low
                    goto(c0)
                    pts.append(self._touch(flange_for(c0), -sgn * move_u, dist, (inp,), slow=False))
                m = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
                # луч задел тело инструмента на (coarse_depth - b) выше TCP; при наклоне ось там
                # смещена в плане от TCP - убираем это смещение по оси инструмента
                up = -d
                shift = (move_u @ up) / max(1e-6, n @ up) * (self.coarse_depth - b)
                C_hat += move_u * (move_u @ (m + R @ t_hat) + shift - move_u @ C_hat)
            self.log("  %s: грубо в плане - центр системы по оценке %s мм" % (label, np.round(C_hat, 2)))

        # A. грубо по высоте: нижняя точка кончика над выбранным лучом, в стороне от другого луча
        above = C_hat + z_along * self.side_off - low_h + n * (b + self.clear + z_dh)
        goto(above)
        M = self._touch(flange_for(above), -n, self.clear + self.search_range, (z_inp,))
        dz = n @ (M[:3, 3] + R @ t_hat) - b - (n @ C_hat + z_dh)   # на сколько оценка TCP выше настоящего
        cross_h = n * (dz - cb)                                # высота оценки TCP при поиске краёв (от C)

        # B. луч 1 (вдоль u1): касания с двух сторон движением вдоль u2
        span = wr / cos_t + self.clear
        dist = 2 * span + self.search_range
        pts = []
        for sgn in (+1, -1):
            c0 = C_hat + u1 * self.side_off + u2 * (sgn * span) + cross_h
            goto(c0)
            pts.append(self._touch(flange_for(c0), -sgn * u2, dist, (self.input_beam1,)))
        m1 = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
        half1 = (u2 @ (pts[0][:3, 3] - pts[1][:3, 3])) / 2
        d2 = u2 @ (m1 + R @ t_hat) - u2 @ C_hat                # поправка оценки TCP поперёк луча 1

        # C. луч 2 (вдоль u2): касания с двух сторон движением вдоль u1
        pts = []
        for sgn in (+1, -1):
            c0 = C_hat + u2 * self.side_off + u1 * (sgn * span) + cross_h + n * self.beam_dh
            goto(c0)
            pts.append(self._touch(flange_for(c0), -sgn * u1, dist, (self.input_beam2,)))
        m2 = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
        half2 = (u1 @ (pts[0][:3, 3] - pts[1][:3, 3])) / 2
        d1 = u1 @ (m2 + R @ t_hat) - u1 @ C_hat

        # несимметричный кончик (торец, острие): середина касаний - точка оси на высоте луча, а не сам TCP
        corr1 = corr2 = 0.0
        if not sym:
            k = cb / cos_t
            corr2 = (u2 @ d) * k
            corr1 = (u1 @ d) * k

        # D. точно по высоте выбранным лучом: нижняя точка кончика точно над лучом, в стороне от другого луча
        tcp_c = C_hat + u1 * (d1 - corr1) + u2 * (d2 - corr2)      # оценка TCP точно над пересечением лучей
        above = tcp_c + z_along * self.side_off - low_h + n * (b + self.clear + dz + z_dh)
        goto(above)
        Mz = self._touch(flange_for(above), -n, self.clear + self.search_range, (z_inp,))
        pz = Mz[:3, 3]
        goto(safe(above))
        if zb == 1 and sin_t <= 0.05:
            # сверху торец параллелен лучам - здесь же меряем высоту луча 2 над лучом 1
            other = u2 if z_along is u1 else u1
            above2 = tcp_c + other * self.side_off - low_h + n * (b + self.clear + dz + self.beam_dh)
            goto(above2)
            Mz2 = self._touch(flange_for(above2), -n, self.clear + self.search_range + abs(self.beam_dh) + 2,
                              (self.input_beam2,))
            self.beam_dh = float(n @ (Mz2[:3, 3] - pz))
            goto(safe(above2))

        rows = np.zeros((3, 6))
        rhs = np.zeros(3)
        rows[0, :3] = u2 @ R; rows[0, 3:] = -u2; rhs[0] = -(u2 @ m1) + corr2
        rows[1, :3] = u1 @ R; rows[1, 3:] = -u1; rhs[1] = -(u1 @ m2) + corr1
        rows[2, :3] = n @ R;  rows[2, 3:] = -n;  rhs[2] = b + z_dh - n @ pz   # высота C - по лучу 1
        e1 = self._expected_half(d, u2, wr, cos_t, sin_t)
        e2 = self._expected_half(d, u1, wr, cos_t, sin_t)
        self.log("  %s: поперёк луча 1 %.3f мм, луча 2 %.3f мм, по высоте %.3f мм; полуширина сечения %.3f / %.3f мм"
                 " (ожидалось %.3f / %.3f); луч 2 выше луча 1 на %.3f мм"
                 % (label, d2, d1, dz, half1, half2, e1, e2, self.beam_dh))
        if wr > 0 and (abs(half1 - e1) > 0.3 or abs(half2 - e2) > 0.3):
            self.log("  ВНИМАНИЕ: ширина сечения не совпадает с радиусом кончика - луч задел не ту часть "
                     "инструмента или неверно задан радиус (ball_radius / tool_radius)")
        return rows, rhs

    def _reorient(self, R_from, R_to, t_hat, C_hat):
        """смена ориентации над системой: подъём, поворот шагами вокруг оценки кончика"""
        n = self.n
        center = C_hat + n * (max(self.ball_radius, self.tool_radius) + self.reorient_lift)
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

    def _rotations(self, R0, orientations, extra_deg=0.0):
        Rs = []
        for axis, deg in orientations:
            if axis is None:
                Rs.append((R0, "сверху"))
            else:
                a = self.u1 if axis == "u1" else self.u2
                g = deg + math.copysign(extra_deg, deg)
                Rs.append((axis_angle(a, math.radians(g)) @ R0, "наклон %g вокруг %s" % (deg, "луча 1" if axis == "u1" else "луча 2")))
        return Rs

    def plan_poses(self, t_hat, C_hat, R0, orientations, M_start=None):
        """
        Все положения фланца, через которые пройдёт калибровка (с запасом), в порядке выполнения:
        подъезд, смена ориентации шагами, углы объёма поиска на нижней и верхней высоте; для наклонов -
        ещё и наклон больше рабочего на reach_extra_deg. Список (M 4x4, подпись).
        """
        n, u1, u2 = self.n, self.u1, self.u2
        t_hat = np.asarray(t_hat, float); C_hat = np.asarray(C_hat, float)
        wr = self.tool_radius if self.tip == "flat" else self.ball_radius
        ext = max(self.coarse_span, wr / math.cos(math.radians(self.tilt_deg)) + self.clear, self.side_off) \
            + self.search_range + self.reach_extra_mm
        z_lo = -(self.coarse_depth + self.search_range + self.reach_extra_mm)
        z_hi = wr + self.reorient_lift + self.reach_extra_mm
        top = C_hat + n * (wr + self.reorient_lift)
        poses = []

        def add(R, c, label):
            poses.append((make_M(R, c - R @ t_hat), label))

        R_prev = R0
        if M_start is not None:
            # подъезд от текущего положения по прямой
            R_prev = M_start[:3, :3]
            c_start = M_start[:3, 3] + R_prev @ t_hat
            for k in range(1, 11):
                add(R_prev, c_start + (top - c_start) * k / 10, "подъезд к системе")
        nominal = self._rotations(R0, orientations)
        extra = self._rotations(R0, orientations, self.reach_extra_deg)
        for (R, label), (Rx, _) in zip(nominal, extra):
            w = rot_log(R @ R_prev.T)
            ang = np.linalg.norm(w)
            steps = max(1, int(math.ceil(math.degrees(ang) / 10.0)))
            for k in range(1, steps + 1):
                Rk = (axis_angle(w, ang * k / steps) if ang > 1e-9 else np.eye(3)) @ R_prev
                add(Rk, top, "смена ориентации на '%s'" % label)
            for h, hname in ((z_lo, "внизу"), (z_hi, "вверху")):
                for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
                    add(R, C_hat + u1 * (a * ext) + u2 * (b * ext) + n * h, "%s, угол объёма поиска %s" % (label, hname))
                    add(R, top, "%s, над системой" % label)
            if not np.allclose(Rx, R):
                add(Rx, C_hat + n * z_lo, "%s + %g град запаса, внизу" % (label, self.reach_extra_deg))
                add(Rx, top, "%s + %g град запаса, вверху" % (label, self.reach_extra_deg))
                add(R, top, "%s, над системой" % label)
            R_prev = R
        return poses

    def check_reach(self, t_hat, C_hat, R0, orientations):
        """
        Проверка всех поз калибровки до начала движения (rc5_reach): достижимость, пределы суставов,
        особые положения, самопересечения. Перебирает знаки наклонов; если ни один вариант не проходит -
        ищет ближайшее место для лазерной системы и останавливает калибровку с сообщением.
        Возвращает ориентации, с которыми всё проходит.
        """
        from rc5_reach import Rc5Model, ReachChecker
        if not hasattr(self.robot, "get_joints_deg"):
            self.log("проверка поз пропущена: робот не даёт углы суставов")
            return orientations
        model = Rc5Model()
        q_now = np.radians(self.robot.get_joints_deg())
        M_now = self.robot.get_flange()
        dp, da = model.align(q_now, M_now)
        if dp > 20 or da > 3:
            self.log("  ВНИМАНИЕ: модель робота расходится с контроллером на %.1f мм / %.1f град - проверка грубая" % (dp, da))
        lim = self.robot.get_joint_limits_deg() if hasattr(self.robot, "get_joint_limits_deg") else None
        if lim:
            model.q_min, model.q_max = np.radians(lim[0]), np.radians(lim[1])
        chk = ReachChecker(model, self.log)
        chk.tool_tip_in_flange = np.asarray(t_hat, float)
        for k in ("margin_mm", "joint_margin_deg", "sing_margin_deg", "min_sigma", "floor_z_mm"):
            if hasattr(self, "reach_" + k):
                setattr(chk, k, getattr(self, "reach_" + k))
        chk.link_radii[8] = self.reach_tool_body_radius
        chk.tool_len_from_tip = self.reach_tool_thin_len

        # варианты знаков наклонов: сначала заданный
        variants = [list(orientations)]
        for s1 in (1, -1):
            for s2 in (1, -1):
                v = [(a, (d * (s1 if a == "u1" else s2) if a else d)) for a, d in orientations]
                if v not in variants:
                    variants.append(v)

        def feasible(C, start, stop_first):
            first = None
            for v in variants:
                poses = self.plan_poses(t_hat, C, R0, v, M_now if start else None)
                ok, probs, _ = chk.check_path(poses, q_now, stop_at_first=stop_first)
                if ok:
                    return v, []
                if first is None:
                    first = probs
            return None, first

        self.log("проверка поз калибровки (без движения)...")
        v, probs = feasible(C_hat, True, False)
        if v is not None:
            if v != list(orientations):
                self.log("  наклоны изменены на %s - с заданными робот не проходит" % v)
            self.log("  все позы достижимы с запасом")
            return v

        msg = ["калибровка не начата: робот не может выполнить все позы с запасом."]
        uniq = []
        for p in probs:
            if p not in uniq:
                uniq.append(p)
        msg += ["  - " + p for p in uniq[:8]]
        if len(uniq) > 8:
            msg.append("  ... ещё %d" % (len(uniq) - 8))

        # где поставить систему: ближайшая точка сетки, где всё проходит
        n = self.n
        hstep = self.reach_step_mm
        cands = []
        rng = int(self.reach_search_mm // hstep)
        zr = int(self.reach_search_z_mm // hstep)
        for i in range(-rng, rng + 1):
            for j in range(-rng, rng + 1):
                for k in range(-zr, zr + 1):
                    off = self.u1 * (i * hstep) + self.u2 * (j * hstep) + n * (k * hstep)
                    if i == j == k == 0:
                        continue
                    cands.append((np.linalg.norm(off), off))
        cands.sort(key=lambda c: c[0])
        self.log("  ищу место для лазерной системы (%d вариантов)..." % len(cands))
        found = None
        for dist, off in cands:
            C2 = np.asarray(C_hat, float) + off
            v2, _ = feasible(C2, False, True)
            if v2 is not None:
                found = (C2, off, v2)
                break
        if found:
            C2, off, v2 = found
            msg.append("Переместите систему калибровки на %+.0f мм по X, %+.0f мм по Y, %+.0f мм по Z базы робота"
                       % (off[0], off[1], off[2]))
            msg.append("  (центр лучей примерно в %s мм), поставьте робот инструментом вниз над ней и запустите снова."
                       % np.round(C2).tolist())
            if v2 != list(orientations):
                msg.append("  Там подойдут наклоны %s." % v2)
        else:
            msg.append("В пределах %.0f мм по горизонтали и %.0f мм по высоте подходящего места не найдено: "
                       "уменьшите tilt_deg или поверните инструмент вокруг оси на старте."
                       % (self.reach_search_mm, self.reach_search_z_mm))
        raise LaserTcpError("\n".join(msg))

    # ---------------- основная функция ----------------
    def calibrate(self, tcp_guess_mm, center_mm, orientations=None, dry_run=False):
        """
        tcp_guess_mm - предполагаемый TCP во фланце (x, y, z), мм, например из CAD;
        center_mm    - точка пересечения лучей в базе робота (x, y, z), мм (примерно).
        orientations - список (ось, угол град): ось 'u1', 'u2' или None; по умолчанию
                       сверху, наклон tilt_deg вокруг луча 1, наклон вокруг луча 2.
        Начальная ориентация - текущая ориентация фланца (инструмент примерно вниз).
        Возвращает dict: tcp_mm, center_mm, rms_mm, residuals_mm, ...
        dry_run=True - только проверка поз (без движения): {"ok": True, "orientations": ...} или LaserTcpError
        с сообщением, куда переставить систему.
        """
        u1 = np.asarray(self.beam1_dir, float); u1 /= np.linalg.norm(u1)
        u2 = np.asarray(self.beam2_dir, float); u2 -= u1 * (u1 @ u2); u2 /= np.linalg.norm(u2)
        n = np.cross(u1, u2)
        if n[2] < 0:
            n = -n                                               # n - вверх
        self.u1, self.u2, self.n = u1, u2, n
        self.axis_f = np.asarray(self.tool_axis, float) / np.linalg.norm(self.tool_axis)
        if self.tip not in ("sphere", "flat"):
            raise LaserTcpError("tip должен быть 'sphere' или 'flat'")
        if orientations is None:
            orientations = [(None, 0.0), ("u1", self.tilt_deg), ("u2", self.tilt_deg)]

        self.beam_dh = 0.0                                      # высота луча 2 над лучом 1 (измеряется)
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
                z = R0 @ self.axis_f                             # ось инструмента - к -n
                ax = np.cross(z, -n)
                s = np.linalg.norm(ax)
                ang = math.atan2(s, z @ (-n))
                if s > 1e-9:
                    R0 = axis_angle(ax, ang) @ R0
            if self.precheck or dry_run:
                orientations = self.check_reach(t_hat, C_hat, R0, orientations)
            if dry_run:
                return {"ok": True, "orientations": orientations}
            Rs = self._rotations(R0, orientations)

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
