"""
Калибровка TCP инструмента лазерной системой позиционирования.

Система: два горизонтальных луча под 90 градусов друг к другу, пересекаются в точке C (центр системы).
Луч 1 идёт вдоль направления u1, луч 2 - вдоль u2 (по умолчанию оси X и Y базы робота).
Входы робота: input_beam1, input_beam2; blocked_level - значение входа, когда луч перекрыт.

Форма кончика (tip):
  "axial"  - любой осесимметричный кончик, без измерения профиля (рекомендуется); TCP = конец оси.
             Сначала измеряется ось (axis_probe, обязательно), затем сверху и с наклонами с 4 сторон
             (вокруг луча 1 и луча 2 в обе стороны) для луча, перпендикулярного оси и проходящего через неё:
             центрирование касаниями с двух сторон движением поперёк оси и касание кончиком вдоль оси.
             Обе операции точны для любой формы кончика. Глубина срабатывания (насколько кончик заходит в
             луч конечной толщины) уходит в длину TCP вдоль оси - поправка axial_delta_mm. Подробно - у
             _measure_axial.
  "auto"   - любой осесимметричный кончик (ручка, шарик, штифт, раскрученная фреза); TCP = конец оси.
             Сверху робот меряет профиль кончика (радиус на нескольких высотах), при наклонах по нему
             считается, насколько нижняя точка ниже конца оси и куда смещена середина касаний. Подробно -
             у _measure_auto. Ориентации те же три.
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


def tool_rotation_from_axis(axis, x_hint=(1.0, 0.0, 0.0)):
    """
    Поворот инструмента во фланце: ось Z - ось инструмента (от фланца к кончику). Инструмент симметричен,
    поворот вокруг оси свободен: X - проекция x_hint (по умолчанию X фланца) на плоскость, перпендикулярную оси.
    """
    z = np.asarray(axis, float)
    z = z / np.linalg.norm(z)
    x = np.asarray(x_hint, float) - z * (z @ np.asarray(x_hint, float))
    if np.linalg.norm(x) < 1e-6:
        x = np.array([0.0, 1.0, 0.0]) - z * z[1]
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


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
        self.accel = 0.2          # м/с^2 (меньше времени на разгон и торможение)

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

    # ---------- уточнённая модель робота (DH из dh_calib.py) ----------
    def set_dh(self, table):
        """
        table - [(alpha, a мм, d мм, смещение нуля рад)] x6 или None. С таблицей поза фланца считается по углам
        суставов через уточнённую модель, а заданные позы перед отправкой "предыскажаются": обратная задача
        по уточнённой модели, затем поза по номинальной (её контроллер и выполнит) - робот встаёт туда,
        куда нужно по уточнённой модели.
        """
        from rc5_reach import Rc5Model
        self._m_dh = None
        if not table:
            return
        self._m_dh = Rc5Model(dh=[tuple(map(float, r)) for r in table])
        self._m_nom = Rc5Model()
        q = np.radians(self.get_joints_deg())
        self._m_nom.align(q, self._flange_controller())       # номинал = поза контроллера

    def _flange_controller(self):
        a = self._actual()
        R = euler_to_rot(a[3], a[4], a[5], self.conv)
        return make_M(R, np.array(a[:3]) * 1000.0)

    # положение фланца (при нулевом инструменте)
    def get_flange(self):
        if getattr(self, "_m_dh", None) is not None:
            return self._m_dh.frames(np.radians(self.get_joints_deg()))[6]
        a = self._actual()
        R = euler_to_rot(a[3], a[4], a[5], self.conv)
        return make_M(R, np.array(a[:3]) * 1000.0)

    def move_linear(self, Ms, speed_mm_s):
        """Ms - одна матрица или список (несколько точек подряд); движение начинается сразу"""
        if isinstance(Ms, np.ndarray):
            Ms = [Ms]
        if getattr(self, "_m_dh", None) is not None:
            q = np.radians(self.get_joints_deg())
            Mc = []
            for M in Ms:
                q = self._m_dh.ik(M, q, iters=100, tol_mm=0.001, tol_rad=1e-6)
                if q is None:
                    raise LaserTcpError("уточнённая модель: нет решения обратной задачи для заданной позы")
                Mc.append(self._m_nom.flange(q))
            Ms = Mc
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

    def move_joint(self, q_deg, speed_deg_s=15.0, accel_deg_s2=30.0):
        """движение по суставам в позу q_deg (градусы); движение начинается сразу"""
        self.api.motion.mode.set("hold")
        self.api.motion.joint.add_new_waypoint(angle_pose=[float(v) for v in q_deg],
                                               speed=float(speed_deg_s), accel=float(accel_deg_s2), units="deg")
        self.api.motion.mode.set("move")
        self._t_move = time.perf_counter()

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
    def __init__(self, robot, log=print, confirm=None):
        self.robot = robot
        self.log = log
        # confirm(text) -> bool: вызывается, когда робот встал над предполагаемым центром системы;
        # False - калибровка отменяется. None - не спрашивать.
        self.confirm = confirm
        self.preview_height = 30.0         # на сколько выше центра лучей встаёт кончик для проверки положения, мм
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
        self.size_guess = 6.0              # "auto": примерный наибольший радиус кончика на высоте поиска, мм
        self.cross_height = 1.0            # "auto": высота луча над нижней точкой кончика при касаниях с боков, мм
        self.profile_heights = (0.03, 0.06, 0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0)  # "auto": высоты профиля, мм
        self.profile = []
        self.axis_tilt_deg = (0.0, 0.0)
        # "axial": центрирование движением поперёк оси и касание кончиком вдоль оси (форма не нужна)
        self.axial_cross_mm = 1.5          # на каком расстоянии от конца по оси луч режет инструмент при центрировании
        self.axial_cross_first_mm = 6.0    # то же при наклонах в первом проходе (TCP ещё известен грубо:
                                           # луч должен попасть в тело при ошибке оценки в несколько мм)
        self.axial_exit_mm = 0.5           # центрирование: второй край ищется обратным ходом с места, где
                                           # инструмент прошёл луч насквозь и луч освободился, + столько, мм
        self.log_file = "laser_tcp_log.txt"      # весь лог калибровки (с временем); None - не писать
        self.debug_file = "laser_tcp_debug.json"  # все касания (поза фланца, суставы) и невязки по уравнениям
        self.dh_file = None                # таблица уточнённых DH (dh_calib_result.json из dh_calib.py): позы по
                                           # углам суставов через неё; None или нет файла - позы контроллера
        self.runs_dir = "laser_tcp_runs"   # сюда копируется отладка каждого запуска (debug_ДАТА_ВРЕМЯ.json)
        self.retreat_after_touch = False   # "axial": не отходить после касания (следующий переезд сразу по прямой)
        self.repeat_vertical_check = True  # "axial": в конце повторить измерение сверху - сдвинулась ли система
        self._touches, self._row_labels = [], []
        self._cur_label = ""
        self.axial_side_off = 0.0          # все касания в центре системы (на пересечении лучей), мм от него
        self.axial_center_inplane = True   # при наклоне центрироваться и по второму лучу (вдоль луча наклона)
        self.axial_delta_mm = 0.0          # поправка длины: на сколько кончик заходит в луч до срабатывания
                                           # (толщина луча); прибавляется к TCP вдоль оси
        self._axial_half = None
        # --- измерение оси инструмента (окно системы сквозное, инструмент проходит лучи насквозь) ---
        self.axis_probe = False            # в начале измерить ось инструмента во фланце
        self.axis_heights = (15.0, 40.0)   # высоты касаний над кончиком (должны быть меньше вылета), мм
        self.axis_height_tol = 10.0        # на сколько может ошибаться высота центра лучей до измерения оси, мм
                                           # (центр задан на глаз): грубый поиск глубже, переезды выше
        self.stop_after_axis = False       # отладка: остановиться после измерения оси (ось, центр лучей, высота)
        self.coarse_tilted = True          # грубый поиск и при наклонах (False - только сверху: в узком окне
                                           # наклонённый инструмент может задеть стенки)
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
        self.direct_moves = True           # переезды между касаниями по прямой (лучи - это свет, их можно
                                           # пересекать; окно сквозное). False - как раньше: подъём над лучами
        self.approach_margin = 1.5         # профиль: поиск края начинается на столько дальше ожидаемого края, мм
        self.coarse = True                 # грубый поиск лучей в плане перед точными касаниями (первый проход)
        self.coarse_depth = 4.0            # на сколько ниже лучей опускается оценка кончика при грубом поиске, мм
        self.coarse_span = 15.0            # с какого расстояния от луча начинается грубый поиск, мм
        # --- скорости, мм/с ---
        self.v_move = 20.0
        self.v_fast = 3.0
        self.v_slow = 0.3
        self.poll_s = 0.002
        self.max_latency_s = 0.03          # медленное касание повторяется, если от последнего опроса со свободным
                                           # лучом до чтения положения прошло больше (задержки связи с роботом)
        self.latency_retries = 3
        self.last_latency_s = 0.0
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
        self.reach_tilt_scales = (1.0, 0.75, 0.55)  # "axial": если не проходит - наклон меньше (доля tilt_deg)
        self.reach_change_config = True    # если в текущей конфигурации (turn) не проходит - сменить её:
                                           # подъём, поворот по суставам (путь проверяется на самопересечения), спуск
        self.reach_lift_mm = 100.0         # подъём перед сменой конфигурации и высота поворота над системой, мм
        self.joint_speed_deg_s = 15.0      # скорость движения по суставам при смене конфигурации, град/с
        self.reach_system_radius_mm = 70.0 # лазерная система для проверки поворота по суставам: вертикальный
        self.reach_system_top_mm = 20.0    # цилиндр радиусом radius вокруг центра лучей, верх на top выше лучей
        self._transition = None
        self.center_from_robot = False

    # ---------------- вспомогательное ----------------
    def _wr(self):
        """примерный радиус кончика для зазоров"""
        if self.tip in ("auto", "axial"):
            return self.size_guess
        return self.tool_radius if self.tip == "flat" else self.ball_radius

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
        speed = speed or self.v_move
        # время по длине пути (фланец), с запасом на разгон и поворот
        cur = self.robot.get_flange()
        L, prev = 0.0, cur
        for M in ([Ms] if isinstance(Ms, np.ndarray) else Ms):
            L += np.linalg.norm(M[:3, 3] - prev[:3, 3]) + 100.0 * np.linalg.norm(rot_log(M[:3, :3] @ prev[:3, :3].T))
            prev = M
        self.robot.move_linear(Ms, speed)
        self._wait_done(timeout=L / speed * 3.0 + 30.0)

    def _search(self, M_from, direction, dist, inputs, speed):
        """
        Линейное движение от M_from на dist вдоль direction; возвращает положение фланца в момент
        перекрытия луча (или None, если не перекрылся).
        """
        M_to = M_from.copy()
        M_to[:3, 3] = M_from[:3, 3] + np.asarray(direction) * dist
        self.robot.move_linear(M_to, speed)
        t0 = self.robot.now()
        timeout = dist / speed * 3.0 + 15.0
        t_free = self.robot.now()
        while True:
            if self._blocked(inputs):
                M_hit = self.robot.get_flange()      # сразу, до остановки
                # неопределённость момента касания: от последнего опроса со свободным лучом до чтения положения
                self.last_latency_s = self.robot.now() - t_free
                self.robot.stop()
                self._wait_done()
                return M_hit
            t_free = self.robot.now()
            if self.robot.is_done():
                return None
            if self.robot.now() - t0 > timeout:
                self.robot.stop()
                raise LaserTcpError("поиск луча: превышено время (%.0f с на %.1f мм при %.2f мм/с) - "
                                    "робот едет медленнее заданного? проверьте ограничение скорости на контроллере"
                                    % (timeout, dist, speed))
            self.robot.sleep(self.poll_s)

    def _record_touch(self, M_hit, direction, inputs):
        """для отладки: поза фланца и суставы в момент касания"""
        R_cmd = getattr(self, "_R_cmd", None)
        rec = {"label": self._cur_label, "inputs": list(inputs),
               "direction": np.round(direction, 6).tolist(), "flange_mm": np.round(M_hit, 6).tolist(),
               "latency_ms": round(self.last_latency_s * 1000, 1), "t_s": round(self.robot.now(), 3)}
        if R_cmd is not None:
            rec["rot_err_deg"] = round(math.degrees(np.linalg.norm(rot_log(M_hit[:3, :3] @ R_cmd.T))), 4)
            if rec["rot_err_deg"] > 0.05:
                self.log("    поворот фланца отличается от заданного на %.3f град" % rec["rot_err_deg"])
        if hasattr(self.robot, "get_joints_deg"):
            try:
                rec["joints_deg"] = np.round(self.robot.get_joints_deg(), 5).tolist()
            except Exception:
                pass
        self._touches.append(rec)

    def _pass_through(self, direction, dist, inputs):
        """
        Проход сквозь луч от текущего положения вдоль direction (не дальше dist): луч перекрывается телом
        и снова освобождается. Возвращает положение фланца в момент освобождения (или None).
        """
        direction = np.asarray(direction, float)
        direction = direction / np.linalg.norm(direction)
        M_from = self.robot.get_flange()
        M_to = M_from.copy()
        M_to[:3, 3] = M_from[:3, 3] + direction * dist
        self.robot.move_linear(M_to, self.v_fast)
        t0 = self.robot.now()
        timeout = dist / self.v_fast * 3.0 + 15.0
        seen = False
        while True:
            b = self._blocked(inputs)
            if b:
                seen = True
            elif seen:
                M_free = self.robot.get_flange()
                self.robot.stop()
                self._wait_done()
                return M_free
            if self.robot.is_done():
                return None
            if self.robot.now() - t0 > timeout:
                self.robot.stop()
                raise LaserTcpError("проход сквозь луч: превышено время")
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
            # луч перекрыт в начальной точке (оценка центра неточная): отойти назад вдоль направления поиска
            M_free = None
            steps = max(1, int(math.ceil(self.search_range / max(self.backoff, 0.1))))
            for k in range(1, steps + 1):
                Mk = M_start.copy()
                Mk[:3, 3] -= direction * self.backoff * k
                self._move(Mk, self.v_fast)
                self.robot.sleep(0.05)
                if not self._blocked(inputs):
                    M_free = Mk
                    break
            if M_free is None:
                raise LaserTcpError("луч перекрыт уже в начальной точке поиска (входы %s) и не освободился при отходе "
                                    "на %.0f мм" % (inputs, self.backoff * steps))
            self.log("    луч был перекрыт в начальной точке - отошёл на %.1f мм" % (self.backoff * k))
            M_start = M_free
            dist += self.backoff * k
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
        for _ in range(self.latency_retries):
            if self.last_latency_s <= self.max_latency_s:
                break
            # связь с роботом подвисла в момент касания - положение прочитано поздно: повторить медленный поиск
            self.log("    задержка связи %.0f мс при касании (%.3f мм) - повторяю"
                     % (self.last_latency_s * 1000, self.last_latency_s * self.v_slow))
            self._move(M_back, self.v_fast)
            self.robot.sleep(0.05)
            if self._blocked(inputs):
                raise LaserTcpError("после касания луч остаётся перекрытым")
            M_hit = self._search(M_back, direction, self.backoff * 6, inputs, self.v_slow)
            if M_hit is None:
                raise LaserTcpError("медленный поиск не нашёл луч")
        self._record_touch(M_hit, direction, inputs)
        if self.tip == "axial" and not self.retreat_after_touch:
            return M_hit                    # следующий переезд - по прямой, луч пересекать можно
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
        if coarse and (self.coarse_tilted or sin_t < 0.05):
            low = n * (b - self.coarse_depth)
            dist = 2 * self.coarse_span + self.search_range
            for beam_u, move_u, inp in ((u1, u2, self.input_beam1), (u2, u1, self.input_beam2)):
                pts = []
                # при наклоне тело инструмента на высоте луча смещено от кончика - старт симметрично телу
                body = (move_u @ -d) / max(1e-6, n @ -d) * (self.coarse_depth - b)
                for sgn in (+1, -1):
                    c0 = C_hat + beam_u * self.side_off + move_u * (sgn * self.coarse_span - body) + low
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

    # ---------------- универсальный режим (tip = "auto") ----------------
    # Форма кончика не задаётся - нужна только осевая симметрия (или вращение инструмента).
    # TCP - конец оси инструмента (нижняя точка, когда инструмент вертикален).
    #  1. Сверху (ось вертикальна) любое осесимметричное тело симметрично относительно любой вертикальной
    #     плоскости через ось: касания с двух сторон дают ось точно, а их полуширина - радиус кончика
    #     r(a) на высоте a над концом. Касания на нескольких высотах - профиль кончика.
    #  2. При наклоне тело симметрично относительно вертикальной плоскости, в которой лежит ось:
    #     касание с двух сторон луча, лежащего в этой плоскости, и касание сверху этим лучом точны;
    #     опускание нижней точки ниже конца оси (drop) и сдвиг середины касаний второго луча вдоль
    #     наклона считаются по измеренному профилю.
    def _profile_r(self, a):
        """радиус кончика на расстоянии a от конца по оси по измеренному профилю. r^2 интерполируется
        параболой по трём соседним точкам - точно для шарика, конуса и цилиндра (у них r^2 - многочлен
        второй степени по высоте); выше последней точки - продолжение по прямой"""
        P = self.profile
        hs = np.array([p[0] for p in P]); r2 = np.array([p[1] ** 2 for p in P])
        if len(hs) < 3:
            return math.sqrt(max(0.0, float(np.interp(a, hs, r2))))
        if a >= hs[-1]:
            k = (r2[-1] - r2[-2]) / (hs[-1] - hs[-2])
            v = r2[-1] + max(0.0, k) * (a - hs[-1])
        else:
            i = int(np.searchsorted(hs, a))            # hs[i-1] <= a < hs[i]
            i = min(max(i, 1), len(hs) - 2)
            x0, x1, x2 = hs[i - 1], hs[i], hs[i + 1]
            y0, y1, y2 = r2[i - 1], r2[i], r2[i + 1]
            v = (y0 * (a - x1) * (a - x2) / ((x0 - x1) * (x0 - x2))
                 + y1 * (a - x0) * (a - x2) / ((x1 - x0) * (x1 - x2))
                 + y2 * (a - x0) * (a - x1) / ((x2 - x0) * (x2 - x1)))
        return math.sqrt(max(0.0, v))

    def _shape_at(self, cos_t, sin_t, H):
        """для наклона: drop - на сколько нижняя точка ниже конца оси; mid - середина сечения на высоте H над
        нижней точкой вдоль направления наклона (от конца оси), мм"""
        a_max = self.profile[-1][0] * 1.5 + 5.0
        A = np.linspace(0.0, a_max, 3001)
        R_ = np.array([self._profile_r(x) for x in A])
        drop = -float(np.min(A * cos_t - R_ * sin_t))
        z_b = H - drop                                    # высота луча над концом оси
        ok = np.abs(A * cos_t - z_b) <= R_ * sin_t
        if not np.any(ok):
            raise LaserTcpError("луч на высоте %.2f мм не пересекает кончик по профилю" % H)
        a_lo, a_hi = A[ok][0], A[ok][-1]
        if a_hi >= A[-2]:
            self.log("  ВНИМАНИЕ: сечение выходит за измеренный профиль - увеличьте profile_heights")
        mid = z_b * cos_t / sin_t - (a_lo + a_hi) / (2 * sin_t)   # e-координата: e = z cot - a / sin
        return drop, mid

    def _measure_auto(self, R, t_hat, C_hat, label, coarse=False):
        u1, u2, n = self.u1, self.u2, self.n
        C_hat = np.asarray(C_hat, float).copy()
        d = R @ self.axis_f
        cos_t = max(1e-6, -(d @ n))
        sin_t = math.sqrt(max(0.0, 1 - cos_t * cos_t))
        vertical = sin_t < 0.05
        if vertical:
            par_u, perp_u, par_inp, perp_inp, par_dh = u1, u2, self.input_beam1, self.input_beam2, 0.0
            e = None
        else:
            if not self.profile:
                raise LaserTcpError("режим auto: первой должна идти ориентация 'сверху' (измерение профиля)")
            e = d - n * (d @ n)
            e /= np.linalg.norm(e)
            if abs(u1 @ e) >= abs(u2 @ e):
                par_u, perp_u, par_inp, perp_inp, par_dh = u1, u2, self.input_beam1, self.input_beam2, 0.0
            else:
                par_u, perp_u, par_inp, perp_inp, par_dh = u2, u1, self.input_beam2, self.input_beam1, self.beam_dh
        perp_dh = self.beam_dh if perp_inp == self.input_beam2 else 0.0

        def flange_at(center, h_flange=None):
            M = make_M(R, center - R @ t_hat)
            if h_flange is not None:
                M[:3, 3] += n * (h_flange - n @ M[:3, 3])
            return M

        def goto_M(M):
            if self.direct_moves:
                return                      # _touch сам едет в начальную точку по прямой
            cur = self.robot.get_flange()
            up_h = n @ C_hat + self.clear + self.size_guess
            path = []
            for Mx in (cur, M):
                Ms = Mx.copy()
                Ms[:3, 3] += n * (up_h - n @ (Mx[:3, 3] + R @ t_hat))
                path.append(Ms)
            path.append(M)
            self._move(path)

        # 0. грубо в плане (первый проход): тело инструмента ниже лучей на coarse_depth
        if coarse and (self.coarse_tilted or sin_t < 0.05):
            dist = 2 * self.coarse_span + self.search_range
            for beam_u, move_u, inp in ((u1, u2, self.input_beam1), (u2, u1, self.input_beam2)):
                pts = []
                body = (move_u @ -d) / max(1e-6, n @ -d) * self.coarse_depth
                for sgn in (+1, -1):
                    c0 = C_hat + beam_u * self.side_off + move_u * (sgn * self.coarse_span - body) - n * self.coarse_depth
                    M0 = flange_at(c0)
                    goto_M(M0)
                    pts.append(self._touch(M0, -sgn * move_u, dist, (inp,), slow=False))
                m = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
                C_hat += move_u * (move_u @ (m + R @ t_hat) + body - move_u @ C_hat)
            self.log("  %s: грубо в плане - центр системы по оценке %s мм" % (label, np.round(C_hat, 2)))

        # A. высота нижней точки: касание сверху лучом, лежащим в плоскости наклона (сверху - лучом 1)
        above = C_hat + par_u * self.side_off + n * (self.clear + self.size_guess)
        MA = flange_at(above)
        goto_M(MA)
        hit = self._touch(MA, -n, self.clear + self.size_guess + self.search_range, (par_inp,))
        z1 = n @ hit[:3, 3] - par_dh            # высота фланца, когда нижняя точка на высоте луча 1

        span = self.size_guess + self.clear
        dist = 2 * span + self.search_range

        def cross(beam_u, move_u, inp, dh, H, est_half=None):
            """касания луча с двух сторон, луч на H выше нижней точки; середина и полуширина.
            est_half - ожидаемая полуширина: поиск начинается ближе к краю (быстрее)"""
            h = z1 + dh - H
            sp, dd = span, dist
            if est_half is not None:
                sp = min(span, max(0.0, est_half) + self.approach_margin)
                dd = 2 * sp + self.search_range
            pts = []
            for sgn in (+1, -1):
                c0 = C_hat + beam_u * self.side_off + move_u * (sgn * sp)
                M0 = flange_at(c0, h)
                goto_M(M0)
                pts.append(self._touch(M0, -sgn * move_u, dd, (inp,)))
            m = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
            half = (move_u @ (pts[0][:3, 3] - pts[1][:3, 3])) / 2
            return m, half

        rows, rhs = [], []
        if vertical:
            # профиль: касания луча 1 (движение вдоль u2) на нескольких высотах; во втором проходе профиль
            # уже известен (от оценки TCP не зависит) - только две высоты для положения оси
            heights = self.profile_heights if not self.profile else (self.profile_heights[0], self.profile_heights[-1])
            prof, mids2 = [], []

            def est(H):
                """ожидаемая полуширина на высоте H: по уже измеренному профилю (продолжение по двум точкам)"""
                pr = self.profile or prof
                if not pr:
                    return None
                if self.profile and len(pr) > 1:
                    return self._profile_r(H)
                if len(pr) == 1:
                    return pr[-1][1] + (H - pr[-1][0])          # не круче 45 град
                (h0, r0), (h1, r1) = pr[-2], pr[-1]
                k = max(0.0, (r1 - r0) / max(h1 - h0, 1e-6))
                return r1 + max(k, 0.5) * (H - h1)

            for H in heights:
                m, half = cross(u1, u2, self.input_beam1, 0.0, H, est(H))
                prof.append((H, half))
                mids2.append((H, u2 @ (m + R @ t_hat)))
            mids1 = []
            for H in (self.profile_heights[0], self.profile_heights[-1]):
                pr_ = self.profile or prof
                e_ = float(np.interp(H, [p[0] for p in pr_], [p[1] for p in pr_]))
                m, half = cross(u2, u1, self.input_beam2, self.beam_dh, H, e_)
                mids1.append((H, u1 @ (m + R @ t_hat)))
            if not self.profile:
                self.profile = prof
            # ось может быть не строго вертикальна (ось инструмента известна примерно): положение оси на
            # конце - продолжение середин касаний к высоте 0
            hh = np.array([p[0] for p in mids2]); vv = np.array([p[1] for p in mids2])
            k2, b2 = np.polyfit(hh, vv, 1) if len(hh) > 1 else (0.0, vv[0])
            hh1 = np.array([p[0] for p in mids1]); vv1 = np.array([p[1] for p in mids1])
            k1 = (vv1[1] - vv1[0]) / (hh1[1] - hh1[0]) if hh1[1] != hh1[0] else 0.0
            b1 = vv1[0] - k1 * hh1[0]
            self.axis_tilt_deg = (math.degrees(math.atan(k1)), math.degrees(math.atan(k2)))
            # строки: u2.(R t) - u2.C = b2_est - u2.(R t_hat) ... середины уже включают оценку TCP:
            # vv = u2.(m + R t_hat) -> u2.(m0 + R t) = u2.C, где u2.m0 = b2 - u2.(R t_hat)
            r = np.zeros(6); r[:3] = u2 @ R; r[3:] = -u2
            rows.append(r); rhs.append(-(b2 - u2 @ (R @ t_hat)))
            r = np.zeros(6); r[:3] = u1 @ R; r[3:] = -u1
            rows.append(r); rhs.append(-(b1 - u1 @ (R @ t_hat)))
            self.log("  %s: профиль кончика (высота над концом : радиус), мм: %s" % (
                label, ", ".join("%.2f:%.3f" % (h_, r_) for h_, r_ in self.profile)))
            self.log("  %s: ось инструмента отклонена от вертикали на %.2f / %.2f град (вдоль u1 / u2)"
                     % (label, self.axis_tilt_deg[0], self.axis_tilt_deg[1]))
            tcp_perp = b2                                  # оценка TCP поперёк луча 1 при центрировании
            tcp_par = b1
        else:
            # симметричное касание: луч в плоскости наклона, движение поперёк
            m_s, half_s = cross(par_u, perp_u, par_inp, par_dh, self.cross_height)
            r = np.zeros(6); r[:3] = perp_u @ R; r[3:] = -perp_u
            rows.append(r); rhs.append(-(perp_u @ m_s))
            # второе касание: луч поперёк плоскости наклона, движение вдоль наклона; сдвиг - по профилю
            m_a, half_a = cross(perp_u, par_u, perp_inp, perp_dh, self.cross_height)
            drop, mid = self._shape_at(cos_t, sin_t, self.cross_height)
            ep = par_u @ e                                  # +1 или -1
            r = np.zeros(6); r[:3] = par_u @ R; r[3:] = -par_u
            rows.append(r); rhs.append(-(par_u @ m_a) - mid * ep)
            tcp_perp = perp_u @ (m_s + R @ t_hat)
            tcp_par = None
            self.log("  %s: по профилю нижняя точка ниже конца оси на %.3f мм, середина сечения сдвинута на %.3f мм; "
                     "полуширина %.3f / %.3f мм" % (label, drop, mid, half_s, half_a))

        # C. точно по высоте: луч в плоскости наклона, плоскость точно на луче
        cz = C_hat + perp_u * (tcp_perp - perp_u @ C_hat) + par_u * self.side_off
        Mz = flange_at(cz, z1 + par_dh + self.clear)
        goto_M(Mz)
        hz = self._touch(Mz, -n, self.clear + self.search_range, (par_inp,))
        r = np.zeros(6); r[:3] = n @ R; r[3:] = -n
        drop_k = 0.0 if vertical else self._shape_at(cos_t, sin_t, self.cross_height)[0]
        rows.append(r); rhs.append(par_dh + drop_k - n @ hz[:3, 3])    # n.(p + R t) - drop = n.C + dh

        if vertical:
            # разница высот лучей: то же лучом 2
            cz2 = C_hat + u2 * (tcp_perp - u2 @ C_hat) + u1 * (tcp_par - u1 @ C_hat) + u2 * self.side_off
            Mz2 = flange_at(cz2, n @ hz[:3, 3] + self.clear + abs(self.beam_dh) + 2)
            goto_M(Mz2)
            hz2 = self._touch(Mz2, -n, self.clear + self.search_range + abs(self.beam_dh) + 4, (self.input_beam2,))
            self.beam_dh = float(n @ (hz2[:3, 3] - hz[:3, 3]))
            self.log("  %s: луч 2 выше луча 1 на %.3f мм" % (label, self.beam_dh))

        cur = self.robot.get_flange()
        up = cur.copy(); up[:3, 3] += n * (self.clear + self.size_guess)
        self._move(up)
        return np.array(rows), np.array(rhs)

    # ---------------- режим "axial": центрирование поперёк оси, касание вдоль оси ----------------
    def _measure_axial(self, R, t_hat, C_hat, label, coarse=False):
        """
        Луч, перпендикулярный оси инструмента и проходящий через неё:
          1) центрирование - касания с двух сторон движением поперёк оси (в плоскости, перпендикулярной лучу),
             луч на axial_cross_mm выше конца по оси; середина - ось проходит через луч (точно для любого
             осесимметричного тела: его тень на эту плоскость симметрична относительно оси);
          2) касание кончиком вдоль оси - первым в луч входит конец оси при любой форме кончика.
        Сверху - оба луча (и разница их высот), при наклоне вокруг луча - этот луч.
        Глубина срабатывания (толщина луча) одинакова во всех ориентациях и уходит в длину TCP вдоль оси;
        её можно задать поправкой axial_delta_mm.
        """
        u1, u2, n = self.u1, self.u2, self.n
        C_hat = np.asarray(C_hat, float).copy()
        self._R_cmd = R
        a = R @ self.axis_f                                     # ось в базе, к кончику
        a = a / np.linalg.norm(a)
        rows, rhs = [], []
        dc = self.axial_cross_mm

        def M_tip(tip):
            return make_M(R, tip - R @ t_hat)

        def tip_of(M):
            return M[:3, 3] + R @ t_hat

        def beam_point(beam_u, dh):
            return C_hat + n * dh + beam_u * self.axial_side_off

        def axial(P, inp, slow=True):
            """касание кончиком вдоль оси; P - точка луча на оси (по оценке)"""
            self._cur_label = "%s: вдоль оси, луч %d" % (label, 1 if inp == self.input_beam1 else 2)
            start = P - a * self.clear
            return self._touch(M_tip(start), a, self.clear + self.search_range, (inp,), slow=slow)

        def axial_row(hit, dh):
            self._row_labels.append(self._cur_label)
            # поворот - фактический (по контроллеру в момент касания), а не заданный
            r = np.zeros(6); r[:3] = a @ hit[:3, :3]; r[3:] = -a
            rows.append(r); rhs.append(a @ (n * dh) - a @ hit[:3, 3])

        def cross(P, beam_u, inp, dh, est_half, dc=dc, move=None):
            """центрирование поперёк оси; возвращает направление, поправку кончика поперёк оси, полуширину.
            move - направление движения (по умолчанию поперёк оси в плоскости, перпендикулярной лучу)"""
            if move is None:
                b = np.cross(beam_u, a)
                self._cur_label = "%s: поперёк оси, луч %d" % (label, 1 if inp == self.input_beam1 else 2)
            else:
                b = np.asarray(move, float)
                self._cur_label = "%s: вдоль луча наклона, луч %d" % (label, 1 if inp == self.input_beam1 else 2)
            b = b / np.linalg.norm(b)
            sp = self.size_guess + self.clear
            if est_half is not None:
                sp = min(sp, est_half + self.approach_margin)
            dd = 2 * sp + self.search_range
            # первый край - с верхней стороны (движение сверху вниз), второй - обратным ходом: инструмент
            # проходит луч насквозь, с места освобождения луча + axial_exit_mm ищется край снизу вверх.
            # Так инструмент не уходит глубоко вниз со стороны наклона и не задевает систему.
            s0 = 1.0 if b @ n >= 0 else -1.0
            d = -s0 * b                                          # первое движение: вниз (или горизонтально)
            pts = [self._touch(M_tip(P + a * dc + b * (s0 * sp)), d, dd, (inp,))]
            M_free = self._pass_through(d, dd, (inp,))
            if M_free is None:
                raise LaserTcpError("центрирование: инструмент не прошёл луч насквозь за %.1f мм" % dd)
            M2 = M_free.copy()
            M2[:3, 3] += d * self.axial_exit_mm
            pts.append(self._touch(M2, -d, self.axial_exit_mm + 2 * self.backoff + self.search_range, (inp,)))
            if s0 < 0:
                pts.reverse()                                    # pts[0] - со стороны +b
            m = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
            half = (b @ (pts[0][:3, 3] - pts[1][:3, 3])) / 2
            R_act = pts[0][:3, :3]                               # фактический поворот (по контроллеру)
            r = np.zeros(6); r[:3] = b @ R_act; r[3:] = -b
            self._row_labels.append(self._cur_label)
            rows.append(r); rhs.append(b @ (n * dh) - b @ m)
            corr = b @ (tip_of(make_M(R, m)) - P)
            return b, corr, half

        vertical = math.sqrt(max(0.0, 1 - (a @ n) ** 2)) < 0.05
        if vertical:
            # грубо: высоты обоих лучей (быстрый поиск), затем центрирование и точные касания вдоль оси
            P1 = beam_point(u1, 0.0)
            h1 = axial(P1, self.input_beam1, slow=False)
            C_hat += n * (n @ tip_of(h1) - n @ C_hat)
            P1 = beam_point(u1, 0.0)
            P2 = beam_point(u2, self.beam_dh)
            h2 = axial(P2, self.input_beam2, slow=False)
            self.beam_dh = float(n @ (tip_of(h2) - tip_of(h1)))
            P2 = beam_point(u2, self.beam_dh)
            b1, c1, half1 = cross(P1, u1, self.input_beam1, 0.0, self._axial_half)
            b2, c2, half2 = cross(P2, u2, self.input_beam2, self.beam_dh, self._axial_half)
            self._axial_half = max(half1, half2)
            # точные касания вдоль оси: кончик на луче с учётом центрирования по обоим лучам
            hp1 = axial(P1 + b1 * c1 + b2 * c2, self.input_beam1)
            axial_row(hp1, 0.0)
            hp2 = axial(P2 + b1 * c1 + b2 * c2, self.input_beam2)
            self.beam_dh = float(n @ (hp2[:3, 3] - hp1[:3, 3]))
            self.log("  %s: полуширина на %.1f мм от конца %.3f / %.3f мм, луч 2 выше луча 1 на %.3f мм"
                     % (label, dc, half1, half2, self.beam_dh))
        else:
            # наклон вокруг луча, перпендикулярного оси
            if abs(u1 @ a) <= abs(u2 @ a):
                beam_u, inp, dh = u1, self.input_beam1, 0.0
            else:
                beam_u, inp, dh = u2, self.input_beam2, self.beam_dh
            if abs(beam_u @ a) > 0.05:
                raise LaserTcpError("режим 'axial': наклон должен быть вокруг одного из лучей (u1/u2)")
            P = beam_point(beam_u, dh)
            # в первом проходе положение кончика при наклоне известно грубо (ошибка TCP поворачивается вместе
            # с инструментом) - поиск края с полного расстояния
            dc_t = max(dc, self.axial_cross_first_mm) if self._first_pass else dc
            est = None if self._first_pass else self._axial_half
            b, corr, half = cross(P, beam_u, inp, dh, est, dc_t)
            corr_s, half_s = 0.0, float("nan")
            if self.axial_center_inplane:
                # второй луч лежит в плоскости наклона: касания с двух сторон движением вдоль луча наклона
                # (перпендикулярно и оси, и плоскости наклона) - инструмент точно над пересечением лучей
                inp_o = self.input_beam2 if inp == self.input_beam1 else self.input_beam1
                dh_o = self.beam_dh if inp == self.input_beam1 else 0.0
                est_o = None if est is None else est / max(abs(a @ n), 0.3)
                _, corr_s, half_s = cross(P + b * corr, beam_u, inp_o, dh_o, est_o, dc_t, move=beam_u)
            hp = axial(P + b * corr + beam_u * corr_s, inp)
            axial_row(hp, dh)
            self.log("  %s: полуширина %.3f / %.3f мм, поправка поперёк оси %+.3f мм, вдоль луча наклона %+.3f мм"
                     % (label, half, half_s, corr, corr_s))

        cur = self.robot.get_flange()
        up = cur.copy(); up[:3, 3] += n * (self.clear + self.size_guess)
        self._move(up)
        return np.array(rows), np.array(rhs)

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

    def _preview(self, t_hat, C_hat, R0):
        """подъезд над предполагаемый центр системы и подтверждение оператором"""
        n = self.n
        wr = self._wr()
        target = np.asarray(C_hat, float) + n * (wr + self.preview_height)
        cur = self.robot.get_flange()
        R_cur = cur[:3, :3]
        c_cur = cur[:3, 3] + R_cur @ t_hat
        path = []
        # сначала поворот к вертикали на месте (шагами вокруг оценки кончика), затем по прямой к точке
        w = rot_log(R0 @ R_cur.T)
        ang = np.linalg.norm(w)
        steps = max(1, int(math.ceil(math.degrees(ang) / self.reorient_step_deg)))
        for k in range(1, steps + 1):
            Rk = (axis_angle(w, ang * k / steps) if ang > 1e-9 else np.eye(3)) @ R_cur
            path.append(make_M(Rk, c_cur - Rk @ t_hat))
        path.append(make_M(R0, target - R0 @ t_hat))
        self.log("подъезд: кончик на %.0f мм над предполагаемым центром лучей %s мм" % (self.preview_height, np.round(C_hat, 1)))
        self._move(path)
        if self.confirm is not None:
            text = ("Кончик инструмента должен стоять примерно над пересечением лучей, на %.0f мм выше них.\n"
                    "Если так - продолжить, иначе - отменить и поправить center_mm / tcp_guess_mm." % self.preview_height)
            if not self.confirm(text):
                raise LaserTcpError("калибровка отменена оператором после подъезда к системе")

    def _calibrate_axis(self, R0, t_hat, C_hat):
        """
        Ось инструмента во фланце: инструмент вертикален (по текущей оценке оси), касания лучей с двух сторон
        на двух высотах над кончиком (axis_heights). Середины касаний - точки оси (для осесимметричного
        стержня - при любом небольшом наклоне); по разнице на двух высотах - направление оси.
        Окно системы должно быть сквозным: кончик уходит ниже лучей на axis_heights[-1].
        Возвращает (ось во фланце, новая вертикальная ориентация, уточнённый центр в плане).
        """
        u1, u2, n = self.u1, self.u2, self.n
        R = R0
        C_hat = np.asarray(C_hat, float).copy()
        sz = self.size_guess if self.tip in ("auto", "axial") else max(self.tool_radius, self.ball_radius)

        def flange_at(center, h_flange=None):
            M = make_M(R, center - R @ t_hat)
            if h_flange is not None:
                M[:3, 3] += n * (h_flange - n @ M[:3, 3])
            return M

        tol = [self.axis_height_tol]       # пока высота лучей не измерена - переезды выше на tol

        def goto_M(M):
            if self.direct_moves:
                return                      # _touch сам едет в начальную точку по прямой
            cur = self.robot.get_flange()
            up_h = n @ C_hat + self.clear + sz + tol[0]
            path = []
            for Mx in (cur, M):
                Ms = Mx.copy()
                Ms[:3, 3] += n * (up_h - n @ (Mx[:3, 3] + R @ t_hat))
                path.append(Ms)
            path.append(M)
            self._move(path)

        self.log("ось инструмента: касания на высотах %s мм над кончиком" % (list(self.axis_heights),))
        # грубо в плане (кончик глубже на tol: высота центра пока известна приблизительно; окно сквозное)
        dist = 2 * self.coarse_span + self.search_range
        for beam_u, move_u, inp in ((u1, u2, self.input_beam1), (u2, u1, self.input_beam2)):
            pts = []
            for sgn in (+1, -1):
                c0 = C_hat + beam_u * self.side_off + move_u * (sgn * self.coarse_span) - n * (self.coarse_depth + tol[0])
                M0 = flange_at(c0)
                goto_M(M0)
                pts.append(self._touch(M0, -sgn * move_u, dist, (inp,), slow=False))
            m = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
            C_hat += move_u * (move_u @ (m + R @ t_hat) - move_u @ C_hat)
        self.log("  грубо в плане: центр лучей %s мм" % np.round(C_hat, 2).tolist())
        # высота кончика (луч 1): начало выше и поиск длиннее на tol
        above = C_hat + u1 * self.side_off + n * (self.clear + sz + tol[0])
        MA = flange_at(above)
        goto_M(MA)
        hit = self._touch(MA, -n, self.clear + sz + self.search_range + 2 * tol[0], (self.input_beam1,))
        z1 = n @ hit[:3, 3]
        # высота лучей теперь известна: поправить центр (нижняя точка кончика на луче 1)
        h_tip = n @ (hit[:3, 3] + R @ t_hat)
        self.log("  высота луча 1: %.2f мм (по оценке было %.2f мм, разница %+.2f мм)"
                 % (h_tip, n @ C_hat, h_tip - n @ C_hat))
        C_hat += n * (h_tip - n @ C_hat)
        tol[0] = 0.0
        span = sz + self.clear
        dist = 2 * span + self.search_range
        mids = {}
        for H in self.axis_heights:
            for beam_u, move_u, inp, dh in ((u1, u2, self.input_beam1, 0.0), (u2, u1, self.input_beam2, self.beam_dh)):
                pts = []
                for sgn in (+1, -1):
                    c0 = C_hat + beam_u * self.side_off + move_u * (sgn * span)
                    M0 = flange_at(c0, z1 + dh - H)
                    goto_M(M0)
                    pts.append(self._touch(M0, -sgn * move_u, dist, (inp,)))
                m = (pts[0][:3, 3] + pts[1][:3, 3]) / 2
                mids[(H, inp)] = move_u @ (m + R @ t_hat)     # оценка TCP поперёк луча, когда ось на луче
        cur = self.robot.get_flange()
        up = cur.copy(); up[:3, 3] += n * (self.axis_heights[-1] + self.clear + sz)
        self._move(up)
        H0, H1 = self.axis_heights[0], self.axis_heights[-1]
        # ось на высоте H смещена от кончика на up_h * H / up_n; середины - это где оценка TCP, когда ось на
        # луче: чем выше точка оси смещена в +u, тем дальше в -u оценка TCP -> наклон k = -(dmid / dH)
        k2 = -(mids[(H1, self.input_beam1)] - mids[(H0, self.input_beam1)]) / (H1 - H0)   # вдоль u2
        k1 = -(mids[(H1, self.input_beam2)] - mids[(H0, self.input_beam2)]) / (H1 - H0)   # вдоль u1
        up_b = n + u1 * k1 + u2 * k2
        d_b = -up_b / np.linalg.norm(up_b)                    # ось в базе: от фланца к кончику
        axis_new = R.T @ d_b
        ang = math.degrees(math.acos(max(-1.0, min(1.0, axis_new @ self.axis_f))))
        self.log("  ось инструмента во фланце %s (было %s), поправка %.3f град"
                 % (np.round(axis_new, 5).tolist(), np.round(self.axis_f, 5).tolist(), ang))
        # новая вертикальная ориентация: повернуть фланец так, чтобы ось стала строго вниз
        ax = np.cross(d_b, -n)
        s_ = np.linalg.norm(ax)
        R_new = axis_angle(ax, math.atan2(s_, d_b @ (-n))) @ R if s_ > 1e-12 else R
        # кончик: продолжение середин к высоте 0 - положение в плане
        for beam_u, move_u, inp in ((u1, u2, self.input_beam1), (u2, u1, self.input_beam2)):
            m0 = mids[(H0, inp)] - (mids[(H1, inp)] - mids[(H0, inp)]) / (H1 - H0) * H0
            C_hat += move_u * (m0 - move_u @ C_hat)
        return axis_new, R_new, C_hat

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
        wr = self._wr()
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
        if self.axis_probe:
            deep = C_hat - n * (self.axis_heights[-1] + self.search_range)
            for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                add(R0, deep + u1 * (a * (wr + self.clear + self.search_range)) + u2 * (b * (wr + self.clear + self.search_range)),
                    "измерение оси: кончик на %.0f мм ниже лучей" % (self.axis_heights[-1] + self.search_range))
                add(R0, top, "измерение оси, над системой")
            R_prev = R0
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
        особые положения, самопересечения, стол. Позы калибровки проверяются одинаково для текущего места
        и для кандидатов - от точки над системой, во всех конфигурациях робота (turn) и со всеми знаками
        наклонов. Подъезд к системе проверяется отдельно:
          - в текущей конфигурации - по прямой (как в _preview);
          - со сменой конфигурации - подъём на reach_lift_mm, поворот по суставам (путь проверяется
            на самопересечения и стол), спуск по прямой.
        Если нигде не проходит - ищет ближайшее место для лазерной системы и останавливает калибровку.
        Возвращает ориентации; план подъезда - в self._transition (None - по прямой).
        """
        from rc5_reach import Rc5Model, ReachChecker
        self._transition = None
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

        n = self.n
        t_hat = np.asarray(t_hat, float)
        wr = self._wr()

        # варианты наклонов: сначала заданный
        variants = [list(orientations)]
        tilts = [o for o in orientations if o[0]]
        if self.tip == "axial" and len(tilts) >= 4:
            # 4 стороны: меньший наклон и/или без одной из сторон (достаточно наклонов вокруг обоих лучей)
            def scaled(k, drop=None):
                return [(a, d * k if a else d) for i, (a, d) in enumerate(orientations) if i != drop]
            drops = [i for i, o in enumerate(orientations) if o[0]
                     and sum(1 for o2 in orientations if o2[0] == o[0]) > 1]
            for k in self.reach_tilt_scales:
                for drop in [None] + drops:
                    v = scaled(k, drop)
                    if v not in variants:
                        variants.append(v)
        else:
            for s1 in (1, -1):
                for s2 in (1, -1):
                    v = [(a, (d * (s1 if a == "u1" else s2) if a else d)) for a, d in orientations]
                    if v not in variants:
                        variants.append(v)

        def head(C):
            """точка поворота (высоко над системой) и точка предпросмотра, обе с ориентацией R0"""
            P = np.asarray(C, float) + n * (wr + self.preview_height)
            M_pre = make_M(R0, P - R0 @ t_hat)
            M_hi = M_pre.copy()
            M_hi[:3, 3] += n * self.reach_lift_mm
            return M_hi, M_pre

        max_variants_fast = 6

        def calib_ok(C, q_start, stop_first, from_hi=True):
            """позы калибровки от точки над системой (M_hi -> M_pre -> ...) из конфигурации q_start"""
            M_hi, M_pre = head(C)
            first = None
            for iv, v in enumerate(variants if not stop_first else variants[:max_variants_fast]):
                poses = ([(M_hi, "над системой (поворот)")] if from_hi else []) + [(M_pre, "над системой")] + \
                    self.plan_poses(t_hat, C, R0, v, None)
                ok, probs, _ = chk.check_path(poses, q_start, stop_at_first=stop_first or iv > 0)
                if ok:
                    return v, []
                if first is None:
                    first = probs
            return None, first

        from rc5_reach import LINK_NAMES

        def system_hit(q):
            """при повороте по суставам робот и инструмент не заходят в цилиндр лазерной системы"""
            segs = [(a, b, chk.link_radii[k], LINK_NAMES[k])
                    for k, (a, b) in enumerate(model.capsules(q, t_hat, self.reach_tool_thin_len))]
            Fl = model.flange(q)
            segs.append((segs[-1][1], Fl[:3, 3] + Fl[:3, :3] @ t_hat, 2.0, "кончик инструмента"))
            top = n @ C_hat + self.reach_system_top_mm
            for a, b, rad, name in segs:
                for f in np.linspace(0.0, 1.0, 11):
                    pt = np.asarray(a) + (np.asarray(b) - np.asarray(a)) * f
                    d = pt - C_hat
                    hor = np.linalg.norm(d - n * (n @ d))
                    if n @ pt - rad < top + self.reach_margin_mm and hor - rad < self.reach_system_radius_mm + self.reach_margin_mm:
                        return "%s задевает лазерную систему" % name
            return None

        def cfg_name(q):
            return "[" + ", ".join("%.0f" % v for v in np.degrees(q)) + "]"

        self.log("проверка поз калибровки (без движения)...")
        self.log("  центр лучей %s мм, кончик в начале на %.0f мм над ним"
                 % (np.round(C_hat, 1).tolist(), wr + self.preview_height))
        M_hi, M_pre = head(C_hat)
        all_probs = []

        # 1) текущая конфигурация, подъезд по прямой - как в _preview: поворот на месте, затем к точке
        R_cur = M_now[:3, :3]
        c_cur = M_now[:3, 3] + R_cur @ t_hat
        w = rot_log(R0 @ R_cur.T)
        ang = np.linalg.norm(w)
        appr = []
        steps = max(1, int(math.ceil(math.degrees(ang) / 5.0)))
        for k in range(1, steps + 1):
            Rk = (axis_angle(w, ang * k / steps) if ang > 1e-9 else np.eye(3)) @ R_cur
            appr.append((make_M(Rk, c_cur - Rk @ t_hat), "поворот инструмента вниз на месте"))
        appr.append((M_pre, "подъезд к системе по прямой"))
        ok_a, probs_a, qs_a = chk.check_path(appr, q_now, stop_at_first=True)
        if ok_a:
            v, probs = calib_ok(C_hat, qs_a[-1], False, from_hi=False)
            if v is not None:
                if v != list(orientations):
                    self.log("  наклоны изменены на %s - с заданными робот не проходит" % v)
                self.log("  все позы достижимы с запасом в текущей конфигурации %s" % cfg_name(q_now))
                return v
            all_probs = ["(текущая конфигурация) " + p for p in probs]
        else:
            all_probs = ["(текущая конфигурация) " + p for p in probs_a]

        # 2) другие конфигурации: подъём, поворот по суставам над системой, спуск
        if self.reach_change_config:
            M_up = M_now.copy()
            M_up[:3, 3] += n * self.reach_lift_mm
            ok_l, probs_l, qs_l = chk.check_path([(M_now, "текущее положение"),
                                                  (M_up, "подъём на %.0f мм" % self.reach_lift_mm)],
                                                 q_now, stop_at_first=True)
            if not ok_l:
                all_probs += ["(смена конфигурации) " + p for p in probs_l]
                # система стоит хорошо, мешает только текущая поза робота?
                for q_cfg in chk.solutions(M_hi, q_now):
                    if calib_ok(C_hat, q_cfg, True)[0] is not None:
                        msg = ["калибровка не начата: лазерная система стоит подходяще, но из текущей позы робота "
                               "нельзя безопасно сменить конфигурацию:"]
                        msg += ["  - " + p for p in probs_l[:6]]
                        msg.append("Переведите робот (по суставам, вручную) примерно в %s град над системой "
                                   "и запустите снова." % cfg_name(q_cfg))
                        raise LaserTcpError("\n".join(msg))
            else:
                q_up = qs_l[-1]
                sols = chk.solutions(M_hi, q_up)
                sols.sort(key=lambda q: np.max(np.abs(q - q_up)))
                self.log("  в текущей конфигурации не проходит; пробую другие конфигурации (%d решений)..." % len(sols))
                for q_cfg in sols:
                    v, probs = calib_ok(C_hat, q_cfg, False)
                    if v is None:
                        all_probs += ["(конфигурация %s) %s" % (cfg_name(q_cfg), p) for p in probs[:2]]
                        continue
                    ok_j, why = chk.check_joint_path(q_up, q_cfg, extra=system_hit)
                    if not ok_j:
                        all_probs.append("(конфигурация %s) %s" % (cfg_name(q_cfg), why))
                        continue
                    self._transition = {"M_up": M_up, "q_deg": np.degrees(q_cfg).tolist()}
                    self.log("  будет смена конфигурации: подъём на %.0f мм, поворот по суставам %s -> %s град "
                             "(наибольший поворот сустава %.0f град; путь проверен на самопересечения, стол и "
                             "лазерную систему), затем спуск к системе"
                             % (self.reach_lift_mm, cfg_name(q_up), cfg_name(q_cfg),
                                math.degrees(np.max(np.abs(q_cfg - q_up)))))
                    if v != list(orientations):
                        self.log("  наклоны изменены на %s" % v)
                    self.log("  все позы достижимы с запасом")
                    return v

        msg = ["калибровка не начата: робот не может выполнить все позы с запасом "
               "(центр лучей %s мм)." % np.round(C_hat, 1).tolist()]
        uniq = []
        for p in all_probs:
            if p not in uniq:
                uniq.append(p)
        msg += ["  - " + p for p in uniq[:10]]
        if len(uniq) > 10:
            msg.append("  ... ещё %d" % (len(uniq) - 10))

        # где поставить систему: ближайшая точка сетки, где позы калибровки проходят хоть в одной конфигурации
        seeds = chk.solutions(M_hi, q_now)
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
        self.log("  ищу место для лазерной системы (%d вариантов, %d конфигураций)..." % (len(cands), len(seeds)))
        found = None
        for dist, off in cands:
            C2 = np.asarray(C_hat, float) + off
            M2, _ = head(C2)
            for q_seed in seeds:
                q2 = model.ik(M2, q_seed, iters=100)
                if q2 is None:
                    continue
                v2, _ = calib_ok(C2, q2, True)
                if v2 is not None:
                    found = (C2, off, v2)
                    break
            if found:
                break
        if found:
            C2, off, v2 = found
            msg.append("Переместите систему калибровки на %+.0f мм по X, %+.0f мм по Y, %+.0f мм по Z базы робота"
                       % (off[0], off[1], off[2]))
            msg.append("  (центр лучей примерно в %s мм)." % np.round(C2).tolist())
            if self.center_from_robot:
                msg.append("  Затем подведите кончик инструмента на ~%.0f мм над пересечением лучей и запустите снова "
                           "(центр берётся из положения робота)." % self.preview_height)
            else:
                msg.append("  Затем впишите новый center_mm в laser_tcp_config.json (или center_mm: null - "
                           "тогда центр берётся из положения робота) и запустите снова.")
            if v2 != list(orientations):
                msg.append("  Там подойдут наклоны %s." % v2)
        else:
            msg.append("В пределах %.0f мм по горизонтали и %.0f мм по высоте подходящего места не найдено: "
                       "уменьшите tilt_deg или поверните инструмент вокруг оси на старте."
                       % (self.reach_search_mm, self.reach_search_z_mm))
        raise LaserTcpError("\n".join(msg))

    def _change_config(self):
        """смена конфигурации по плану check_reach: подъём, поворот по суставам (спуск - в _preview)"""
        tr = self._transition
        if not tr:
            return
        self.log("смена конфигурации: подъём на %.0f мм" % self.reach_lift_mm)
        self._move(tr["M_up"])
        self.log("смена конфигурации: поворот по суставам в %s град" % np.round(tr["q_deg"], 1).tolist())
        self.robot.move_joint(tr["q_deg"], self.joint_speed_deg_s)
        self._wait_done(timeout=300.0)

    # ---------------- основная функция ----------------
    def calibrate(self, tcp_guess_mm, center_mm, orientations=None, dry_run=False):
        """
        tcp_guess_mm - предполагаемый TCP во фланце (x, y, z), мм, например из CAD;
        center_mm    - точка пересечения лучей в базе робота (x, y, z), мм (примерно);
                       None - взять из текущего положения робота: кончик (по tcp_guess_mm) стоит
                       на preview_height мм над пересечением лучей.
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
        if self.tip not in ("sphere", "flat", "auto", "axial"):
            raise LaserTcpError("tip должен быть 'axial', 'auto', 'sphere' или 'flat'")
        if self.tip == "axial" and not self.axis_probe:
            raise LaserTcpError("режим 'axial' требует axis_probe: true (ось нужна до наклонов)")
        if orientations is None:
            if self.tip == "axial":
                # наклоны с четырёх сторон: вокруг луча 1 и луча 2 в обе стороны
                orientations = [(None, 0.0), ("u1", self.tilt_deg), ("u1", -self.tilt_deg),
                                ("u2", self.tilt_deg), ("u2", -self.tilt_deg)]
            else:
                orientations = [(None, 0.0), ("u1", self.tilt_deg), ("u2", self.tilt_deg)]

        self.beam_dh = 0.0                                      # высота луча 2 над лучом 1 (измеряется)
        self.profile = []
        self._axial_half = None
        self._first_pass = True
        t_hat = np.asarray(tcp_guess_mm, float).copy()
        self.center_from_robot = center_mm is None

        old_tool = None
        self._touches, self._row_labels = [], []
        log_lines = []
        log_orig = self.log

        def log_tee(msg):
            log_lines.append(time.strftime("%H:%M:%S ") + str(msg))
            log_orig(msg)
        self.log = log_tee
        debug = {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "tcp_guess_mm": list(map(float, tcp_guess_mm)),
                 "params": {k: (list(v) if isinstance(v, tuple) else v) for k, v in vars(self).items()
                            if not k.startswith("_") and k not in ("confirm", "log")
                            and isinstance(v, (int, float, str, bool, tuple, list, type(None)))}}
        if hasattr(self.robot, "get_tool"):
            old_tool = self.robot.get_tool()
        try:
            if hasattr(self.robot, "detect_convention") and getattr(self.robot, "conv", None) is None:
                self.log("правило углов контроллера: " + self.robot.detect_convention())
            if self.dh_file and hasattr(self.robot, "set_dh"):
                import os
                if os.path.exists(self.dh_file):
                    import json as _json
                    tab = _json.load(open(self.dh_file, encoding="utf-8"))["table_alpha_a_d_offset_mm"]
                    self.robot.set_dh(tab)
                    self.log("модель робота: уточнённые DH из %s (позы по углам суставов)" % self.dh_file)
                    debug["dh_table"] = tab
                else:
                    self.log("модель робота: контроллер (файл %s не найден)" % self.dh_file)
            # центр лучей - после выбора модели и правила углов (поза фланца в той же модели)
            if center_mm is None:
                M = self.robot.get_flange()
                wr = self._wr()
                C_hat = M[:3, 3] + M[:3, :3] @ t_hat - n * (wr + self.preview_height)
                self.log("центр лучей по положению робота: %s мм (кончик сейчас на %.0f мм выше)"
                         % (np.round(C_hat, 1).tolist(), wr + self.preview_height))
            else:
                C_hat = np.asarray(center_mm, float).copy()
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
                return {"ok": True, "orientations": orientations, "center_mm": C_hat.tolist(),
                        "change_config_deg": self._transition["q_deg"] if self._transition else None}
            Rs = self._rotations(R0, orientations)
            if self._transition:
                if self.confirm is not None:
                    text = ("Нужна смена конфигурации робота: подъём на %.0f мм, затем поворот по суставам в %s град "
                            "(путь проверен в модели на самопересечения, стол и лазерную систему), затем спуск к системе.\n"
                            "Продолжить?" % (self.reach_lift_mm, np.round(self._transition["q_deg"]).tolist()))
                    if not self.confirm(text):
                        raise LaserTcpError("калибровка отменена оператором перед сменой конфигурации")
                self._change_config()

            # предварительный подъезд: инструмент вертикально, кончик на preview_height над центром лучей
            if self.preview_height is not None and self.preview_height > 0:
                self._preview(t_hat, C_hat, R0)

            if self.axis_probe:
                axis_new, R0_new, C_new = self._calibrate_axis(R0, t_hat, C_hat)
                # TCP (конец оси) остаётся на месте: ось поворачивается вокруг кончика
                self.axis_f = axis_new
                self.tool_axis = tuple(axis_new)
                R0 = R0_new
                C_hat = C_new
                Rs = self._rotations(R0, orientations)
                if self.stop_after_axis:
                    cur = self.robot.get_flange()
                    up = cur.copy(); up[:3, 3] += self.n * self.reorient_lift
                    self._move(up)
                    self.log("остановка после измерения оси (stop_after_axis): ось %s, центр лучей %s мм"
                             % (np.round(axis_new, 5).tolist(), np.round(C_hat, 3).tolist()))
                    return {"stage": "axis", "tool_axis": axis_new.tolist(), "center_mm": C_hat.tolist()}

            result = None
            for pas in range(self.passes):
                self.log("проход %d: TCP %s мм, центр %s мм" % (pas + 1, np.round(t_hat, 3), np.round(C_hat, 3)))
                self._first_pass = pas == 0
                A, b = [], []
                self._row_labels = []
                R_prev = self.robot.get_flange()[:3, :3]
                for R, label in Rs:
                    self._reorient(R_prev, R, t_hat, C_hat)
                    meas = {"auto": self._measure_auto, "axial": self._measure_axial}.get(self.tip, self._measure_orientation)
                    # после измерения оси центр в плане и по высоте уже известен - грубый поиск не нужен
                    rows, rhs = meas(R, t_hat, C_hat, label, coarse=self.coarse and pas == 0 and not self.axis_probe)
                    A.append(rows); b.append(rhs)
                    R_prev = R
                A = np.vstack(A); b = np.concatenate(b)
                sv = np.linalg.svd(A, compute_uv=False)
                if sv[-1] < 1e-3 * sv[0]:
                    raise LaserTcpError("ориентации не дают решения (вырожденная система), добавьте наклоны")
                x, *_ = np.linalg.lstsq(A, b, rcond=None)
                res = A @ x - b
                t_new, C_new = x[:3], x[3:6]
                t_out = t_new + (self.axis_f * self.axial_delta_mm if self.tip == "axial" else 0.0)
                result = {
                    "tcp_mm": t_out.tolist(),
                    "center_mm": C_new.tolist(),
                    "rms_mm": float(np.sqrt(np.mean(res ** 2))),
                    "residuals_mm": res.tolist(),
                    "change_mm": float(np.linalg.norm(t_new - t_hat)),
                }
                if self.tip == "axial":
                    result["tool_axis"] = self.axis_f.tolist()
                    # углы инструмента: контроллер (правило углов, определённое по роботу) и основное ПО
                    # (RobotFrame RC5: R = Rx(A)*Ry(B)*Rz(C), мм и радианы)
                    Rt = tool_rotation_from_axis(self.axis_f)
                    conv = getattr(self.robot, "conv", None) or "zyx"
                    result["tool_rot_controller_rad"] = list(rot_to_euler(Rt, conv))
                    result["tool_rot_controller_conv"] = conv
                    a_, b_, c_ = rot_to_euler(Rt, "xyz")
                    result["tool_scanner"] = "%.3f; %.3f; %.3f; %.5f; %.5f; %.5f" % (t_out[0], t_out[1], t_out[2], a_, b_, c_)
                    result["axial_delta_mm"] = self.axial_delta_mm
                    result["beam_dh_mm"] = self.beam_dh
                if self.tip == "auto":
                    result["profile_mm"] = [list(p) for p in self.profile]
                    result["axis_tilt_deg"] = list(self.axis_tilt_deg)
                self.log("  TCP %s мм (изменение %.3f мм), центр %s мм, СКО невязок %.4f мм"
                         % (np.round(t_out, 3), result["change_mm"], np.round(C_new, 3), result["rms_mm"]))
                if "tool_scanner" in result:
                    self.log("  инструмент для контроллера: TCP %s мм, углы (%s) %s рад"
                             % (np.round(t_out, 3).tolist(), result["tool_rot_controller_conv"],
                                np.round(result["tool_rot_controller_rad"], 5).tolist()))
                    self.log("  инструмент для основного ПО (x; y; z; A; B; C): " + result["tool_scanner"])
                if len(self._row_labels) == len(res):
                    result["residual_labels"] = list(self._row_labels)
                    self.log("  невязки по уравнениям, мм:")
                    for lb, rv in zip(self._row_labels, res):
                        self.log("    %+8.3f  %s" % (rv, lb))
                debug.setdefault("passes", []).append({
                    "A": np.round(A, 9).tolist(), "b": np.round(b, 6).tolist(), "x": x.tolist(),
                    "labels": list(self._row_labels), "residuals_mm": res.tolist()})
                t_hat, C_hat = t_new, C_new
                if result["change_mm"] < 0.05:
                    break
            # контроль: ещё раз сверху - если невязки здесь большие, система сдвинулась за время калибровки
            if self.tip == "axial" and self.repeat_vertical_check and result is not None:
                R_v = Rs[0][0]
                self._reorient(self.robot.get_flange()[:3, :3], R_v, t_hat, C_hat)
                self._row_labels = []
                rows_v, rhs_v = self._measure_axial(R_v, t_hat, C_hat, "контроль сверху")
                x_f = np.concatenate([t_hat, C_hat])
                res_v = rows_v @ x_f - rhs_v
                result["repeat_vertical_residuals_mm"] = res_v.tolist()
                self.log("контроль сверху в конце (сдвиг системы / повторяемость робота), мм:")
                for lb, rv in zip(self._row_labels, res_v):
                    self.log("    %+8.3f  %s" % (rv, lb))
            # вернуться в исходную ориентацию над системой
            self._reorient(self.robot.get_flange()[:3, :3], R0, t_hat, C_hat)
            debug["result"] = result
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
            self.log = log_orig
            debug["touches"] = self._touches
            debug["log"] = log_lines
            try:
                if self.log_file:
                    with open(self.log_file, "w", encoding="utf-8") as f:
                        f.write("\n".join(log_lines) + "\n")
                if self.debug_file:
                    import json
                    with open(self.debug_file, "w", encoding="utf-8") as f:
                        json.dump(debug, f, ensure_ascii=False, indent=1, default=str)
                    # копия каждого запуска с датой и временем (для подбора DH по многим запускам)
                    if self.runs_dir and debug.get("touches"):
                        import os
                        os.makedirs(self.runs_dir, exist_ok=True)
                        fn = os.path.join(self.runs_dir, "debug_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
                        with open(fn, "w", encoding="utf-8") as f:
                            json.dump(debug, f, ensure_ascii=False, indent=1, default=str)
                        log_orig("отладка запуска сохранена: %s" % fn)
            except Exception as e:
                log_orig("не удалось записать лог/отладку: %s" % e)
