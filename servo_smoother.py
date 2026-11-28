"""
Плавное ведение уставки суставов к цели для режима servoj (realtime).

Цель (target) может приходить с любой частотой и прыгать как угодно далеко: уставка, которая
отправляется роботу каждые dt, идёт к ней с ограниченной скоростью и ускорением, все суставы
приходят одновременно (движение по прямой в пространстве суставов). Новая цель во время движения
подхватывается без остановки; скорость реакции (speed) можно менять в любой момент.
"""
import math


class JointSmoother:
    def __init__(self, v_max: float = 60.0, a_max: float = 120.0):
        """
        v_max - максимальная скорость сустава при speed = 1, град/с
        a_max - максимальное ускорение сустава при speed = 1, град/с^2
        """
        self.v_max = v_max
        self.a_max = a_max
        self.q = None   # текущая уставка, град
        self.v = None   # текущая скорость уставки, град/с

    def reset(self, q):
        """начать с текущего положения робота (вызывать при включении servo)"""
        self.q = [float(x) for x in q]
        self.v = [0.0] * len(self.q)

    def is_moving(self, eps: float = 1e-6) -> bool:
        return self.v is not None and any(abs(x) > eps for x in self.v)

    def step(self, target, dt: float, speed: float = 1.0):
        """
        Следующая уставка через dt секунд.
        speed - скорость реакции, доля от v_max (0..1); ускорение масштабируется так же.
        """
        if self.q is None:
            if target is None:
                return None
            self.reset(target)
            return tuple(self.q)
        n = len(self.q)
        if target is None or len(target) != n:
            target = self.q                      # цели нет - плавно останавливаемся

        speed = min(max(float(speed), 0.01), 1.0)
        v_lim = self.v_max * speed
        a_lim = self.a_max * speed
        dv_max = a_lim * dt

        e = [float(target[i]) - self.q[i] for i in range(n)]
        e_max = max(abs(x) for x in e)

        for i in range(n):
            ei = e[i]
            # синхронизация: скорость и ускорение сустава пропорциональны его остатку пути,
            # тогда профили всех суставов подобны и они приходят к цели одновременно
            k = abs(ei) / e_max if e_max > 1e-12 else 0.0
            v_sync = v_lim * k
            a_sync = a_lim * k
            # скорость, с которой ещё можно остановиться точно на цели (торможение с a_sync),
            # в дискретной форме, чтобы не проскакивать цель
            if a_sync > 1e-12:
                ad = a_sync * dt
                v_brake = ad * (math.sqrt(0.25 + 2.0 * abs(ei) / (ad * dt)) - 0.5)
            else:
                v_brake = 0.0
            v_des = math.copysign(min(v_sync, v_brake), ei) if ei != 0 else 0.0

            # ускорение ограничено полным a_lim: так сустав с остаточной скоростью
            # (цель сменилась на ходу) всегда может затормозить
            dv = v_des - self.v[i]
            if dv > dv_max:
                dv = dv_max
            elif dv < -dv_max:
                dv = -dv_max
            self.v[i] += dv
            self.q[i] += self.v[i] * dt

            # доехали - фиксируем точно на цели
            if abs(float(target[i]) - self.q[i]) < 1e-6 and abs(self.v[i]) <= dv_max:
                self.q[i] = float(target[i])
                self.v[i] = 0.0
        return tuple(self.q)
