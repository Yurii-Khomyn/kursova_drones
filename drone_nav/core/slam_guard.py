"""Виявлення збою SLAM: карта Cartographer раптово «стрибнула» відносно позиції ArduPilot.

Повільний дрейф карти нормальний (кілька сантиметрів на метр шляху). Різкий стрибок,
після якого новий зсув стабільно тримається, - це корекція карти (loop closure у Cartographer):
її приймаємо. Хаотичні стрибки позиції чи кута означають, що scan matching помилився
(однакові коридори лабіринту), і летіти за такою картою небезпечно.
"""
import math

from drone_nav.core.frames import normalize_angle


class SlamGuard:
    def __init__(self, max_jump_m=0.7, max_jump_deg=25.0, smoothing=0.05, settle_samples=15):
        self.max_jump = max_jump_m
        self.max_jump_yaw = math.radians(max_jump_deg)
        self.alpha = smoothing
        self.offset = None   # згладжений зсув карти відносно ArduPilot: (dx, dy, dyaw)
        self.settle_samples = settle_samples
        self.candidate = None   # новий зсув після стрибка, який ще перевіряється на стабільність
        self.candidate_count = 0

    def _far(self, a, b):
        return (math.hypot(a[0] - b[0], a[1] - b[1]) > self.max_jump
                or abs(normalize_angle(a[2] - b[2])) > self.max_jump_yaw)

    def consistent(self, map_xy, map_yaw, ap_xy, ap_yaw):
        """True, якщо карта узгоджена з ArduPilot; згладжений зсув оновлюється лише тоді."""
        dx, dy = map_xy[0] - ap_xy[0], map_xy[1] - ap_xy[1]
        dyaw = normalize_angle(map_yaw - ap_yaw)
        if self.offset is None:
            self.offset = (dx, dy, dyaw)
            return True
        sample = (dx, dy, dyaw)
        if self._far(sample, self.offset):
            # Стрибок. Якщо новий зсув тримається settle_samples вимірів поспіль - це корекція карти.
            if self.candidate is None or self._far(sample, self.candidate):
                self.candidate_count = 1
            else:
                self.candidate_count += 1
            self.candidate = sample  # порівнюємо з попереднім виміром: стабільність, а не дрейф
            if self.candidate_count < self.settle_samples:
                return False
            self.offset = self.candidate
        self.candidate, self.candidate_count = None, 0
        ox, oy, oyaw = self.offset
        a = self.alpha
        self.offset = (ox + a * (dx - ox), oy + a * (dy - oy), oyaw + a * normalize_angle(dyaw - oyaw))
        return True


class LagGuard:
    """Відставання SLAM: Cartographer не встигає обробляти дані й публікує TF із застарілим часом.

    Карта й позиція на ній тоді «з минулого», і політ за ними веде дрон повз реальні стіни.
    lag = час повідомлення позиції ArduPilot мінус час останньої TF map -> base_link (обидва в
    часі симуляції). Невелике відставання нормальне; велике - зависаємо й чекаємо, довге - посадка.
    """
    OK, HOLD, ABORT = "ok", "hold", "abort"

    def __init__(self, max_lag_s=3.0, abort_after_s=15.0):
        self.max_lag = max_lag_s
        self.abort_after = abort_after_s
        self.lagging_since = None

    def update(self, lag_s, now_s):
        if lag_s <= self.max_lag:
            self.lagging_since = None
            return self.OK
        if self.lagging_since is None:
            self.lagging_since = now_s
        return self.ABORT if now_s - self.lagging_since > self.abort_after else self.HOLD
