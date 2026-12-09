"""Збирання показників експерименту (таблиця 7 методички) у словник/CSV."""
import csv
import math

FIELDS = [
    "parameter_value", "planned_length_m", "travelled_m", "planning_time_ms",
    "expanded_cells", "replans", "straight_moves", "diagonal_moves", "turns",
    "mission_time_s", "min_obstacle_distance_m", "max_point_error_m", "success",
]


class MetricsCollector:
    def __init__(self, parameter_value):
        self.values = {name: 0 for name in FIELDS}
        self.values["parameter_value"] = parameter_value
        self.values["min_obstacle_distance_m"] = math.inf
        self._last_position = None

    def add_plan(self, length_m, planning_ms, expanded, straight, diagonal, turns, is_replan):
        v = self.values
        if not is_replan:
            v["planned_length_m"] = round(v["planned_length_m"] + length_m, 3)
            v["straight_moves"] += straight
            v["diagonal_moves"] += diagonal
            v["turns"] += turns
        else:
            v["replans"] += 1
        v["planning_time_ms"] += round(planning_ms, 3)
        v["expanded_cells"] += expanded

    def add_position(self, xy, min_step=0.05):
        """Пройдена відстань; кроки менші за min_step (шум позиції під час зависання) не рахуються."""
        if self._last_position is None:
            self._last_position = xy
            return
        step = math.dist(self._last_position, xy)
        if step >= min_step:
            self.values["travelled_m"] += step
            self._last_position = xy

    def add_lidar_min(self, distance):
        if math.isfinite(distance) and distance > 0.05:
            self.values["min_obstacle_distance_m"] = min(
                self.values["min_obstacle_distance_m"], distance)

    def add_point_error(self, error):
        self.values["max_point_error_m"] = max(self.values["max_point_error_m"], error)

    def finish(self, mission_time_s, success):
        self.values["mission_time_s"] = round(mission_time_s, 2)
        self.values["success"] = "так" if success else "ні"
        self.values["travelled_m"] = round(self.values["travelled_m"], 3)
        self.values["max_point_error_m"] = round(self.values["max_point_error_m"], 3)
        if math.isinf(self.values["min_obstacle_distance_m"]):
            self.values["min_obstacle_distance_m"] = ""
        return dict(self.values)


def append_csv(path, row):
    try:
        with open(path, "x", newline="", encoding="utf-8") as f:
            csv.DictWriter(f, FIELDS).writeheader()
    except FileExistsError:
        pass
    with open(path, "a", newline="", encoding="utf-8") as f:
        csv.DictWriter(f, FIELDS).writerow(row)
