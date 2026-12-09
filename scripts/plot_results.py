"""Таблиця і графіки експериментів із results.csv (рядки, які дописує mission_node).

    python3 scripts/plot_results.py ~/kursova_results/results.csv
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path

COLUMNS = [
    ("parameter_value", "v, м/с"), ("planned_length_m", "Шлях план., м"),
    ("travelled_m", "Пройдено, м"), ("planning_time_ms", "Планування, мс"),
    ("expanded_cells", "Розгорнуто клітин"), ("replans", "Перебудов"),
    ("mission_time_s", "Тривалість, с"), ("min_obstacle_distance_m", "Мін. відстань, м"),
    ("max_point_error_m", "Похибка точки, м"), ("success", "Успіх"),
]
PLOTS = [("mission_time_s", "Тривалість місії, с"), ("travelled_m", "Пройдена відстань, м"),
         ("min_obstacle_distance_m", "Мін. відстань до перешкод, м"),
         ("max_point_error_m", "Макс. похибка точки, м")]


def load_rows(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def markdown_table(rows):
    lines = ["| " + " | ".join(title for _, title in COLUMNS) + " |",
             "|" + "---|" * len(COLUMNS)]
    for row in sorted(rows, key=lambda r: float(r["parameter_value"])):
        lines.append("| " + " | ".join(str(row.get(key, "")) for key, _ in COLUMNS) + " |")
    return "\n".join(lines)


def averages(rows, field):
    """Середнє значення field для кожного значення параметра (порожні клітинки пропускаються)."""
    groups = defaultdict(list)
    for row in rows:
        if row.get(field) not in ("", None):
            groups[float(row["parameter_value"])].append(float(row[field]))
    return {k: sum(v) / len(v) for k, v in sorted(groups.items())}


def plot(rows, out_path):
    import matplotlib  # pylint: disable=import-outside-toplevel
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # pylint: disable=import-outside-toplevel
    fig, axes = plt.subplots(2, 2, figsize=(10, 7))
    for ax, (field, title) in zip(axes.flat, PLOTS):
        data = averages(rows, field)
        ax.plot(list(data), list(data.values()), marker="o")
        ax.set_title(title)
        ax.set_xlabel("Гранична швидкість, м/с")
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)


def main():
    path = Path(sys.argv[1] if len(sys.argv) > 1 else "~/kursova_results/results.csv").expanduser()
    rows = load_rows(path)
    print(markdown_table(rows))
    out = path.with_name("results.png")
    plot(rows, out)
    print(f"\nГрафік: {out}")


if __name__ == "__main__":
    main()
