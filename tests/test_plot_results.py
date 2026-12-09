import importlib.util
from pathlib import Path

from drone_nav.core.metrics import MetricsCollector, append_csv

SPEC = importlib.util.spec_from_file_location(
    "plot_results", Path(__file__).resolve().parents[1] / "scripts" / "plot_results.py")
plot_results = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(plot_results)


def write_runs(path):
    for speed, time_s in ((1.0, 60.0), (0.6, 100.0), (0.6, 110.0)):
        m = MetricsCollector(speed)
        m.add_lidar_min(0.8)
        append_csv(str(path), m.finish(time_s, True))


def test_table_sorted_by_parameter(tmp_path):
    f = tmp_path / "results.csv"
    write_runs(f)
    table = plot_results.markdown_table(plot_results.load_rows(f)).splitlines()
    assert table[0].startswith("| v, м/с") and table[2].startswith("| 0.6") and table[-1].startswith("| 1.0")


def test_averages_group_by_parameter(tmp_path):
    f = tmp_path / "results.csv"
    write_runs(f)
    assert plot_results.averages(plot_results.load_rows(f), "mission_time_s") == {0.6: 105.0, 1.0: 60.0}


def test_plot_writes_png(tmp_path):
    f = tmp_path / "results.csv"
    write_runs(f)
    plot_results.plot(plot_results.load_rows(f), tmp_path / "results.png")
    assert (tmp_path / "results.png").stat().st_size > 1000
