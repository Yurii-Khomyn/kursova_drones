from pathlib import Path

import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / "drone_nav" / "config" / "params.yaml"


@pytest.fixture
def route_offsets():
    with open(CONFIG, encoding="utf-8") as f:
        return [tuple(p) for p in yaml.safe_load(f)["mission"]["route_offsets"]]


@pytest.fixture
def route(route_offsets):
    """Старт (0, 0) і цілі за формулами (3)-(4)."""
    return [(0.0, 0.0)] + [(-dx, -dy) for dx, dy in route_offsets]
