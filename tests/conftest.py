from pathlib import Path

import pytest
import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config" / "params.yaml"


@pytest.fixture
def route_offsets():
    with open(CONFIG, encoding="utf-8") as f:
        flat = yaml.safe_load(f)["/**"]["ros__parameters"]["route_offsets"]
    return list(zip(flat[0::2], flat[1::2]))


@pytest.fixture
def route(route_offsets):
    """Старт (0, 0) і цілі за формулами (3)-(4)."""
    return [(0.0, 0.0)] + [(-dx, -dy) for dx, dy in route_offsets]
