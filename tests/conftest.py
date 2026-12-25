from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="session")
def recording() -> Path:
    return ROOT / "data" / "lab_tour.jsonl.gz"


@pytest.fixture
def world_file() -> str:
    return (ROOT / "webots" / "worlds" / "lab.wbt").read_text(encoding="utf-8")
