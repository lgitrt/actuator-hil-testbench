import time
import types
from pathlib import Path

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
REQUIREMENTS_FILE = ROOT / "requirements" / "requirements.yaml"


@pytest.fixture(autouse=True)
def precise_virtual_bus_timestamps(monkeypatch: pytest.MonkeyPatch) -> None:
    """Stamp virtual CAN frames with a high-resolution clock.

    time.time() ticks about every 15 ms on Windows when no other program raises the timer resolution,
    which breaks the emulated motors' rule that drops commands arriving within 2 ms of another.
    """
    try:
        import can.interfaces.virtual as virtual
    except ImportError:
        return
    monkeypatch.setattr(virtual, "time", types.SimpleNamespace(time=time.perf_counter))


def pytest_collection_modifyitems(items: list[pytest.Item]) -> None:
    requirements = yaml.safe_load(REQUIREMENTS_FILE.read_text(encoding="utf-8"))
    known_ids = {requirement["id"] for requirement in requirements}

    for item in items:
        for marker in item.iter_markers("req"):
            if (
                len(marker.args) != 1
                or not isinstance(marker.args[0], str)
                or marker.kwargs
            ):
                raise pytest.UsageError(
                    f"{item.nodeid}: @pytest.mark.req requires exactly one "
                    "requirement ID string"
                )

            requirement_id = marker.args[0]
            if requirement_id not in known_ids:
                raise pytest.UsageError(
                    f"{item.nodeid}: unknown requirement ID {requirement_id!r}"
                )

            item.user_properties.append(("requirement_id", requirement_id))
