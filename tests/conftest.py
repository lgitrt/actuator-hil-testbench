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


def pytest_addoption(parser: pytest.Parser) -> None:
    """Command-line options of the hardware tests.

    pytest only reads options from a conftest.py that is loaded at start-up, which is why they live here
    and not in tests/hil/conftest.py.
    """
    parser.addoption("--hil", action="store_true", help="Test motor and CAN bus on real hardware")
    parser.addoption(
        "--hil-motion",
        action="store_true",
        help="also run the hardware tests that move the shaft (motor clamped with a free shaft, hands clear)",
    )
    parser.addoption("--hil-interface", default="pcan", help="Type of CAN adapter")
    parser.addoption("--hil-channel", default="PCAN_USBBUS1", help="CAN channel")
    parser.addoption("--hil-id", default=1, type=int, help="CAN ID of HIL motor under test")


def pytest_collection_modifyitems(items: list[pytest.Item], config: pytest.Config) -> None:
    # Called by pytest after it has collected all tests and before it runs them.
    # Skipped tests still end up in the JUnit report, so the matrix shows SKIP instead of hiding them.
    skip_hil = pytest.mark.skip(reason="needs the actuator: run with --hil")
    skip_motion = pytest.mark.skip(reason="moves the shaft: run with --hil --hil-motion")
    for item in items:
        if "hil" in item.keywords and not config.getoption("--hil"):
            item.add_marker(skip_hil)
        elif "motion" in item.keywords and not config.getoption("--hil-motion"):
            item.add_marker(skip_motion)

    # Every req marker must name exactly one requirement from requirements.yaml; the ID is written
    # into the JUnit report, where tools/trace_matrix.py picks it up.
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
