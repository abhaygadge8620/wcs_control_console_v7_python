import csv
import subprocess
import sys
from pathlib import Path

import pytest

pytestmark = pytest.mark.simulation


def _run(tmp_path: Path, scenario: str, *extra: str) -> Path:
    repo_root = Path(__file__).resolve().parents[2]
    output_path = tmp_path / f"{scenario}.csv"
    try:
        subprocess.run(
            [
                sys.executable,
                str(repo_root / "tools" / "simulate_tracking_profiles.py"),
                "--scenario",
                scenario,
                "--duration",
                "1.0",
                "--out",
                str(output_path),
                *extra,
            ],
            cwd=repo_root,
            check=True,
            timeout=15,
        )
    except subprocess.TimeoutExpired as exc:
        pytest.fail(f"simulate_tracking_profiles.py timed out after {exc.timeout} seconds for scenario={scenario}")
    return output_path


def test_static_large_error_simulation_runs_and_writes_csv(tmp_path: Path) -> None:
    output = _run(tmp_path, "static_large_error")
    assert output.exists()


def test_simulation_csv_includes_required_columns(tmp_path: Path) -> None:
    output = _run(tmp_path, "static_large_error")
    with output.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        assert "tracking_mode" in reader.fieldnames
        assert "scheduled_rate_pan" in reader.fieldnames
        assert "center_hold_active" in reader.fieldnames


def test_static_large_error_starts_in_static_acquire(tmp_path: Path) -> None:
    output = _run(tmp_path, "static_large_error")
    with output.open("r", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    first_mode = next(row["tracking_mode"] for row in rows if row["tracking_mode"] != "LOST")
    assert first_mode == "STATIC_ACQUIRE"


def test_dynamic_linear_7_deg_s_selects_dynamic_0_7(tmp_path: Path) -> None:
    output = _run(tmp_path, "dynamic_linear", "--linear-speed", "7")
    with output.open("r", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert any(row["tracking_mode"] == "DYNAMIC_0_7" for row in rows)


def test_figure_8_hits_reversal_curved(tmp_path: Path) -> None:
    output = _run(tmp_path, "figure_8")
    with output.open("r", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert any(row["tracking_mode"] == "REVERSAL_CURVED" for row in rows)
