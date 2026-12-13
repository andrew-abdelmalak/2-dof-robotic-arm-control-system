"""Export deterministic CSV data for the IEEE paper pgfplots figures.

Reuses tools/export_site_data.py (backed by src/arm_control) and verifies that
the simulated series match site/assets/circle-charts-data.js and all published
key metrics before writing paper/data/circle_low_gains.csv and
paper/data/circle_tuned_gains.csv.

Usage:
    uv run python tools/export_paper_data.py
"""

from __future__ import annotations

import csv
import importlib.util
import json
from pathlib import Path
from types import ModuleType

REPO_ROOT = Path(__file__).resolve().parents[1]
PAPER_DATA_DIR = REPO_ROOT / "paper" / "data"
SITE_DATA_JS = REPO_ROOT / "site" / "assets" / "circle-charts-data.js"
EXPORT_SCRIPT = REPO_ROOT / "tools" / "export_site_data.py"


def _load_export_site_data() -> ModuleType:
    """Import tools/export_site_data.py regardless of current working directory."""
    spec = importlib.util.spec_from_file_location("export_site_data", EXPORT_SCRIPT)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Unable to load {EXPORT_SCRIPT}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _load_site_js_payload() -> dict[str, object]:
    """Parse the committed site/assets/circle-charts-data.js payload."""
    raw = SITE_DATA_JS.read_text(encoding="utf-8")
    prefix = "window.ARM_CIRCLE_CHARTS = "
    idx = raw.find(prefix)
    if idx == -1:
        raise RuntimeError(f"Expected {prefix!r} in {SITE_DATA_JS}")
    body = raw[idx + len(prefix) :].strip().removesuffix(";")
    return json.loads(body)


def verify_metrics(payload: dict[str, object]) -> None:
    """Assert published paper and site metrics before writing CSVs."""
    charts = payload["charts"]
    assert isinstance(charts, dict)

    if SITE_DATA_JS.is_file():
        site_payload = _load_site_js_payload()
        assert site_payload["charts"] == charts, (
            "Freshly simulated series diverge from site/assets/circle-charts-data.js"
        )

    low_m = charts["circle-low-gains"]["metrics"]
    assert abs(low_m["peak_q1_rad"] - 0.36673) < 0.001
    assert abs(low_m["peak_q1_time_s"] - 1.60) <= 0.05

    tuned_m = charts["circle-tuned-gains"]["metrics"]
    assert abs(tuned_m["steady_amp_err_pct"] - 0.498) < 0.01
    assert tuned_m["steady_amp_err_pct"] < 1.0
    assert abs(tuned_m["steady_phase_err_rad"] - 0.00050) < 0.0001
    assert tuned_m["steady_phase_err_rad"] < 0.02


def _write_csv(path: Path, chart: dict[str, object]) -> None:
    """Write t,q1,qd1,q2,qd2 rows in fixed-precision comma-separated format."""
    t_vals: list[float] = chart["t"]  # type: ignore[assignment]
    q1_vals: list[float] = chart["q1"]  # type: ignore[assignment]
    qd1_vals: list[float] = chart["qd1"]  # type: ignore[assignment]
    q2_vals: list[float] = chart["q2"]  # type: ignore[assignment]
    qd2_vals: list[float] = chart["qd2"]  # type: ignore[assignment]

    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["t", "q1", "qd1", "q2", "qd2"])
        for tv, q1, qd1, q2, qd2 in zip(t_vals, q1_vals, qd1_vals, q2_vals, qd2_vals, strict=True):
            writer.writerow([f"{tv:.2f}", f"{q1:.5f}", f"{qd1:.5f}", f"{q2:.5f}", f"{qd2:.5f}"])


def main() -> None:
    """Export both circular-tracking CSV files under paper/data/."""
    export_mod = _load_export_site_data()
    payload = export_mod.build_payload()
    verify_metrics(payload)

    charts = payload["charts"]
    assert isinstance(charts, dict)
    PAPER_DATA_DIR.mkdir(parents=True, exist_ok=True)

    outputs = [
        (PAPER_DATA_DIR / "circle_low_gains.csv", charts["circle-low-gains"]),
        (PAPER_DATA_DIR / "circle_tuned_gains.csv", charts["circle-tuned-gains"]),
    ]
    for path, chart in outputs:
        _write_csv(path, chart)
        print(f"Wrote {path.relative_to(REPO_ROOT)} ({path.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
