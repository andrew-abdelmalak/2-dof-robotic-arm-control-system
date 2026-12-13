"""Build deterministic light and dark README SVG charts from site/model data.

Reuses tools/export_site_data.py (backed by src/arm_control) and verifies that
the simulated series match site/assets/circle-charts-data.js and all published
key metrics before writing light (#ffffff) and dark (#0d1117) SVGs under
docs/figures/.

Usage:
    uv run python tools/build_readme_charts.py
"""

from __future__ import annotations

import importlib.util
import json
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType

REPO_ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = REPO_ROOT / "docs" / "figures"
SITE_DATA_JS = REPO_ROOT / "site" / "assets" / "circle-charts-data.js"
EXPORT_SCRIPT = REPO_ROOT / "tools" / "export_site_data.py"

FONT_STACK = (
    '-apple-system, BlinkMacSystemFont, "Segoe UI", "Noto Sans", Helvetica, Arial, sans-serif'
)


@dataclass(frozen=True)
class Theme:
    """GitHub light or dark palette for README SVGs."""

    name: str
    bg: str
    panel_bg: str
    fg: str
    muted: str
    grid: str
    zero_grid: str
    border: str
    q1: str
    qd1: str
    q2: str
    qd2: str


THEMES: tuple[Theme, ...] = (
    Theme(
        name="light",
        bg="#ffffff",
        panel_bg="#ffffff",
        fg="#1f2328",
        muted="#59636e",
        grid="#d0d7de",
        zero_grid="#8c959f",
        border="#afb8c1",
        q1="#0969da",
        qd1="#cf222e",
        q2="#1a7f37",
        qd2="#8250df",
    ),
    Theme(
        name="dark",
        bg="#0d1117",
        panel_bg="#0d1117",
        fg="#e6edf3",
        muted="#8b949e",
        grid="#21262d",
        zero_grid="#484f58",
        border="#30363d",
        q1="#58a6ff",
        qd1="#ff7b72",
        q2="#3fb950",
        qd2="#d2a8ff",
    ),
)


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


def verify_published_metrics(payload: dict[str, object]) -> None:
    """Assert published README, paper, and site metrics before saving any SVG."""
    charts = payload["charts"]
    assert isinstance(charts, dict)

    if SITE_DATA_JS.is_file():
        site_payload = _load_site_js_payload()
        assert site_payload["charts"] == charts, (
            "Freshly simulated series diverge from site/assets/circle-charts-data.js; "
            "run tools/export_site_data.py first."
        )

    low = charts["circle-low-gains"]
    low_m = low["metrics"]
    assert abs(low_m["peak_q1_rad"] - 0.36673) < 0.001, (
        f"Low-gain peak q1 {low_m['peak_q1_rad']} does not match published ~0.37 rad (0.3667 rad)"
    )
    assert abs(low_m["peak_q1_time_s"] - 1.60) <= 0.05, (
        f"Low-gain peak time {low_m['peak_q1_time_s']} s does not match published ~1.6 s"
    )
    assert abs(low_m["min_q1_rad"] - (-0.33189)) < 0.001, (
        f"Low-gain trough q1 {low_m['min_q1_rad']} shifted unexpectedly"
    )

    tuned = charts["circle-tuned-gains"]
    tuned_m = tuned["metrics"]
    assert abs(tuned_m["steady_amp_err_pct"] - 0.498) < 0.01, (
        f"Tuned amplitude error {tuned_m['steady_amp_err_pct']}% does not match published 0.498%"
    )
    assert tuned_m["steady_amp_err_pct"] < 1.0, "Tuned amplitude error exceeds 1% bound"
    assert abs(tuned_m["steady_phase_err_rad"] - 0.00050) < 0.0001, (
        f"Tuned phase lag {tuned_m['steady_phase_err_rad']} rad does not match published 0.00050"
    )
    assert tuned_m["steady_phase_err_rad"] < 0.02, "Tuned phase lag exceeds 0.02 rad bound"
    assert abs(tuned_m["peak_q1_rad"] - 0.28518) < 0.001, (
        f"Tuned initial peak q1 {tuned_m['peak_q1_rad']} shifted unexpectedly"
    )


def _polyline_points(
    t_vals: list[float],
    y_vals: list[float],
    x0: float,
    pw: float,
    y0: float,
    ph: float,
    t_max: float = 15.0,
    y_min: float = -0.4,
    y_max: float = 0.4,
) -> str:
    """Convert (t, y) arrays to compact SVG polyline coordinates."""
    pts: list[str] = []
    y_span = y_max - y_min
    for tv, yv in zip(t_vals, y_vals, strict=True):
        px = x0 + (tv / t_max) * pw
        py = y0 + (y_max - yv) / y_span * ph
        pts.append(f"{px:.2f},{py:.2f}")
    return " ".join(pts)


def render_circle_svg(
    *,
    chart: dict[str, object],
    theme: Theme,
    title_markup: str,
    subtitle: str,
    aria_label: str,
    show_joint2: bool,
) -> str:
    """Render one deterministic light or dark circular-tracking SVG."""
    width, height = 450, 325
    pad_l, pad_r, pad_t, pad_b = 58.0, 16.0, 66.0, 44.0
    pw = width - pad_l - pad_r
    ph = height - pad_t - pad_b
    t_max = 15.0
    y_min, y_max = -0.4, 0.4
    y_span = y_max - y_min

    t_vals: list[float] = chart["t"]  # type: ignore[assignment]
    q1_vals: list[float] = chart["q1"]  # type: ignore[assignment]
    qd1_vals: list[float] = chart["qd1"]  # type: ignore[assignment]
    q2_vals: list[float] = chart["q2"]  # type: ignore[assignment]
    qd2_vals: list[float] = chart["qd2"]  # type: ignore[assignment]

    def sx(tv: float) -> float:
        return pad_l + (tv / t_max) * pw

    def sy(yv: float) -> float:
        return pad_t + (y_max - yv) / y_span * ph

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" '
        f'width="{width}" height="{height}" role="img" aria-label="{aria_label}">',
        f"  <title>{aria_label}</title>",
        "  <defs>",
        f'    <clipPath id="plot-clip-{theme.name}">',
        f'      <rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{pw:.1f}" height="{ph:.1f}"/>',
        "    </clipPath>",
        "  </defs>",
        f'  <rect width="{width}" height="{height}" fill="{theme.bg}"/>',
        f'  <rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{pw:.1f}" height="{ph:.1f}" '
        f'fill="{theme.panel_bg}"/>',
        # Header title and subtitle
        f'  <text x="16" y="22" font-family=\'{FONT_STACK}\' font-size="13.5" '
        f'font-weight="600" fill="{theme.fg}">{title_markup}</text>',
        f'  <text x="16" y="38" font-family=\'{FONT_STACK}\' font-size="10.5" '
        f'fill="{theme.muted}">{subtitle}</text>',
    ]

    # Compact legend strip above the plot frame (zero curve overlap)
    legend_y = 54.0
    if show_joint2:
        legend_items = [
            (pad_l, theme.q1, False, 'q<tspan dy="2.5" font-size="8">1</tspan>'),
            (pad_l + 60, theme.qd1, True, 'q<tspan dy="2.5" font-size="8">d1</tspan>'),
            (pad_l + 132, theme.q2, False, 'q<tspan dy="2.5" font-size="8">2</tspan>'),
            (pad_l + 192, theme.qd2, True, 'q<tspan dy="2.5" font-size="8">d2</tspan>'),
        ]
    else:
        legend_items = [
            (
                pad_l,
                theme.q1,
                False,
                'q<tspan dy="2.5" font-size="8">1</tspan>'
                '<tspan dy="-2.5" dx="3">(measured)</tspan>',
            ),
            (
                pad_l + 132,
                theme.qd1,
                True,
                'q<tspan dy="2.5" font-size="8">d1</tspan>'
                '<tspan dy="-2.5" dx="3">(reference)</tspan>',
            ),
        ]

    for lx, color, dashed, label_svg in legend_items:
        dash_attr = ' stroke-dasharray="5,3"' if dashed else ""
        sw = "1.8" if dashed else "2.2"
        lines.append(
            f'  <line x1="{lx:.1f}" y1="{legend_y:.1f}" x2="{lx + 18:.1f}" y2="{legend_y:.1f}" '
            f'stroke="{color}" stroke-width="{sw}"{dash_attr}/>'
        )
        lines.append(
            f'  <text x="{lx + 23:.1f}" y="{legend_y + 3.5:.1f}" font-family=\'{FONT_STACK}\' '
            f'font-size="10.5" fill="{theme.fg}">{label_svg}</text>'
        )

    # Horizontal gridlines and y ticks
    for idx in range(-4, 5):
        yv = idx * 0.1
        py = sy(yv)
        is_zero = idx == 0
        stroke = theme.zero_grid if is_zero else theme.grid
        sw = "1.0" if is_zero else "0.7"
        lines.append(
            f'  <line x1="{pad_l:.1f}" y1="{py:.2f}" x2="{pad_l + pw:.1f}" y2="{py:.2f}" '
            f'stroke="{stroke}" stroke-width="{sw}"/>'
        )
        tick_text = "0" if is_zero else f"{yv:.1f}"
        lines.append(
            f'  <text x="{pad_l - 7:.1f}" y="{py + 3.5:.2f}" text-anchor="end" '
            f'font-family=\'{FONT_STACK}\' font-size="10.5" fill="{theme.muted}">'
            f"{tick_text}</text>"
        )

    # Vertical gridlines and x ticks (0 to 14 by 2 s, plus 15 s right edge)
    for tv in range(0, 16, 2):
        px = sx(float(tv))
        lines.append(
            f'  <line x1="{px:.2f}" y1="{pad_t:.1f}" x2="{px:.2f}" y2="{pad_t + ph:.1f}" '
            f'stroke="{theme.grid}" stroke-width="0.7"/>'
        )
        lines.append(
            f'  <text x="{px:.2f}" y="{pad_t + ph + 16:.1f}" text-anchor="middle" '
            f'font-family=\'{FONT_STACK}\' font-size="10.5" fill="{theme.muted}">{tv}</text>'
        )

    # Plot curves (solid measured first, dashed reference on top so tracking stays legible)
    lines.append(f'  <g clip-path="url(#plot-clip-{theme.name})" fill="none">')
    if show_joint2:
        pts_q2 = _polyline_points(t_vals, q2_vals, pad_l, pw, pad_t, ph)
        lines.append(
            f'    <polyline points="{pts_q2}" stroke="{theme.q2}" '
            f'stroke-width="2.1" stroke-linejoin="round" stroke-linecap="round"/>'
        )
    pts_q1 = _polyline_points(t_vals, q1_vals, pad_l, pw, pad_t, ph)
    lines.append(
        f'    <polyline points="{pts_q1}" stroke="{theme.q1}" '
        f'stroke-width="2.1" stroke-linejoin="round" stroke-linecap="round"/>'
    )
    if show_joint2:
        pts_qd2 = _polyline_points(t_vals, qd2_vals, pad_l, pw, pad_t, ph)
        lines.append(
            f'    <polyline points="{pts_qd2}" stroke="{theme.qd2}" stroke-width="1.6" '
            f'stroke-dasharray="5,3" stroke-linejoin="round"/>'
        )
    pts_qd1 = _polyline_points(t_vals, qd1_vals, pad_l, pw, pad_t, ph)
    lines.append(
        f'    <polyline points="{pts_qd1}" stroke="{theme.qd1}" stroke-width="1.6" '
        f'stroke-dasharray="5,3" stroke-linejoin="round"/>'
    )
    lines.append("  </g>")

    # Plot border
    lines.append(
        f'  <rect x="{pad_l:.1f}" y="{pad_t:.1f}" width="{pw:.1f}" height="{ph:.1f}" '
        f'fill="none" stroke="{theme.border}" stroke-width="1.0"/>'
    )

    # Axis titles with units
    x_mid = pad_l + pw / 2.0
    y_mid = pad_t + ph / 2.0
    lines.append(
        f'  <text x="{x_mid:.1f}" y="{height - 9:.1f}" text-anchor="middle" '
        f'font-family=\'{FONT_STACK}\' font-size="11.5" font-weight="500" '
        f'fill="{theme.fg}">Time (s)</text>'
    )
    lines.append(
        f'  <text x="16" y="{y_mid:.1f}" text-anchor="middle" '
        f'transform="rotate(-90 16 {y_mid:.1f})" '
        f'font-family=\'{FONT_STACK}\' font-size="11.5" font-weight="500" '
        f'fill="{theme.fg}">Joint angle (rad)</text>'
    )
    lines.append("</svg>\n")
    return "\n".join(lines)


def build_all() -> list[Path]:
    """Verify published metrics and write all light and dark README SVGs."""
    export_mod = _load_export_site_data()
    payload = export_mod.build_payload()
    verify_published_metrics(payload)

    charts = payload["charts"]
    assert isinstance(charts, dict)
    low = charts["circle-low-gains"]
    tuned = charts["circle-tuned-gains"]
    low_m = low["metrics"]
    tuned_m = tuned["metrics"]

    specs = [
        (
            "circle_low_gains",
            low,
            (
                'Low-gain circular tracking (K<tspan dy="2.5" font-size="9.5">p</tspan>'
                '<tspan dy="-2.5" dx="3">= 5, K</tspan>'
                '<tspan dy="2.5" font-size="9.5">d</tspan>'
                '<tspan dy="-2.5" dx="3">= 1)</tspan>'
            ),
            (
                f"Peak q1 = {low_m['peak_q1_rad']:.3f} rad at {low_m['peak_q1_time_s']:.2f} s; "
                "R = 0.3 rad, \u03c9 = 0.5 rad/s"
            ),
            (
                "Low-gain circular trajectory tracking response (Kp = 5, Kd = 1): "
                "joint angle q1 overshoots to 0.367 rad at 1.60 s before converging "
                "toward reference qd1 over 0 to 15 s."
            ),
            False,
        ),
        (
            "circle_tuned_gains",
            tuned,
            (
                'Tuned circular tracking (K<tspan dy="2.5" font-size="9.5">p</tspan>'
                '<tspan dy="-2.5" dx="3">= 50, K</tspan>'
                '<tspan dy="2.5" font-size="9.5">d</tspan>'
                '<tspan dy="-2.5" dx="3">= 10)</tspan>'
            ),
            (
                f"Steady-state: {tuned_m['steady_amp_err_pct']:.2f}% amp. error, "
                f"{tuned_m['steady_phase_err_rad']:.4f} rad phase lag"
            ),
            (
                "Tuned high-gain circular trajectory tracking response (Kp = 50, Kd = 10): "
                "joint angles q1 and q2 lock onto references qd1 and qd2 within 1.5 s with "
                "0.50% amplitude error and 0.0005 rad phase lag over 0 to 15 s."
            ),
            True,
        ),
    ]

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    for stem, chart, title_markup, subtitle, aria_label, show_joint2 in specs:
        for theme in THEMES:
            svg = render_circle_svg(
                chart=chart,
                theme=theme,
                title_markup=title_markup,
                subtitle=subtitle,
                aria_label=aria_label,
                show_joint2=show_joint2,
            )
            out_path = OUT_DIR / f"{stem}_{theme.name}.svg"
            out_path.write_text(svg, encoding="utf-8")
            written.append(out_path)
    return written


def main() -> None:
    """Entry point for regenerating all README SVG charts."""
    written = build_all()
    for path in written:
        rel = path.relative_to(REPO_ROOT)
        print(f"Wrote {rel} ({path.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
