"""Export deterministic circular-tracking chart data for site/index.html.

Uses src/arm_control (ArmParams, MotorParams, ComputedTorqueController, and
forward_dynamics) to reproduce the two Simulink Advanced_trial.slx circular
tracking scope figures (low gains Kp=5, Kd=1 and tuned gains Kp=50, Kd=10)
over t in [0, 15] s.

In matlab/Advanced_trial.slx, Stateflow ModeManager starts in OFF (mode=1,
q_d = [0, 0]) at t=0 and enters CIRCLE (mode=3) on the first major solver
step (StopTime / 50 = 15 / 50 = 0.3 s under MaxStep = auto). Modeling that
t_switch = 0.3 s transition reproduces the Simulink scope trajectories.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from scipy.integrate import solve_ivp

from arm_control.controllers import ComputedTorqueController
from arm_control.dynamics import forward_dynamics
from arm_control.params import ArmParams, MotorParams

REPO_ROOT = Path(__file__).resolve().parents[1]
OUT_PATH = REPO_ROOT / "site" / "assets" / "circle-charts-data.js"

RADIUS_RAD = 0.3
OMEGA_RAD_S = 0.5
T_SWITCH_S = 0.3
T_END_S = 15.0
DT_S = 0.05


def _circle_ref(t: float) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
    """Evaluate Advanced_trial.slx circle_traj(t) with qd_ddot = 0."""
    if t < T_SWITCH_S:
        z = np.zeros(2, dtype=np.float64)
        return z, z, z
    c = float(np.cos(OMEGA_RAD_S * t))
    s = float(np.sin(OMEGA_RAD_S * t))
    qd = np.array([RADIUS_RAD * c, RADIUS_RAD * s], dtype=np.float64)
    dqd = np.array(
        [-RADIUS_RAD * OMEGA_RAD_S * s, RADIUS_RAD * OMEGA_RAD_S * c],
        dtype=np.float64,
    )
    ddqd = np.zeros(2, dtype=np.float64)
    return qd, dqd, ddqd


def simulate_scope_circle(kp: float, kd: float) -> dict[str, object]:
    """Simulate a 15 s Simulink CIRCLE scope run and return rounded series."""
    arm = ArmParams()
    motor = MotorParams()
    ctrl = ComputedTorqueController(arm, motor, kp=(kp, kp), kd=(kd, kd), saturate=True)

    def rhs(t: float, x: NDArray[np.float64]) -> NDArray[np.float64]:
        qd, dqd, ddqd = _circle_ref(t)
        u = ctrl.compute_voltage(x[:2], x[2:], qd, dqd, ddqd)
        ddq = forward_dynamics(x[:2], x[2:], u, arm, motor, saturate_voltage=True)
        return np.concatenate([x[2:], ddq])

    n_pre = int(round(T_SWITCH_S / DT_S))
    n_total = int(round(T_END_S / DT_S)) + 1
    t_grid = np.round(np.linspace(0.0, T_END_S, n_total), 6)
    t_post = t_grid[n_pre:]

    sol = solve_ivp(
        rhs,
        (T_SWITCH_S, T_END_S),
        np.zeros(4, dtype=np.float64),
        t_eval=t_post,
        rtol=1e-8,
        atol=1e-10,
    )
    if not sol.success:
        raise RuntimeError(f"ODE integration failed for Kp={kp}, Kd={kd}: {sol.message}")

    q_pre = np.zeros((n_pre, 2), dtype=np.float64)
    q = np.vstack([q_pre, sol.y[:2].T])

    qd = np.zeros_like(q)
    for idx, t_val in enumerate(t_grid):
        qd[idx] = _circle_ref(float(t_val))[0]

    # Summary metrics (steady-state over second half, t >= 7.5 s)
    ss_idx = n_total // 2
    r_actual = np.sqrt(q[ss_idx:, 0] ** 2 + q[ss_idx:, 1] ** 2)
    amp_err_pct = float(np.max(np.abs(r_actual - RADIUS_RAD)) / RADIUS_RAD * 100.0)
    phi_actual = np.unwrap(np.arctan2(q[ss_idx:, 1], q[ss_idx:, 0]))
    phi_ref = np.unwrap(np.arctan2(qd[ss_idx:, 1], qd[ss_idx:, 0]))
    phase_err_rad = float(np.max(np.abs(phi_actual - phi_ref)))

    early_mask = t_grid <= 4.0
    peak_idx = int(np.argmax(q[early_mask, 0]))

    def _round_list(arr: NDArray[np.float64], digits: int = 5) -> list[float]:
        return [round(float(v), digits) for v in arr]

    return {
        "kp": kp,
        "kd": kd,
        "t_switch_s": T_SWITCH_S,
        "t_end_s": T_END_S,
        "dt_s": DT_S,
        "radius_rad": RADIUS_RAD,
        "omega_rad_s": OMEGA_RAD_S,
        "metrics": {
            "peak_q1_rad": round(float(q[peak_idx, 0]), 5),
            "peak_q1_time_s": round(float(t_grid[peak_idx]), 2),
            "min_q1_rad": round(float(np.min(q[:, 0])), 5),
            "end_q1_rad": round(float(q[-1, 0]), 5),
            "end_q2_rad": round(float(q[-1, 1]), 5),
            "steady_amp_err_pct": round(amp_err_pct, 3),
            "steady_phase_err_rad": round(phase_err_rad, 5),
        },
        "t": _round_list(t_grid, 2),
        "q1": _round_list(q[:, 0]),
        "q2": _round_list(q[:, 1]),
        "qd1": _round_list(qd[:, 0]),
        "qd2": _round_list(qd[:, 1]),
    }


def build_payload() -> dict[str, object]:
    """Build the complete JSON-serializable payload for site/index.html."""
    return {
        "generator": "tools/export_site_data.py",
        "model": "src/arm_control (ArmParams, MotorParams, ComputedTorqueController)",
        "sampling_note": (
            "Uniform 0.05 s grid (301 points over 0 to 15 s) from continuous RK45 integration; "
            "ModeManager switches from OFF to CIRCLE at t = 0.30 s."
        ),
        "charts": {
            "circle-low-gains": simulate_scope_circle(kp=5.0, kd=1.0),
            "circle-tuned-gains": simulate_scope_circle(kp=50.0, kd=10.0),
        },
    }


def main() -> None:
    """Generate site/assets/circle-charts-data.js."""
    payload = build_payload()
    encoded = json.dumps(payload, separators=(",", ":"))
    content = (
        "// Generated by tools/export_site_data.py from src/arm_control. Do not edit by hand.\n"
        f"window.ARM_CIRCLE_CHARTS = {encoded};\n"
    )
    OUT_PATH.write_text(content, encoding="utf-8")
    print(f"Wrote {OUT_PATH.relative_to(REPO_ROOT)} ({len(content)} bytes)")
    for key, chart in payload["charts"].items():  # type: ignore[union-attr]
        print(f"  {key}: {chart['metrics']}")


if __name__ == "__main__":
    main()
