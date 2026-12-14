"""Parity and CPU-cap tests for the pure-Rust native MPC solver backend."""

from pathlib import Path

import numpy as np
import pytest

from solo_mpc_hardware.core.mpc_problem import MPCProblem
from solo_mpc_hardware.core.mpc_rust import RustNativeMPCProblem, find_library
from solo_mpc_hardware.settings import load_settings

needs_rust_lib = pytest.mark.skipif(
    find_library() is None,
    reason="Rust MPC shared library not built (cargo build --release --manifest-path rust/uav3d-mpc/Cargo.toml)",
)


@needs_rust_lib
def test_rust_native_matches_casadi_with_speed_recovery_and_w_view():
    cfg_dir = Path(__file__).resolve().parents[1] / "config"
    _, _, cfg = load_settings(cfg_dir / "field.yaml", cfg_dir / "solo.yaml")
    cfg["W_view"] = 10.0
    cfg["IPOPT_OPTIONS"] = {**cfg["IPOPT_OPTIONS"], "ipopt.max_cpu_time": 2.0}
    assert cfg["SPEED_RECOVERY"] is True

    py = MPCProblem(2, 8, cfg)
    rs = RustNativeMPCProblem(2, 8, cfg)
    assert rs.warm_up() is True

    H = cfg["HORIZON_LENGTH"]
    # Overspeed initial state exercises SPEED_RECOVERY; nb_flags=[1, 0] exercises active_distance gating
    x0 = np.array([25.0, 25.0, 0.95, 0.45, 0.3, -0.1])
    A = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0], [0.707, 0.707]])
    b = np.array([27.0, -23.0, 27.0, -23.0, 0.707 * 50.0 + 2.2])
    others = [np.tile([26.2, 25.8], (H + 1, 1)), np.tile([40.0, 40.0], (H + 1, 1))]
    tgt = np.column_stack([26.5 + 0.05 * np.arange(H + 1), 25.2 + 0.02 * np.arange(H + 1)])
    kw = dict(
        x0=x0, A_hard=A, b_hard=b, A_cost=A, b_cost=b, use_corr_cost=True,
        others=others, nb_flags=[1.0, 0.0], tgt=tgt, w_search=0.0,
        slot=np.zeros((H + 1, 2)), w_slot=0.0, leader=1.0, ref=tgt[-1],
        trk_goal=tgt[-1], s_ref=0.0,
        X_init=np.tile(x0, (H + 1, 1)), U_init=np.zeros((H, 2)),
    )

    ok_p, Xp, Up = py.solve(**kw)
    ok_r, Xr, Ur = rs.solve(**kw)
    assert ok_p and ok_r, (ok_p, ok_r, rs.opti.stats())
    assert abs(py.opti.stats()["iter_count"] - rs.opti.stats()["iter_count"]) <= 2
    err = max(
        np.abs(Xp - Xr).max(),
        np.abs(Up - Ur).max(),
        np.abs(py.last_backup[0] - rs.last_backup[0]).max(),
    )
    assert err < 1e-6, f"Rust vs CasADi mismatch: {err}"


@needs_rust_lib
def test_rust_native_enforces_max_cpu_time():
    cfg_dir = Path(__file__).resolve().parents[1] / "config"
    _, _, cfg = load_settings(cfg_dir / "field.yaml", cfg_dir / "solo.yaml")
    cfg["IPOPT_OPTIONS"] = {**cfg["IPOPT_OPTIONS"], "ipopt.max_cpu_time": 1e-6}
    rs = RustNativeMPCProblem(0, 8, cfg)
    H = cfg["HORIZON_LENGTH"]
    x0 = np.array([25.0, 25.0, 0.0, 0.0, 0.0, 0.0])
    A = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]])
    b = np.array([27.0, -23.0, 27.0, -23.0])
    ok, X, U = rs.solve(
        x0=x0, A_hard=A, b_hard=b, A_cost=A, b_cost=b, use_corr_cost=True,
        others=[], nb_flags=[], tgt=np.array([29.0, 25.0]), w_search=0.0,
        slot=np.array([25.0, 25.0]), w_slot=0.0, leader=1.0, ref=np.array([29.0, 25.0]),
        trk_goal=np.array([29.0, 25.0]), s_ref=1.0,
        X_init=np.tile(x0, (H + 1, 1)), U_init=np.zeros((H, 2)),
    )
    assert not ok and X is None and U is None
    assert rs.opti.stats()["return_status"] == "Maximum_CpuTime_Exceeded"
