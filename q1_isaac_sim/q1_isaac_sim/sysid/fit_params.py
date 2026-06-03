"""Phase 3 — fit Crazyflie thrust/drag parameters from a flight log.

Vertical-axis model (the cleanest channel to identify; linear in its params):

    a_z + g = (k_thrust/m) * u  -  (c_z/m) * v_z

where ``u`` is the commanded collective thrust (normalised 0..1 or PWM sum),
``v_z`` the vertical velocity, ``a_z`` the measured vertical acceleration, and
``g`` = 9.81. Both unknowns enter linearly, so a plain least-squares fit
recovers ``thrust_per_mass = k_thrust/m`` and ``drag_per_mass = c_z/m`` without
any optimiser. These feed back into the Phase 2 env: ``thrust_to_weight`` and
the drag used for domain randomisation.

Usage:
    # validate the fitter on synthetic data (no hardware needed)
    python3 -m q1_isaac_sim.sysid.fit_params --selftest

    # fit a real log (CSV with columns: t, vz, az, u)
    python3 -m q1_isaac_sim.sysid.fit_params --log flight.csv

Log schema (CSV header, SI units, body/world Z up):
    t      time [s]
    vz     vertical velocity [m/s]
    az     vertical acceleration [m/s^2]   (IMU acc_z minus bias, gravity-removed)
    u      commanded collective thrust [0..1]  (or normalised motor PWM sum)
Optional extra columns (vx,vy,ax,ay,...) are ignored by this 1-D fit.
"""
from __future__ import annotations

import argparse
import sys

import numpy as np

G = 9.81


def fit_vertical(vz: np.ndarray, az: np.ndarray, u: np.ndarray) -> dict:
    """Least-squares fit of (thrust_per_mass, drag_per_mass).

    Solves  az + g = thrust_per_mass*u - drag_per_mass*vz  for the two params.
    """
    A = np.column_stack([u, -vz])          # (N, 2)
    b = az + G                             # (N,)
    # np.linalg.lstsq returns (x, residuals, rank, singular_values).
    x, _res, _rank, _sv = np.linalg.lstsq(A, b, rcond=None)
    thrust_per_mass, drag_per_mass = float(x[0]), float(x[1])
    pred = A @ x
    rmse = float(np.sqrt(np.mean((pred - b) ** 2)))
    return {
        "thrust_per_mass": thrust_per_mass,   # m/s^2 per unit u  (== g*thrust_to_weight at u=1)
        "drag_per_mass": drag_per_mass,       # 1/s
        "thrust_to_weight_at_u1": thrust_per_mass / G,
        "rmse": rmse,
        "n": int(len(b)),
    }


def suggest_dr_ranges(fit: dict, spread: float = 0.15) -> dict:
    """Centre Phase 2 domain-randomisation ranges on the identified values."""
    t2w = fit["thrust_to_weight_at_u1"]
    drag = fit["drag_per_mass"]
    return {
        "thrust_to_weight": (round(t2w * (1 - spread), 3), round(t2w * (1 + spread), 3)),
        "drag_per_mass": (round(max(0.0, drag * (1 - spread)), 4), round(drag * (1 + spread), 4)),
    }


def load_csv(path: str) -> dict:
    import csv
    cols: dict[str, list[float]] = {}
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            for k, v in row.items():
                cols.setdefault(k, []).append(float(v))
    for need in ("vz", "az", "u"):
        if need not in cols:
            raise ValueError(f"log {path} missing column '{need}'. Have: {list(cols)}")
    return {k: np.asarray(v) for k, v in cols.items()}


def _selftest() -> int:
    rng = np.random.default_rng(0)
    true_tpm, true_drag = 1.9 * G, 0.6   # thrust_to_weight 1.9, drag/m 0.6
    n = 4000
    u = rng.uniform(0.0, 1.0, n)
    vz = rng.uniform(-2.0, 2.0, n)
    az = true_tpm * u - true_drag * vz - G + rng.normal(0, 0.05, n)  # +noise
    fit = fit_vertical(vz, az, u)
    print("[selftest] true thrust_per_mass=%.3f drag_per_mass=%.3f" % (true_tpm, true_drag))
    print("[selftest] fit  thrust_per_mass=%.3f drag_per_mass=%.3f rmse=%.4f"
          % (fit["thrust_per_mass"], fit["drag_per_mass"], fit["rmse"]))
    ok = (abs(fit["thrust_per_mass"] - true_tpm) < 0.2
          and abs(fit["drag_per_mass"] - true_drag) < 0.1)
    print("[selftest] suggested DR ranges:", suggest_dr_ranges(fit))
    print("[selftest]", "PASS" if ok else "FAIL")
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="Fit CF thrust/drag from a flight log.")
    ap.add_argument("--log", help="CSV flight log (columns t,vz,az,u).")
    ap.add_argument("--selftest", action="store_true",
                    help="Validate the fitter on synthetic data and exit.")
    args = ap.parse_args()

    if args.selftest:
        return _selftest()
    if not args.log:
        ap.error("provide --log <csv> or --selftest")

    data = load_csv(args.log)
    fit = fit_vertical(data["vz"], data["az"], data["u"])
    print("[fit]", {k: round(v, 4) if isinstance(v, float) else v for k, v in fit.items()})
    print("[fit] suggested Phase 2 DR ranges:", suggest_dr_ranges(fit))
    return 0


if __name__ == "__main__":
    sys.exit(main())
