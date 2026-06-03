"""Phase 3 — collect a real Crazyflie flight log for system identification.

Runs on the REAL system (needs a Crazyradio + a flying/tethered Crazyflie). Logs
the channels :mod:`fit_params` needs to a CSV: vertical velocity, vertical
acceleration, and commanded thrust, plus position/attitude/battery for richer
fits later.

This is a hardware tool — it cannot be exercised in CI/sim. It is intentionally
dependency-light (cflib only) and writes the exact CSV schema fit_params expects.

Usage (real system):
    python3 -m q1_isaac_sim.sysid.collect_log --uri radio://0/80/2M/E7E7E7E7E7 \
        --out flight.csv --duration 30

Then fit:
    python3 -m q1_isaac_sim.sysid.fit_params --log flight.csv
"""
from __future__ import annotations

import argparse
import csv
import time


def main() -> int:
    ap = argparse.ArgumentParser(description="Record a CF flight log (cflib).")
    ap.add_argument("--uri", default="radio://0/80/2M/E7E7E7E7E7")
    ap.add_argument("--out", default="flight.csv")
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--period_ms", type=int, default=10)
    args = ap.parse_args()

    try:
        import cflib.crtp
        from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
        from cflib.crazyflie.log import LogConfig
        from cflib.crazyflie.syncLogger import SyncLogger
    except ImportError:
        raise SystemExit("cflib not installed (pip install cflib). "
                         "This tool runs on the real system only.")

    cflib.crtp.init_drivers()

    # Channels: vertical vel/acc (stateEstimate/acc), commanded thrust, pose.
    lg = LogConfig(name="sysid", period_in_ms=args.period_ms)
    for var, typ in [
        ("stateEstimate.vz", "float"),
        ("stateEstimate.az", "float"),     # accel z (gravity-removed by EKF)
        ("stabilizer.thrust", "float"),    # commanded thrust (0..65535)
        ("stateEstimate.x", "float"),
        ("stateEstimate.y", "float"),
        ("stateEstimate.z", "float"),
        ("pm.vbat", "float"),
    ]:
        lg.add_variable(var, typ)

    rows = []
    t0 = None
    print(f"[collect] connecting {args.uri} ...")
    with SyncCrazyflie(args.uri) as scf:
        with SyncLogger(scf, lg) as logger:
            for ts, data, _ in logger:
                if t0 is None:
                    t0 = ts
                t = (ts - t0) / 1000.0
                # Normalise commanded thrust 0..65535 -> 0..1 (u for the fit).
                u = data["stabilizer.thrust"] / 65535.0
                rows.append({
                    "t": t,
                    "vz": data["stateEstimate.vz"],
                    "az": data["stateEstimate.az"],
                    "u": u,
                    "x": data["stateEstimate.x"],
                    "y": data["stateEstimate.y"],
                    "z": data["stateEstimate.z"],
                    "vbat": data["pm.vbat"],
                })
                if t >= args.duration:
                    break

    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"[collect] wrote {len(rows)} rows -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
