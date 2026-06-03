# Phase 3 — System Identification (sim2real)

Fit the real Crazyflie's physical parameters from flight logs, then re-centre
the Phase 2 domain-randomisation ranges on them and re-train for deployment.

## Status: READY, BLOCKED on real flight logs
The fitter is implemented and self-tested on synthetic data. It needs a real
log to produce real numbers — collect one on hardware first.

## Workflow
1. **Collect** (real system, Crazyradio + CF):
   ```
   python3 -m q1_isaac_sim.sysid.collect_log --uri radio://0/80/2M/E7E7E7E7E7 \
       --out flight.csv --duration 30
   ```
   Fly some vertical excitation (throttle steps / gentle climbs & descents) so
   the thrust and drag channels are excited.

2. **Fit**:
   ```
   python3 -m q1_isaac_sim.sysid.fit_params --log flight.csv
   ```
   Prints `thrust_per_mass`, `drag_per_mass`, `thrust_to_weight_at_u1`, and
   suggested DR ranges.

3. **Re-centre Phase 2 DR** using the suggested ranges, then re-train:
   ```
   scripts/run_isaac_with_ros2.sh -m q1_isaac_sim.rl.train --headless \
       --num_envs 1024 --max_iterations 300
   ```

4. **Deploy**: export ONNX (`q1_isaac_sim.rl.play`) and drive it through the
   cflib low-level commander (attitude-rate + thrust), since the policy is a
   low-level controller — the high-level `/cf*/cmd_pos` path cannot consume it.
   See `q1_isaac_sim/rl_inference_node.py` for the obs/action contract.

## Validate the fitter (no hardware)
```
python3 -m q1_isaac_sim.sysid.fit_params --selftest
```

## Log CSV schema
`t, vz, az, u[, x, y, z, vbat]` — SI units, Z up; `u` = commanded collective
thrust normalised to 0..1.

## Notes / future work
- Current fit is the 1-D vertical thrust+drag channel (linear least squares).
  Extend to attitude/moment identification (moment_scale) and horizontal drag
  for a full model; a CMA-ES trajectory-replay fit against the Isaac sim is the
  planned upgrade (roadmap Phase 3).
