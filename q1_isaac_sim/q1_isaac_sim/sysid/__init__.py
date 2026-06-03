"""Phase 3 — system identification (sim2real matching).

Fit physical Crazyflie parameters (thrust gain, mass, drag) from real flight
logs so the Phase 2 domain-randomization ranges can be re-centred on the true
hardware, then the policy re-trained for deployment.

Status: the fitter (:mod:`fit_params`) is implemented and self-tested on
synthetic data; it is READY but BLOCKED on real logs. Collect logs on hardware
with :mod:`collect_log` (cflib, runs on the real system) first.
"""
