# Simulation gate for the NN (fixed 30 Nov 2026, 01:10 Cairo, before any training data was generated)

Purpose: decide whether a trained network is built for the rig. It is a necessary check, not a
prediction of rig behaviour (`lnsim` does not reproduce the rig oscillation or the 2-3x observer
speed over-read).

Simulator: `nn/common.py` (plant, drive, course observer of `analysis/lnsim.py`, plus vClamp ±0.5
and sensor emulation sigma = 0.5 quantization steps, Díaz-Romero et al. 2026 Sec. 3.4).
Teacher: V1+ (M2) = `lnsim.MPC([2000, 0, 1000], Np=20, xLim=0.15, vLim=0.5)`.

## Catches
- 20 catch states drawn once with `numpy.random.default_rng(90001)` by `common.catch_state`
  (|phi| < 15°, |phidot| < 130°/s, |x| < 30 mm, |xi| < 1.9 rad/s, |xdot| < 0.2 m/s: all recoverable).
- Each state run with V1+ and with the network, noise seed = 90100 + state index (same for both).
- Held = no drop (|phi| > 20° or |x| >= 150 mm) within 3 s (≥ 1.5 s rule satisfied).
- **Pass:** network held count ≥ V1+ held count − 1.

## Step −100 → +100 mm
- Start balanced at rest at x = −0.1 m, r = −0.1; r steps to +0.1 at t = 0.5 s; 4 s; 5 noise seeds 90200–90204.
- **Pass:** the network has the same outcome as V1+ (held / dropped) in each of the 5 runs.

## If the gate fails
Retrain once (larger network or one more DAgger round) and rerun the gate unchanged. If it fails
again, stop and report. The gate is not changed after results are seen.

Gate seeds (900xx) are not used for any training or validation data (training seeds < 90000).
