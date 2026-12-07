# Simulation gate for the NN with M3 as teacher (fixed 7 Dec 2026, ~20:30 Cairo, before any M3 training data was generated)

Reason: on 2 Dec M3 (V1+ without the speed limit) became the main MPC and the NN teacher
(`Lab_Plan_Dec2026.md` 6.1). The 30 Nov network (commit `3dfc45a`, `GATE.md`) imitated M2.

**Only the teacher changes.** Everything else is identical to `GATE.md` (30 Nov), which stays the
reference text:
- Teacher: `nn/common.py`, `TEACHER = 'M3'` → `lnsim.MPC([2000, 0, 1000], Np=20, xLim=0.15, vLim=Inf)`.
  vClamp ±0.5 and sensor emulation (sigma = 0.5 quantization steps) unchanged.
- Catches: same 20 states (`default_rng(90001)`), same noise seeds 90100 + index; held = no drop
  within 3 s. **Pass:** network held ≥ teacher held − 1.
- Step −100 → +100 mm: same setup, seeds 90200–90204. **Pass:** same outcome as the teacher in each run.
- If the gate fails: retrain once (larger network or one more DAgger round), rerun unchanged; if it
  fails again, stop and report. Not changed after results are seen.
- Gate seeds (900xx) are not used for training or validation; same data-generation commands and seeds
  as the README pipeline. The output key `V1+` in the gate/evaluation JSON means "the teacher" (M3 here).

Outputs of this run use the suffix `_m3` (models/, results/), so the M2 run stays in the tree;
`matlab/NN_D.m` and the Step A files are overwritten (M2 versions in commit `3dfc45a`).
Step A: `clear; buildID = "M3"; Calculations; run('nn/matlab/stepA_check.m')` (R2025b).
