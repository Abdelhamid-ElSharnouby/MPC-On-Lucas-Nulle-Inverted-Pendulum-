# analysis/

Scripts used for the methodology and checks of the thesis. They run on any PC (no LN dongle,
no MATLAB): Python 3 with `numpy`, `scipy`, `osqp` (`pip install numpy scipy osqp`).
Run from the repo root, e.g. `python analysis/check_mpc_command.py`.

| File | What it is |
|---|---|
| `lnsim.py` | Replica of the A62 setup: nonlinear pendulum, LN drive speed loop (0.5 m/s, PI 100/30, 10 m/s²), course v_set integrator, course observer, LQR or condensed MPC equivalent to `Calculations.m` Step 5 (Np 20, Nc 5 blocking, terminal cost, soft x/ẋ, hard a). Copied from the project files; two changes: `MPC.gain()` (first-move gain of the unconstrained problem) and the OSQP option `polish` removed (renamed in osqp ≥ 1.0). |
| `lnload.py` | Loads an LN scope CSV export (UTF-16/UTF-8, `;`) **by column name** (the column order changes between exports). |
| `check_mpc_command.py` | Implementation check, step 1: compares the logged MPC command with the logged LQR command computed from the same observer state, and both with the theoretical unconstrained MPC gain. |
| `sim_update_rate_check.py` | Implementation check, step 2: simulates the 0 → 100 mm step with the MPC solved every 10 ms (as built) vs every 2 ms, with and without the soft limits, and L2 with and without a 10 ms hold. |

## Results (29 Nov 2026, data `campaign-1`)

**Step 1** (`check_mpc_command.py`): the unconstrained V1+ MPC gain is within 1–7 % of the L2 gain
(theory). On the rig, from the same state, aMPC = 1.10 × aLQR(L2) (corr 0.995, L2 build, 800 samples)
and aMPC(M1) = 1.09 × aLQR(L1) (corr 0.988, M1 build, 600 samples). No error in gains, sign,
reference or terminal cost. The M2-build comparison against L1 is printed but is not a valid test
(gain vectors not proportional).

**Step 2** (`sim_update_rate_check.py`): in the model, the 10 ms update, the soft limits and the hold
make no measurable difference at 0 → 100 mm (all variants: band reached in 0.75–0.79 s, hold std
0.1–0.2 mm; soft limits never active). The model does not reproduce the rig's hold oscillation
(std 3–8 mm on the rig) for any controller, so the M2 vs L2 gap on the rig comes from an effect
the model lacks (candidates: drive/belt friction or deadband, the observer speed over-read,
interaction of these with the 10 ms hold). Reported as an open limitation, not as a bug.
