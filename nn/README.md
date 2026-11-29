# NN imitating V1+ (M2): home part, branch `nn`

Method follows Díaz-Romero, Domínguez-Morales, Rios-Navarro, Linares-Barranco, *Edge AI Imitation of
Event-Triggered MPC for an Inverted Pendulum*, Computers 15(11):794, 2026 (code: Zenodo
10.5281/zenodo.23679146, `code/training/red_eventos.py`, `controller_dagger_secloc.py`).
Run on 30 Nov 2026 (00:55–01:20 Cairo) in the Linux VM of the Claude desktop app on the laptop, Python 3.10, NumPy 2.2.6, SciPy 1.15.3, osqp 1.1.3.

## Pipeline (all commands from `nn/`)

| Step | Command | Romero's equivalent |
|---|---|---|
| Gate fixed before any data | `GATE.md`; `python gate.py --out results/gate_V1plus.json` | fixed test seeds |
| Teacher data (V1+ drives) | `python gen_data.py --mode teacher --n-catch 400 --n-step 300 --seed 1000 --ep-offset 0 --out data/teacher.npz` | Stage 2 |
| Train | `python train.py --data data/teacher.npz --out models/net_v1` | Stage 2 training |
| DAgger round 1 | `python gen_data.py --mode dagger --net models/net_v1.npz --n-catch 200 --n-step 100 --seed 20000 --ep-offset 10000 --out data/dagger1.npz` then `python train.py --data data/teacher.npz data/dagger1.npz --init models/net_v1 --lr 5e-4 --epochs 150 --out models/net_d1` | Stage 3, round 1 |
| DAgger round 2 | `python gen_data.py --mode dagger --net models/net_d1.npz --n-catch 200 --n-step 150 --seed 40000 --ep-offset 20000 --out data/dagger2.npz` then `python train.py --data data/teacher.npz data/dagger1.npz data/dagger2.npz --init models/net_d1 --lr 5e-4 --epochs 150 --out models/net_d2` | Stage 3, round 2 |
| Gate | `python gate.py --net models/net_d2.npz --out results/gate_net_d2.json` | — |
| Independent evaluation | `python evaluate.py --net models/net_d2.npz --out results/eval_net_d2.json` | Tables 15–17 |
| Export | `python export_matlab.py --net models/net_d2.npz` → `matlab/NN_D.m`, `matlab/stepA_*` | C99 header |

`data/` (17 MB) is regenerated exactly by the commands above (fixed seeds); it does not need to be committed.

## What is copied from Romero and what is not

| Item | Romero 2026 | Here | Why |
|---|---|---|---|
| Teacher in the loop, then DAgger (network drives, teacher labels, beta = 0), 2 rounds | yes | yes | — |
| Sensor emulation: Gaussian noise of 0.5 quantization steps, then rounding | yes | yes; steps from `Calculations.m` (qPos 3.375 µm, qAng 2π/65535) | — |
| Split by episode; z-score from training split, kept when fine-tuning | yes | yes | — |
| AdamW, weight decay 1e-3, cosine schedule, batch 4096, best validation weights | yes | yes | — |
| No previous output as input (copycat, their Sec. 4.5) | final network | yes | V1+ has `MVRate = 0`, so its move does not depend on it anyway |
| ReLU hidden layers, tanh output | yes (control head) | yes, a = 10·tanh(·) | output can never exceed the hard ±10 m/s² |
| Size | 20→128→128 + heads, 23.5 k params | 5→32→32→1, **1,281 params** | their network took 3.5 ms per step on a 240 MHz ESP32-S3; F28335 Control-Routine is 2 ms |
| Trigger head, event memory, 5-sample window, hold loss, state head | yes | no | V1+ is time-triggered and needs only the current state |
| Physical pre-training (Stage 1) | 500 rig recordings | no | their data is from another rig and teacher |
| Labels | teacher on the noise-free state | V1+ on the same clamped observer state the network sees | the network replaces V1+ at exactly that point of the lab model |
| Epochs | ≤ 40 | ≤ 300 (fine-tune 150), patience 30 | dataset ~10× smaller, so more passes for a similar number of updates |
| Framework | PyTorch 2.11 | NumPy (AdamW, cosine and init written out with PyTorch's formulas) | PyTorch download host was blocked in the VM |

## Results (net_d2)

**Gate (GATE.md): PASS.** Catches held: V1+ 18/20, network 18/20 (bar ≥ 17). Step −100→+100: both held 5/5.

**Independent set (seeds 60000+, 60 recoverable catches + 30 steps, same states and noise seeds for both):**

| | V1+ | Network |
|---|---|---|
| Catches held (recoverable) | 48/60, Wilson 95 % [0.68, 0.88] | 48/60, [0.68, 0.88] |
| Step −100→+100 held | 10/10 | 10/10 |
| Random steps held | 20/20 | 20/20 |
| Cases with a different outcome | — | **0 of 90** |
| Largest peak \|x\| in held runs / margin to 150 mm | 144.6 mm / 5.4 mm | 145.2 mm / 4.8 mm |
| Time with true \|ẋ\| > 0.5 m/s | 9.2 % | 9.2 % |
| Commands at \|a\| ≥ 9.99 | 2.8 % | 0.3 % (tanh approaches 10 but rarely reaches 9.99; not a fair saturation count) |

**Open-loop error against V1+ along V1+'s trajectories (26,799 states):**

| Region | n | RMSE (m/s²) | max \|error\| |
|---|---|---|---|
| All | 26,799 | 0.12 | 9.99 |
| No limit active (V1+ = its linear law) | 26,232 | 0.09 | 3.9 |
| V1+ at ±10 | 131 | 0.56 | 2.4 |
| Soft x / ẋ limit bending the move | 436 | 0.60 | 9.99 |

The network is accurate where no limit binds and about 6× worse where a limit binds. That is the region where V1+ differs from LQR (H5). One soft-limit state is off by the full range.

Cost: 5·32 + 32·32 + 32·1 = 1,216 multiply-adds, 64 ReLU, 1 tanh per 10 ms; 1,281 weights + 10 normalization constants = 5.2 kB in single precision. Time on the F28335 is **not measured yet** (Processor Load on the rig).

## Limits
- Simulation only. `lnsim` does not reproduce the rig oscillation or the 2–3× observer speed over-read, so passing in simulation is necessary, not sufficient.
- **Step A is still open:** `lnsim`'s V1+ has not yet been compared with the toolbox V1+ state by state. The unconstrained gains match the rig's LQR gains exactly (`lnsim.lqr_c` gives K_L1 and K_L2 of `Calculations.m`), so states, signs and units agree. Constrained moves are not checked yet: run `matlab/stepA_check.m`.
- One teacher, one network size, one training seed.
