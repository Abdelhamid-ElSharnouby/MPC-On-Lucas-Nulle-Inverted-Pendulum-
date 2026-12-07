#!/bin/bash
# NN pipeline with M3 as teacher (7 Dec 2026). Same commands and seeds as README (30 Nov), outputs suffixed _m3.
# Resumable: a step is skipped if its output exists.
set -e
cd "$(dirname "$0")"
W=4
step() { out=$1; shift; if [ -f "$out" ]; then echo "skip $out"; else date; echo "== $*"; "$@"; fi; }
step results/gate_M3.json            python3 gate.py --out results/gate_M3.json
step data/teacher_m3.npz             python3 gen_data.py --mode teacher --n-catch 400 --n-step 300 --seed 1000 --ep-offset 0 --out data/teacher_m3.npz --workers $W
step models/net_v1_m3.npz            python3 train.py --data data/teacher_m3.npz --out models/net_v1_m3
step data/dagger1_m3.npz             python3 gen_data.py --mode dagger --net models/net_v1_m3.npz --n-catch 200 --n-step 100 --seed 20000 --ep-offset 10000 --out data/dagger1_m3.npz --workers $W
step models/net_d1_m3.npz            python3 train.py --data data/teacher_m3.npz data/dagger1_m3.npz --init models/net_v1_m3 --lr 5e-4 --epochs 150 --out models/net_d1_m3
step data/dagger2_m3.npz             python3 gen_data.py --mode dagger --net models/net_d1_m3.npz --n-catch 200 --n-step 150 --seed 40000 --ep-offset 20000 --out data/dagger2_m3.npz --workers $W
step models/net_d2_m3.npz            python3 train.py --data data/teacher_m3.npz data/dagger1_m3.npz data/dagger2_m3.npz --init models/net_d1_m3 --lr 5e-4 --epochs 150 --out models/net_d2_m3
step results/gate_net_d2_m3.json     python3 gate.py --net models/net_d2_m3.npz --out results/gate_net_d2_m3.json
step results/eval_net_d2_m3.json     python3 evaluate.py --net models/net_d2_m3.npz --out results/eval_net_d2_m3.json
date; echo "== export"; python3 export_matlab.py --net models/net_d2_m3.npz
date; echo DONE
