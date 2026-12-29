"""Memory, solver iterations and processor load. Feeds Table 5.6 and rows R4-R6 of Table 5.7.

Memory (linker map files; the F28335 counts in words of 16 bit, 1 kB = 1000 byte = 500 words)
  data               used words of the block RAML4L7 (constants, variables), requirement R5
  code, model file   'code' column of A62_SwingUp_Control_MPC_scops.obj in the module summary
  code, whole program   length of the sections .text + dmcfuncs + ramfuncs; also contains library functions
                     that only the MPC or the network needs
Parts, by difference of two builds
  MPC (M3)  M3 campaign-1 - LQR only        MPC (M2)  M2 campaign-1 - LQR only
  network   M3 campaign-2 - M3 campaign-1   both      N1 campaign-2 - LQR only
  The LQR-only version was built from the campaign-2 model without MPC and network. The model changes between
  campaign-1 and campaign-2 (switch, scope channel) are therefore contained in the network part and are not
  separated. No version with the network but without the MPC was built.
Solver iterations: largest value over ALL samples with Balance on, in all recordings of a build (scored or not).
  In the L1 and L2 builds the MPC runs in the background without driving the cart. It has the weights and limits
  of M2 (Calculations.m: qD = [2000 0 1000] unless M1, speed limit unless M3 or N1). In N1 it is M3.
Processor load: display readings from the laboratory notes, one per build. Not computed here.
Run from the repo root:  python analysis/res_map_compare.py      Writes analysis/out/res_map_compare.json"""
import collections, csv, glob, json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from lnload import load

MAPS = {'LQR only': 'cost_baseline/L2_costonly.map',
        'L1 campaign-1': 'data/2026-12-02/L1_campaign-1.map', 'L2 campaign-1': 'data/2026-12-02/L2_campaign-1.map',
        'M2 campaign-1': 'data/2026-12-02/M2_campaign-1.map', 'M3 campaign-1': 'data/2026-12-02/M3_campaign-1.map',
        'M3 campaign-2': 'data/2026-12-10/M3_campaign-2.map', 'N1 campaign-2': 'data/2026-12-10/N1_campaign-2.map'}
PARTS = {'MPC (M3)': ('M3 campaign-1', 'LQR only'), 'MPC (M2)': ('M2 campaign-1', 'LQR only'),
         'network': ('M3 campaign-2', 'M3 campaign-1'), 'MPC and network': ('N1 campaign-2', 'LQR only')}
MODEL = 'A62_SwingUp_Control_MPC_scops.obj'
LAB_NOTES = [  # build, reading in %, source (laboratory notes, not log.csv)
    ('LQR only', 1, 'Handover_10Dec.md section 5.3'), ('L2 campaign-1', 8, 'Handover_07Dec_evening.md section 3'),
    ('M3 campaign-1', 10, 'Handover_07Dec_evening.md section 3'),
    ('M3 campaign-2', 11, 'Handover_10Dec.md section 5.3; log.csv 9 Dec'), ('N1 campaign-2', 12, 'Handover_10Dec.md section 5.3; log.csv 9 Dec')]
KEYS = [('data', 'data'), ('code_model', 'code, model file'), ('code_program', 'code, whole program')]

def find(pattern, text, path):
    m = re.search(pattern, text, re.M)
    if not m: sys.exit(f'{path}: not found: {pattern}')
    return m

def read(path):
    s = open(path, encoding='latin-1').read(); H = r'([0-9a-f]{8})'
    mem = lambda b: [int(v, 16) for v in find(rf'^\s+{b}\s+{H}\s+{H}\s+{H}\s+{H}', s, path).groups()]
    sec = lambda n: int(find(rf'^{re.escape(n)}\s+\d\s+{H}\s+{H}', s, path).group(2), 16)
    ram, flash = mem('RAML4L7'), mem('FLASH')
    obj = [int(v) for v in find(rf'^\s+{re.escape(MODEL)}\s+(\d+)\s+(\d+)\s+(\d+)', s, path).groups()]
    code = {n: sec(n) for n in ('.text', 'dmcfuncs', 'ramfuncs')}
    return dict(file=path, linked=find(r'Linked (.*)', s, path).group(1).strip(), data=ram[2], data_total=ram[1], data_free=ram[3],
                flash_used=flash[2], code_model=obj[0], model_data=obj[1]+obj[2], sections=code, code_program=sum(code.values()))

kb = lambda w: w*2/1000
maps = {n: read(p) for n, p in MAPS.items()}
print('=== Builds [words] ===')
print(f"{'build':15s} {'data used':>9s} {'share':>6s} {'free':>6s} {'code model':>11s} {'code program':>13s} {'flash':>6s}   linked")
for n, m in maps.items():
    print(f"{n:15s} {m['data']:9d} {100*m['data']/m['data_total']:4.0f} % {m['data_free']:6d} {m['code_model']:11d} {m['code_program']:13d} {m['flash_used']:6d}   {m['linked']}")
parts = {}
print('\n=== Parts, by difference [words (kB)] ===')
print(f"{'part':16s}" + ''.join(f'{lab:>22s}' for _, lab in KEYS))
for n, (a, b) in PARTS.items():
    parts[n] = {k: maps[a][k] - maps[b][k] for k, _ in KEYS} | dict(minuend=a, subtrahend=b)
    print(f'{n:16s}' + ''.join(f"{f'{parts[n][k]} ({kb(parts[n][k]):.1f})':>22s}" for k, _ in KEYS))
    parts[n]['kB'] = {k: kb(parts[n][k]) for k, _ in KEYS}
print('Check: MPC (M3) + network against MPC and network:',
      ', '.join(f"{lab} {parts['MPC (M3)'][k]+parts['network'][k]} / {parts['MPC and network'][k]}" for k, lab in KEYS), '(not equal: M3 and N1 builds differ slightly)')
print('M3 campaign-2, 9 and 10 Dec: same data and code size:', {k: read('data/2026-12-09/M3_campaign-2.map')[k] == maps['M3 campaign-2'][k] for k, _ in KEYS})

print('\n=== Solver iterations, all recordings, Balance on ===')
Q = collections.defaultdict(list)
for r in csv.DictReader(open('log.csv', encoding='utf-8-sig')):
    d = load(f"data/{r['date']}/{r['buildID']}_{r['test']}_{r['case']}_r{r['run']}.csv", ['Balance', 'qpIter'])
    if 'qpIter' in d: Q[(r['tag'], r['buildID'], r['test'])].append(d['qpIter'][d['Balance'] > 50])
role = {'L1': 'background, M2-type MPC', 'L2': 'background, M2-type MPC', 'M1': 'drives', 'M2': 'drives', 'M3': 'drives', 'N1': 'background, M3'}
iters = []
for tag, c in sorted({k[:2] for k in Q}):
    tests = {k[2]: np.concatenate(v) for k, v in Q.items() if k[:2] == (tag, c)}; v = np.concatenate(list(tests.values()))
    e = dict(tag=tag, build=c, mpc=role[c], samples=len(v), max=int(v.max()), share_above_1=float(np.mean(v > 1)), max_per_test={t: int(q.max()) for t, q in sorted(tests.items())})
    iters.append(e); print(f"   {tag} {c}: max {e['max']:2d}, more than one iteration in {100*e['share_above_1']:.1f} % of {len(v)} samples, per test {e['max_per_test']}  ({role[c]})")

print('\n=== Processor load, display readings (laboratory notes, one per build, meaning not defined) ===')
for b, v, src in LAB_NOTES: print(f'   {b:15s} {v:3d} %   {src}')

os.makedirs('analysis/out', exist_ok=True)
json.dump(dict(builds=maps, parts=parts, iterations=iters, load_lab_notes=[dict(build=b, percent=v, source=s) for b, v, s in LAB_NOTES]),
          open('analysis/out/res_map_compare.json', 'w'), indent=1)
print('\nSaved analysis/out/res_map_compare.json')
