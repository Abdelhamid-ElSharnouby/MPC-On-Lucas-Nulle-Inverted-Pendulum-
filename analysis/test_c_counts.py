"""Test C (swing-up catches) counts from log.csv, one event per catch (A/B/C inside a file, re-catches
inside push files included). Rules (fixed during the campaign, Lab_Plan_Dec2026 section 3):
recoverable = cart at rest (|v| < 0.2 m/s) and |xi| < 1.9 rad/s; held = Balance on >= 1.5 s or seen at the rig;
catch before the window = held_unclassified (not counted); 24 Nov Balance-trigger files reported apart.
Correction of 27 Dec 2026: v and xi are computed here from the CSV files for every catch, with the written
rule (phi_dot over 50 ms AROUND the catch: one sample before to one sample after). The xi values noted in
log.csv follow that rule on all days except 2 Dec, where the window ended at the catch. log.csv is not
changed; the noted classification stays available as variant 'aslogged', and variant 'before' uses the
window that ends at the catch on all days.
Prints success rates with Wilson 95 % intervals, Newcombe differences, Fisher exact p, sensitivity
variants and the per-day split; writes analysis/out/test_c_events.json for event_metrics.py.
Run from the repo root:  python analysis/test_c_counts.py [log.csv]"""
import csv,re,math,collections,sys,os
rows=list(csv.DictReader(open(sys.argv[1] if len(sys.argv)>1 else 'log.csv')))
def wilson(k,n,z=1.96):
    if n==0: return (float('nan'),)*2
    p=k/n; d=1+z*z/n; c=(p+z*z/(2*n))/d; h=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return max(0,c-h),min(1,c+h)
def classify(seg):
    s=seg.lower()
    k=s.find('catch')
    if k>=0:
        j=s.find(';',k); s=s[k:j if j>0 else None]
    if 'not recoverable' in s or 'not classifiable' in s or 'catch before' in s or 'not counted' in s or 'cart moving' in s or 'cart possibly moving' in s or 'cart reading' in s:
        rec=False
    elif 'recoverable' in s or ('at rest' in s and 'xi' in s):
        rec=True
    else: rec=None
    xi=re.search(r'xi\s*(?:approx\s*)?([+-]?\d+\.\d+)',s); xi=float(xi.group(1)) if xi else None
    if rec is None and '(recoverable' in seg.lower() and 'not recoverable' not in seg.lower(): rec=True
    if rec is None and xi is not None and abs(xi)<1.9: rec='assumed'   # cart state not stated in the log; counted as recoverable (30 Nov practice), flagged
    return rec,xi
    xi=re.search(r'xi\s*(?:approx\s*)?([+-]?\d+\.\d+)',s); xi=float(xi.group(1)) if xi else None
    return rec,xi
events=[]
for r in rows:
    t,res,n=r['test'],r['result'],r['notes']
    base=dict(date=r['date'],ctrl=r['buildID'],tag=r['tag'],test=t,run=r['run'])
    if t=='C':
        if res in('no_catch','held_unclassified'):
            events.append({**base,'ev':'-','rec':False,'out':res,'src':'C'});continue
        if r['date']=='2026-11-24' and 'trigger Balance' in n:
            events.append({**base,'ev':'-','rec':None,'out':res,'src':'C24trig'});continue
        if ';' in res and ':' in res:   # campaign-2 style
            toks=[x.split(':',1) for x in res.split(';')]
            segs=dict(re.findall(r'\b([A-C]): (.*?)(?=\b[A-C]: |$)',n))
            for lab,tok in toks:
                rec=False if tok.startswith('not_recoverable') else True
                out='held' if 'held' in tok else 'dropped' if 'dropped' in tok else tok
                events.append({**base,'ev':lab,'rec':rec,'out':out,'src':'C','note':segs.get(lab,'')[:90]})
            continue
        if res.startswith('not_recoverable'):
            events.append({**base,'ev':'-','rec':False,'out':res,'src':'C'});continue
        toks=res.split('+')
        if len(toks)>1:
            segs=re.findall(r'\b([A-C]): (.*?)(?=\b[A-C]: |$)',n)
            # extra leading "Balance on at t=0 ... dropped" segment before A (e.g. M3 C33)
            if len(segs)!=len(toks):
                print('MISMATCH',r['buildID'],r['run'],res,len(segs),file=sys.stderr)
            for (lab,seg),tok in zip(segs,toks):
                rec,xi=classify(seg)
                if 'not observed' in seg.lower() or tok=='unknown': tok='unknown'
                events.append({**base,'ev':lab,'rec':rec,'out':tok,'src':'C','note':seg[:90]})
            continue
        # single event; for rows with a pre-window part, use the last 'catch' segment
        seg=n
        m=list(re.finditer(r'catch \d',n))
        if 'catch before the window' in n and m: seg=n[m[-1].start():]
        rec,xi=classify(seg)
        out=res
        if 'not observed' in seg.lower(): out='unknown'
        events.append({**base,'ev':'-','rec':rec,'out':out,'src':'C','note':seg[:90]})
    elif t=='D':
        m=re.search(r'->\s*(?:counted in )?test C\s*(held|dropped|unknown)?',n)
        if m or 're-catch' in n or 'later catch' in n:
            # re-catch segment
            k=n.find('re-catch') if 're-catch' in n else n.find('later catch') if 'later catch' in n else 0
            seg=n[k:]
            rec,xi=classify(seg)
            out=(m.group(1) if m and m.group(1) else ('held' if 'held' in seg else 'dropped' if 'dropped' in seg else 'unknown'))
            if r['run']=='2' and r['date']=='2026-11-30':   # M3 D r2 catch file: A recoverable dropped, B not recoverable
                events.append({**base,'ev':'A','rec':True,'out':'dropped','src':'D-recatch','note':n[:90]})
                continue
            events.append({**base,'ev':'rc','rec':rec,'out':out,'src':'D-recatch','note':seg[:90]})
# ---------- score every catch from its CSV file (written rule) ----------
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); from lnload import load
OMEGA,XI_MAX,V_MAX=6.68,1.9,0.2          # 1/s, rad/s, m/s
def catches(e):
    """All catches in the file that have a sample before them: v, xi around, xi before, one-sided flags."""
    d=load(f"data/{e['date']}/{e['ctrl']}_{dict(C='C_catch',D='D_push')[e['test']]}_r{e['run']}.csv",['Time','Balance','Phi','Pos'])
    b=d['Balance']>50; phi=[math.radians(v) for v in d['Phi']]; x=[v/1000 for v in d['Pos']]; n=len(phi); T=0.025; out=[]
    for i in range(1,n):
        if b[i] and not b[i-1]:
            hi,lo=min(i+1,n-1),max(i-2,0)
            out.append(dict(t=round(float(d['Time'][i]),3), v=(x[i]-x[i-1])/T,
                xi=(phi[hi]-phi[i-1])/((hi-i+1)*T)+OMEGA*phi[i], xi_before=(phi[i]-phi[lo])/((i-lo)*T)+OMEGA*phi[i],
                one_sided=i==n-1, one_sided_before=i==1))
    return out
byfile=collections.defaultdict(list)
for e in events:
    e['rec_log']=e['rec']
    if e['src']!='C24trig' and e['out'] not in ('no_catch','held_unclassified'): byfile[(e['date'],e['ctrl'],e['test'],e['run'])].append(e)
for evs in byfile.values():
    c=catches(evs[0])
    if evs[0]['src']=='D-recatch': c=[c[0]] if evs[0]['ev']=='A' else [c[-1]]   # the re-catch named in the log
    c=[None]*(len(evs)-len(c))+c[-len(evs):]          # events before the window have no pre-catch sample
    for e,k in zip(evs,c):
        if k is None: e['rec']=e['rec_before']=False; continue
        e.update(k); rest=abs(k['v'])<V_MAX-1e-9
        e['rec']=rest and abs(k['xi'])<XI_MAX; e['rec_before']=rest and abs(k['xi_before'])<XI_MAX
print('\nCLASS DIFFERS FROM THE LOG NOTE (written rule applied to the CSV):')
for e in events:
    if 'xi' in e and bool(e['rec'])!=(e['rec_log'] in (True,'assumed')):
        print(f"  {e['date']} {e['ctrl']} {e['test']} r{e['run']} {e['ev']}  t {e['t']:.3f} s  xi {e['xi']:+.2f} (before: {e['xi_before']:+.2f})  v {e['v']:+.2f}  recoverable {e['rec_log']} -> {e['rec']}  {e['out']}")
print('ONE-SIDED xi (catch on the last sample):',[f"{e['tag']} {e['ctrl']} {e['test']} r{e['run']} {e['ev']} {e['out']} xi {e['xi']:+.2f}" for e in events if e.get('one_sided')])
print('ONE-SIDED in the before-window:',[f"{e['ctrl']} {e['test']} r{e['run']} {e['ev']}" for e in events if e.get('one_sided_before')])
tab=collections.defaultdict(lambda:collections.Counter())
for e in events:
    if e['rec'] in (True,'assumed'):
        o=e['out']
        k='held' if o.startswith('held') else 'dropped' if o.startswith('dropped') else 'unknown'
        tab[(e['tag'],e['ctrl'])][k]+=1
        tab[(e['tag'],e['ctrl'],e['date'])][k]+=1
print('\nTEST C recoverable (held/dropped/unknown):')
for k in sorted(tab,key=str):
    c=tab[k]; n=c['held']+c['dropped']; lo,hi=wilson(c['held'],n)
    print(k, dict(c), f"{c['held']}/{n} = {c['held']/n if n else 0:.2f} [{lo:.2f},{hi:.2f}]")
import json; os.makedirs('analysis/out',exist_ok=True); json.dump(events,open('analysis/out/test_c_events.json','w'),indent=0,default=str)

# ---------- final tables ----------
import re as _re
def obs(e): return bool(_re.search(r'observed|hold observed|in file, held|in file, dropped',e.get('note','') or ''))
def tally(evs):
    h=sum(1 for e in evs if e['out'].startswith('held')); d=sum(1 for e in evs if e['out'].startswith('dropped')); return h,d
REC=dict(aslogged='rec_log',before='rec_before')
def sel(ctrl,tag,mode='main'):
    out=[]
    for e in events:
        if e['ctrl']!=ctrl or e['tag']!=tag or e.get(REC.get(mode,'rec')) not in (True,'assumed'): continue
        if e['date']=='2026-11-24' and mode!='with24': continue
        if mode=='Conly' and e['src']!='C': continue
        if mode=='noobs' and obs(e): continue
        if mode=='xi155':
            if abs(e['xi'])>=1.55: continue
        out.append(e)
    return out
from scipy.stats import fisher_exact
def newcombe(h1,n1,h2,n2):
    l1,u1=wilson(h1,n1); l2,u2=wilson(h2,n2); p1,p2=h1/n1,h2/n2; d=p1-p2
    return d, d-math.sqrt((p1-l1)**2+(u2-p2)**2), d+math.sqrt((u1-p1)**2+(p2-l2)**2)
print('\n=== FINAL (main = from 25 Nov, C files + D-file re-catches) ===')
for mode in ['main','aslogged','before','Conly','noobs','xi155','with24']:
    print('--',mode)
    res={}
    for tag,ctrls in [('campaign-1',['L1','L2','M2','M3']),('campaign-2',['N1','M3'])]:
        for c in ctrls:
            h,d=tally(sel(c,tag,mode)); n=h+d; lo,hi=wilson(h,n); res[(tag,c)]=(h,n)
            print(f'   {tag} {c}: {h}/{n} = {h/n:.2f} [{lo:.2f}, {hi:.2f}]')
    for a,b in [(('campaign-1','M3'),('campaign-1','L2')),(('campaign-1','M2'),('campaign-1','L2')),(('campaign-1','M3'),('campaign-1','M2')),(('campaign-2','N1'),('campaign-2','M3'))]:
        (h1,n1),(h2,n2)=res[a],res[b]
        dd,lo,hi=newcombe(h1,n1,h2,n2); p=fisher_exact([[h1,n1-h1],[h2,n2-h2]])[1]
        print(f'   {a[1]}({a[0][-1]}) - {b[1]}: diff {dd:+.2f} [{lo:+.2f}, {hi:+.2f}], Fisher p = {p:.3f}')
print('\n=== M3 before and after the choice of 2 Dec (main) ===')
def part(c,lo,hi): return tally([e for e in sel(c,'campaign-1') if lo<=e['date']<=hi])
for name,lo,hi in [('25 Nov - 2 Dec','2026-11-25','2026-12-02'),('7 Dec','2026-12-07','2026-12-07')]:
    for a,b in (('M3','L2'),('M3','M2')):
        (h1,d1),(h2,d2)=part(a,lo,hi),part(b,lo,hi)
        if h2+d2==0: continue
        dd,l,u=newcombe(h1,h1+d1,h2,h2+d2); p=fisher_exact([[h1,d1],[h2,d2]])[1]
        print(f'   {name}: {a} {h1}/{h1+d1} - {b} {h2}/{h2+d2}: {dd:+.2f} [{l:+.2f}, {u:+.2f}], Fisher p = {p:.3f}')
print('unknown outcome, not counted:',{f'{t} {c}':sum(e['out'].startswith('unknown') for e in sel(c,t)) for t,cs in [('campaign-1',['L1','L2','M2','M3']),('campaign-2',['N1','M3'])] for c in cs})
print('scored from the rig observation:',{f'{t} {c}':sum(obs(e) for e in sel(c,t) if e['out'][:4] in('held','drop')) for t,cs in [('campaign-1',['L1','L2','M2','M3']),('campaign-2',['N1','M3'])] for c in cs})
print('\n=== per day (main) ===')
for tag,ctrls in [('campaign-1',['L1','L2','M2','M3']),('campaign-2',['N1','M3'])]:
    for c in ctrls:
        ev=sel(c,tag,'main'); days=sorted({e['date'] for e in ev})
        print(tag,c,' '.join(f"{d[5:]}:{tally([e for e in ev if e['date']==d])[0]}/{sum(tally([e for e in ev if e['date']==d]))}" for d in days),
              '| D-recatch', tally([e for e in ev if e['src']!='C']))
