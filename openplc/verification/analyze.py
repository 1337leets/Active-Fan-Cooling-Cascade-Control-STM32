import csv, sys, os
d = sys.argv[1]
def load(i):
    return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(os.path.join(d, f't{i}.csv')))]
def win(rows, a, b): return [r for r in rows if a <= r['t'] <= b]
def rng(rows, k): v=[r[k] for r in rows]; return min(v), max(v)
def onoff_period(rows):
    ed=[r['t'] for p,r in zip(rows,rows[1:]) if r['FAN_ON']>p['FAN_ON']]
    return (ed[-1]-ed[0])/(len(ed)-1) if len(ed)>1 else None, len(ed)
r=load(1); w=win(r,300,600)
print('T1 steady MODE3: T_BLK %.3f..%.3f  SP %.2f  N_REF %.3f..%.3f FAN_ON min %d' % (*rng(w,'T_BLK'), w[-1]['SP'], *rng(w,'N_REF'), rng(w,'FAN_ON')[0]))
r=load(2); pre=[x for x in r if x['t']==299][0]; jump=[x for x in r if x['t']==301][0]; w=win(r,300,1500)
dev=max(abs(x['T_BLK']-x['SP']) for x in w)
print('T2 MODE3 70->100: N_REF %.3f -> %.3f at +1s; peak |T-SP| %.3f; final T %.3f' % (pre['N_REF'], jump['N_REF'], dev, w[-1]['T_BLK']))
r=load(3); w0=win(r,600,900); w=win(r,900,2100)
dev=max(abs(x['T_BLK']-x['SP']) for x in w); pk=max(w,key=lambda x:abs(x['T_BLK']-x['SP']))
back=[x['t'] for x in w if x['t']>pk['t'] and abs(x['T_BLK']-x['SP'])<0.05]
print('T3 MODE2: pre-step T %.3f..%.3f; peak |T-SP| %.3f at t=%.0f (+%.0f s); back within 0.05 at +%s s; final T %.3f' % (*rng(w0,'T_BLK'), dev, pk['t'], pk['t']-900, (back[0]-900) if back else None, w[-1]['T_BLK']))
r=load(4); w=win(r,400,1200); per,n=onoff_period(w)
print('T4 MODE1: T %.3f..%.3f (SP %.2f) -> %+.2f/%+.2f; FAN_ON period %.0f s (%d cycles), FAN_DUTY %s' % (*rng(w,'T_BLK'), w[0]['SP'], rng(w,'T_BLK')[0]-w[0]['SP'], rng(w,'T_BLK')[1]-w[0]['SP'], per or 0, n, sorted(set(x['FAN_DUTY'] for x in w))))
for i in (5,6):
    r=load(i); w=win(r,3000,4500); per,n=onoff_period(w)
    print('T%d SP_OFF22 H100->60: BURST %s  T %.3f..%.3f SP %.2f -> %+.2f/%+.2f  FAN_ON cycles %d period %s  N_REF %.3f..%.3f' % (i, sorted(set(int(x['BURST']) for x in w)), *rng(w,'T_BLK'), w[0]['SP'], rng(w,'T_BLK')[0]-w[0]['SP'], rng(w,'T_BLK')[1]-w[0]['SP'], n, per and round(per,1), *rng(w,'N_REF')))
r=load(7); w=win(r,120,600)
print('T7 T_SAFE 30: ALARM %s HEATER_ON %s FAN_DUTY %s FAN_ON %s; PID_N at t=599: %.2f' % (sorted(set(x['ALARM'] for x in w)), sorted(set(x['HEATER_ON'] for x in w)), sorted(set(x['FAN_DUTY'] for x in w)), sorted(set(x['FAN_ON'] for x in w)), [x for x in r if x['t']==599][0]['PID_N']))
w=win(r,600,1500); print('   after T_SAFE 55 restored: T max %.3f, FAN_DUTY==0 for %d s, PID_N min %.2f, T at 1500 %.3f' % (rng(w,'T_BLK')[1], sum(1 for x in w if x['FAN_DUTY']<0.001), rng(w,'PID_N')[0], w[-1]['T_BLK']))
