"""Usage, from the repository root: python cut.py <teleop.jsonl>. Truck records: what a silence of the STATEs costs when the wheel counts are carried over it. (1) how far it rolls on after the
drive duty goes to zero, (2) the pose carried over a cut of L from a stop / anywhere, against the one integrated on every STATE."""
import json,sys,math,collections
import numpy as np
from pathlib import Path
from forklift_core.plant.real_vehicle import *
cfg=load_real_vehicle(Path('config/real/vehicle.yaml'))
S=[]
for f in sys.argv[1:]:
    for l in open(f,'rb'):
        if b'"mcu_time_us"' not in l: continue
        r=json.loads(l); S.append((r['mcu_time_us'],r['boot_id'],r['wheel_count_left'],r['wheel_count_right'],r['steering_rad'],r['mode'],r['duty_e4'],r['arm_gen'],len(r['fault_flags'])))
print(len(S),collections.Counter(s[5] for s in S))
cnt=np.array([[s[2],s[3]] for s in S],float); t=np.array([s[0] for s in S])/1e6; boot=np.array([s[1] for s in S]); st=np.array([s[4] for s in S],float)
k=2*math.pi/np.array(cfg.counts_per_wheel_rev)*np.array(cfg.wheel_radius_m)
dist=(cnt*k).mean(1)
duty=np.array([max(abs(s[6][0]),abs(s[6][1])) for s in S])
# (1) duty to zero while moving
v=np.zeros(len(S)); v[10:]=(dist[10:]-dist[:-10])/np.maximum(t[10:]-t[:-10],1e-3)
roll=[]
for i in np.flatnonzero((duty[1:]==0)&(duty[:-1]>0))+1:
    if abs(v[i])<0.02 or i+200>len(S) or boot[i+200]!=boot[i] or duty[i:i+200].any(): continue
    roll.append((np.abs((cnt[i+200]-cnt[i])*k).max(),abs(v[i]),np.degrees(abs(st[i+200]-st[i])),S[i][5]))
roll.sort(reverse=True); r=np.array([x[0] for x in roll]); print('duty to 0 while moving, n',len(r),'roll in 2 s: p50 %.4f p99 %.4f max %.4f m'%(np.median(r),np.quantile(r,.99),r.max())); print(roll[:5]); print('roll / speed, the longest: %.4f s'%max(x[0]/x[1] for x in roll))
# speed at 88 ms more of the same command + roll
def pose(ix):
    o=RealOdometry(cfg,max_gap_s=100.); 
    for i in ix: o.update(S[i][0],S[i][1],S[i][2],S[i][3],S[i][4])
    return o.pose
def stops(L):
    n=int(L*100)
    return [i for i in np.flatnonzero((duty[1:]==0)&(duty[:-1]>0))+1 if abs(v[i])>=0.02 and i-9>0 and i+n<len(S) and boot[i-9]==boot[min(i+n,len(S)-1)]]
for L in (0.3,1.,5.):
    n=int(L*100)
    for name,starts in (('from 90 ms before a stop',[i-9 for i in stops(L)]),('anywhere moving',[i for i in range(20,len(S)-n,25) if abs(v[i])>0.03 and boot[i]==boot[i+n]])):
        e=[]
        for i in starts:
            a=pose(range(i,i+n+1)); b=pose((i,i+n)); e.append((math.hypot(a[0]-b[0],a[1]-b[1]),abs(math.degrees(a[2]-b[2])),abs(dist[i+n]-dist[i])))
        e=np.array(e); q=lambda c:'p50 %.4f p99 %.4f max %.4f'%(np.median(e[:,c]),np.quantile(e[:,c],.99),e[:,c].max())
        near=e[e[:,2]<=0.065]; print(L,name,'moved up to 6.5 cm:',len(near),'error max %.4f m %.2f deg'%tuple(near[:,:2].max(0)) if len(near) else '')
        print(L,name,len(e),'| moved m',q(2),'| error m',q(0),'| deg',q(1))
