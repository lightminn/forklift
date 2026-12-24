"""Usage, from the repository root: python stand.py <teleop.jsonl>. How far the wheel counts move while no drive duty is on."""
import json,sys,math
import numpy as np
from pathlib import Path
from forklift_core.plant.real_vehicle import *
cfg=load_real_vehicle(Path('config/real/vehicle.yaml'))
S=[]
for l in open(sys.argv[1],'rb'):
    if b'"mcu_time_us"' in l:
        r=json.loads(l); S.append((r['mcu_time_us']/1e6,r['boot_id'],r['wheel_count_left'],r['wheel_count_right'],r['steering_rad'],max(map(abs,r['duty_e4'][:2])),max(map(abs,r['duty_e4'][2:])),r['mode']=='ARMED'))
A=np.array(S,float); k=2*math.pi/np.array(cfg.counts_per_wheel_rev)*np.array(cfg.wheel_radius_m); d=(A[:,2:4]*k).mean(1); each=A[:,2:4]*k
cd=np.concatenate([[0],np.cumsum(A[:,5]>0)]); 
for L in (.3,1,5):
    n=int(L*100); i=np.arange(100,len(A)-n); quiet=(cd[i+n]-cd[i-100]==0)&(A[i,1]==A[i+n,1])
    j=i[quiet]; m=np.abs(d[j+n]-d[j]); mv=np.abs(A[j+n,4]-A[j,4])>0.02
    print(L,'no drive duty from 1 s before: n',len(j),'max mean-wheel m %.5f'%m.max(),'steered too: n',mv.sum(),'max %.5f'%(m[mv].max() if mv.any() else 0),'one wheel max %.5f'%np.abs(each[j+n]-each[j]).max())
