"""Ways to steer the bundled pallet's straight and insert, under the mock days' recorded SLAM error series (scaled) and worse ones."""
from pathlib import Path
import sys,math,json,os
import numpy as np
from multiprocessing import Pool
from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
from play_sim import path,KW,TIP,H,DT
w=lambda a: math.atan2(math.sin(a),math.cos(a))
SER=[np.array(s) for s in json.load(open(Path(__file__).with_name("err_series.json"))) if len(s)>=420]
GYRO=lambda dth: dth  # what the gyro says of the truck's turn (gyro_drift.py gives it an error)
def noise(rng,spec,n=420):
    kind=spec[0]
    if kind=="rec":
        s=SER[rng.integers(len(SER))]; i=rng.integers(len(s)-n+1); e=s[i:i+n]*spec[1]*rng.choice([-1,1]); return e.copy()
    sy,sa,tau=spec[1:]; a=math.exp(-.1/tau); e=np.zeros((n,2)); e[0]=rng.normal(0,[sy,math.radians(sa)])
    for k in range(1,n): e[k]=a*e[k-1]+math.sqrt(1-a*a)*rng.normal(0,[sy,math.radians(sa)])
    return e
def run(args):
    (y0,yaw0,m,wh),seed,spec,by,var,jump=args
    rng=np.random.default_rng(seed); E=noise(rng,spec); split,end=1.91,2.189
    mode,la_app,la_ins,tf=var
    x,y,th=0.91,y0,math.radians(yaw0); motor,wheel=m,wh; v=0.06; k=0; leg=0
    mk=lambda p,la: RearAxlePathTracker(*p,TrackerConfig(cruise_speed_mps=v,lookahead_m=la,max_curvature_inv_m=0.3616,position_tolerance_m=0.008))
    tr=mk(path(0.9,split),la_app); r=[x,y+by+E[0,0],th+E[0,1]]; qs=[]; tips=[]; seen=0
    while k<2090:
        if k%5==0 and (leg==0 or mode!="hold"):
            j=jump if jump and x>split+0.12 else (0,0)
            m_=[x,y+by+E[k//5,0]+j[0],th+E[k//5,1]+math.radians(j[1])]
            g=1.0 if tf==0 or (leg==0 and mode=="filt_ins") else 0.1/tf
            r=[x,r[1]+g*(m_[1]-r[1]),r[2]+g*w(m_[2]-r[2])]
        c=tr.update(r,v,DT)
        if c.status in("arrived","failed") or r[0]>=(split if leg==0 else end)-0.004:
            if leg==0: leg=1; tr=mk(path(min(r[0],split),end),la_ins); continue
            break
        q=max(-0.2326,min(0.2326,c.curvature_inv_m/KW)); motor+=max(-DT,min(DT,q-motor)); wheel=max(motor-H,min(motor+H,wheel))
        if leg==1: qs.append(motor)
        ds=v*DT; dth=KW*wheel*ds; x+=ds*math.cos(th+dth/2); y+=ds*math.sin(th+dth/2); th+=dth
        d=GYRO(dth) if mode.startswith("gyro") else KW*motor*ds
        r=[r[0]+ds*math.cos(r[2]+d/2),r[1]+ds*math.sin(r[2]+d/2),r[2]+d]; k+=1
        if x+TIP*math.cos(th)-3.302>0: tips.append(y+TIP*math.sin(th))
    dq=np.diff(qs) if len(qs)>2 else np.zeros(1); s=np.sign(dq[np.abs(dq)>1e-4]); 
    return 1e3*max(np.abs(tips)) if tips else 1e3*abs(y+TIP*math.sin(th)), float(np.ptp(qs)) if qs else 0., int((np.diff(s)!=0).sum()) if len(s)>1 else 0
S=[(a,b,m,m+d) for a in(-.01,.01) for b in(-1.2,0,1.2) for m in(-.06,0,.06) for d in(-H,0,H)]
VAR={"A hold at insert, la .28":("hold",.28,.28,0),"B follow, la .28":("follow",.28,.28,0),"C follow, la .6 both":("follow",.6,.6,0),
     "D follow, la .6 insert only":("follow",.28,.6,0),"E follow, la .28, smoothed 1 s":("follow",.28,.28,1.0),"F follow, la .6, smoothed 1 s":("follow",.6,.6,1.0),
     "G gyro heading + SLAM smoothed 4 s":("gyro",.28,.28,4.0)}
SP=[("recorded x1",("rec",1.),0,None),("recorded x2",("rec",2.),0,None),("recorded x3",("rec",3.),0,None),
    ("leaning 10 mm .25 deg 3 s",("ou",.01,.25,3.),0,None),("leaning 20 mm .25 deg 3 s",("ou",.02,.25,3.),0,None),("leaning 10 mm .5 deg 3 s",("ou",.01,.5,3.),0,None),
    ("rec x1 + side 10",("rec",1.),.01,None),("rec x1 + side 20",("rec",1.),.02,None),("rec x1 + side 30",("rec",1.),.03,None),
    ("rec x1 + jump 20 mm",("rec",1.),0,(.02,0)),("rec x1 + jump 30 mm",("rec",1.),0,(.03,0)),("rec x1 + jump 1.5 deg",("rec",1.),0,(0,1.5))]
if __name__=="__main__":
    print("fork tips' largest true side while in the pocket, median/p90/max mm (>45 of 108) [steering range rad, direction changes]")
    with Pool(8) as P:
        for nm,sp,by,j in SP:
            print("== "+nm,flush=True)
            for vn,v in VAR.items():
                R=P.map(run,[(s,1000*i+q,sp,by,v,j) for q,s in enumerate(S) for i in range(2)],chunksize=7); t=np.array([r[0] for r in R])
                print("  %-36s %3.0f /%4.0f /%4.0f  (%3d) [%.2f, %d]"%(vn,np.median(t),np.percentile(t,90),t.max(),(t>45).sum(),np.median([r[1] for r in R]),np.median([r[2] for r in R])),flush=True)
