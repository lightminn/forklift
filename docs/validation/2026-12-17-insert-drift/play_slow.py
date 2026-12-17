"""Receiving the SLAM slowly (a low-pass on the applied correction), alone and with the gyro for the heading, beside following it."""
from pathlib import Path
from play_var import *
VAR={"follow, .6 in the insert":("follow",.28,.6,0)}
for t in (1.,3.,5.): VAR["slowly in the insert only, %g s"%t]=("filt_ins",.28,.6,t)
for t in (3.,5.): VAR["slowly from the approach, %g s"%t]=("follow",.28,.6,t)
for t in (3.,5.): VAR["gyro heading, slowly, %g s"%t]=("gyro",.28,.6,t)
SP=[SP[0],SP[2],SP[3],("leaning 10 mm .25 deg 5 s",("ou",.01,.25,5.),0,None),SP[4],SP[7]]
if __name__=="__main__":
    with Pool(8) as P:
        for nm,sp,by,j in SP:
            print("== "+nm,flush=True)
            for vn,v in VAR.items():
                R=P.map(run,[(s,1000*i+q,sp,by,v,j) for q,s in enumerate(S) for i in range(2)],chunksize=7); t=np.array([r[0] for r in R])
                print("  %-36s %3.0f /%4.0f /%4.0f  (%3d)"%(vn,np.median(t),np.percentile(t,90),t.max(),(t>45).sum()),flush=True)
