"""The insert followed to its end with the play compensation off there (as D4 of the compensation's plan has it: the pocket
phases are left out, from 1.2 m before the approach's end) and on. The real RealPlayModel; the rest is play_var.py's."""
from types import SimpleNamespace as NS
from play_var import *
from forklift_core.plant.real_play import RealPlayModel
def model(c,wheel,m):
    p=RealPlayModel(NS(half_up_rad=c,half_down_rad=c,full_play_upper_rad=2*c,ceiling_rad=(-0.2911,0.2911),angle_range=(-0.78,0.78)))
    p.active=p.contact_known=True; p._w=min(max(wheel,m-c),m+c); p.measured(m); return p
def run(args):
    (y0,yaw0,m,wh),seed,spec,h,c=args  # h: the truck's half play; c: the half compensated, 0 = off
    rng=np.random.default_rng(seed); E=noise(rng,spec); split,end=1.91,2.189
    x,y,th=0.91,y0,math.radians(yaw0); motor,wheel=m,min(max(wh,m-h),m+h); v=0.06; k=0; leg=0
    p=model(c,wheel,motor) if c else None
    mk=lambda q,la: RearAxlePathTracker(*q,TrackerConfig(cruise_speed_mps=v,lookahead_m=la,max_curvature_inv_m=0.3616,position_tolerance_m=0.008))
    tr=mk(path(0.9,split),.28); r=[x,y+E[0,0],th+E[0,1]]; tips=[]; qs=[]
    while k<2090:
        if k%5==0: r=[x,y+E[k//5,0],th+E[k//5,1]]
        t=tr.update(r,v,DT)
        if t.status in("arrived","failed") or r[0]>=(split if leg==0 else end)-0.004:
            if leg==0: leg=1; tr=mk(path(min(r[0],split),end),.6); continue
            break
        q=max(-0.2326,min(0.2326,t.curvature_inv_m/KW)); q=p.motor_target(q,motor) if p else q
        motor+=max(-DT,min(DT,q-motor)); wheel=max(motor-h,min(motor+h,wheel)); qs.append(motor)
        if p: p.measured(motor)
        ds=v*DT; dth=KW*wheel*ds; x+=ds*math.cos(th+dth/2); y+=ds*math.sin(th+dth/2); th+=dth
        d=KW*(p.wheel(motor) if p else motor)*ds
        r=[r[0]+ds*math.cos(r[2]+d/2),r[1]+ds*math.sin(r[2]+d/2),r[2]+d]; k+=1
        if x+TIP*math.cos(th)-3.302>0: tips.append(y+TIP*math.sin(th))
    return 1e3*max(np.abs(tips)) if tips else 1e3*abs(y+TIP*math.sin(th)), float(np.abs(np.diff(qs)).sum())
CASES=[("play .0585, off there (today)",H,0.),("play .0585, on .0585",H,H),("play .0585, on .045",H,.045),
       ("no play, off there",0.,0.),("no play, on .045",0.,.045),("no play, on .0585",0.,H),("play .03, on .045",.03,.045)]
if __name__=="__main__":
    print("fork tips' largest true side in the pocket, median/p90/max mm (>45, >=24 of 108) [steering moved, rad]")
    with Pool(8) as P:
        for nm,sp in (("recorded x1",("rec",1.)),("recorded x2",("rec",2.)),("recorded x3",("rec",3.)),("leaning 10 mm .25 deg 3 s",("ou",.01,.25,3.))):
            print("== "+nm,flush=True)
            for cn,h,c in CASES:
                R=P.map(run,[(s,1000*i+q,sp,h,c) for q,s in enumerate(S) for i in range(2)],chunksize=7); t=np.array([r[0] for r in R])
                print("  %-32s %3.0f /%4.0f /%4.0f  (%3d, %3d) [%.2f]"%(cn,np.median(t),np.percentile(t,90),t.max(),(t>45).sum(),(t>=24).sum(),np.median([r[1] for r in R])),flush=True)
