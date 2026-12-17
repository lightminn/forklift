"""The insert followed to its end with the play compensation off there (as D4 of the compensation's plan has it: the pocket
phases are left out, from 1.0 m before the approach's end) and on. The real RealPlayModel; the rest is play_var.py's. Off, the
odometry keeps the wheel estimate of an entry and the motor gets the bare target. Insert run 0.43 m (the mock days' EPAL 6) and 0.28 m
(the bundled pallet). "side lost": on, but the contact side is unknown from the insert's start -- the bare target with no search turn, until
the motor has run one whole play one way by itself."""
import os
from types import SimpleNamespace as NS
from play_var import *
from forklift_core.plant.real_play import RealPlayModel
FULL=float(os.environ.get("FULL","0"))  # the entry's full play, rad (0.117 for the unmeasured fallback); 0: the two halves
def model(c,wheel,m):
    p=RealPlayModel(NS(half_up_rad=c,half_down_rad=c,full_play_upper_rad=FULL or 2*c,ceiling_rad=(-0.2911,0.2911),angle_range=(-0.78,0.78)))
    p.active=p.contact_known=True; p._w=min(max(wheel,m-c),m+c); p.measured(m); return p
def run(args):
    (y0,yaw0,m,wh),seed,spec,h,c,on,la,run_=args  # h: the truck's half play; c: the entry's half, 0 = none; on: used there
    rng=np.random.default_rng(seed); E=noise(rng,spec); split=1.91; end=split+run_
    x,y,th=0.91,y0,math.radians(yaw0); motor,wheel=m,min(max(wh,m-h),m+h); v=0.06; k=0; leg=0
    p=model(c,wheel,motor) if c else None
    mk=lambda q,la: RearAxlePathTracker(*q,TrackerConfig(cruise_speed_mps=v,lookahead_m=la,max_curvature_inv_m=0.3616,position_tolerance_m=0.008))
    tr=mk(path(0.9,split),.28); r=[x,y+E[0,0],th+E[0,1]]; tips=[]; qs=[]
    while k<2090:
        if k%5==0: r=[x,y+E[k//5,0],th+E[k//5,1]]
        t=tr.update(r,v,DT)
        if t.status in("arrived","failed") or r[0]>=(split if leg==0 else end)-0.004:
            if leg==0:
                leg=1
                if on==2: p.lost()
                tr=mk(path(min(r[0],split),end),la); continue
            break
        q=max(-0.2326,min(0.2326,t.curvature_inv_m/KW)); q=p.motor_target(q,motor) if p and on else q
        motor+=max(-DT,min(DT,q-motor)); wheel=max(motor-h,min(motor+h,wheel)); qs.append(motor)
        if p: p.measured(motor)
        ds=v*DT; dth=KW*wheel*ds; x+=ds*math.cos(th+dth/2); y+=ds*math.sin(th+dth/2); th+=dth
        d=KW*(p.wheel(motor) if p and p.contact_known else motor)*ds
        r=[r[0]+ds*math.cos(r[2]+d/2),r[1]+ds*math.sin(r[2]+d/2),r[2]+d]; k+=1
        if x+TIP*math.cos(th)-(end+1.113)>0: tips.append(y+TIP*math.sin(th))
    return 1e3*max(np.abs(tips)) if tips else 1e3*abs(y+TIP*math.sin(th)), float(np.abs(np.diff(qs)).sum()), on==2 and p.contact_known
CASES=[("play .0585, no entry",H,0.,0,.6),("play .0585, entry .0585 off there",H,H,0,.6),("  the same, lookahead .28",H,H,0,.28),
       ("play .0585, entry .0585 on",H,H,1,.6),("  the same, side lost",H,H,2,.6),("play .0585, entry .045 off there",H,.045,0,.6),("play .0585, entry .045 on",H,.045,1,.6),("  the same, side lost",H,.045,2,.6),
       ("no play, no entry",0.,0.,0,.6),("no play, entry .045 off there",0.,.045,0,.6),("no play, entry .045 on",0.,.045,1,.6),("  the same, side lost",0.,.045,2,.6)]
if __name__=="__main__":
    print("fork tips' largest true side in the pocket, median/p90/max mm (>45, >=24 of 108) [steering moved, rad]")
    with Pool(8) as P:
        for nm,sp,L in (("recorded x1, run .43",("rec",1.),.43),("recorded x1, run .28",("rec",1.),.279),("recorded x2, run .43",("rec",2.),.43),
                        ("leaning 10 mm .25 deg 3 s, run .43",("ou",.01,.25,3.),.43)):
            print("== "+nm,flush=True)
            for cn,h,c,on,la in CASES:
                R=P.map(run,[(s,1000*i+q,sp,h,c,on,la,L) for q,s in enumerate(S) for i in range(2)],chunksize=7); t=np.array([r[0] for r in R])
                print("  %-34s %3.0f /%4.0f /%4.0f  (%3d, %3d) [%.2f]%s"%(cn,np.median(t),np.percentile(t,90),t.max(),(t>45).sum(),(t>=24).sum(),np.median([r[1] for r in R]),
                    " found again in %d, largest of those %.0f"%(sum(r[2] for r in R),max([r[0] for r in R if r[2]],default=0)) if on==2 else ""),flush=True)
