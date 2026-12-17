"""The docking straight and the insert with the real RearAxlePathTracker on a plant with steering play: which pose the tracker steers by
while the SLAM correction is held. Plant fitted to run 29597 (curvature 1.523/m per rad of wheel)."""
import math, numpy as np
from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
KW=1.523; TIP=1.29; H=0.0585; DT=0.02
w=lambda a: math.atan2(math.sin(a),math.cos(a))
def path(x0,x1):
    n=int(round((x1-x0)/0.02))+1; xs=np.linspace(x0,x1,n); P=np.c_[xs,np.zeros(n),np.zeros(n)]
    return P,np.ones(n),np.zeros(n)
def run(mode,hold_x=0.95,end=2.325,split=1.895,comp_h=0.0,gbias=0.0,gscale=1.0,slam_yaw=0.0,slam_y=0.0,wheel0=-0.0541,motor0=-0.08,yaw0=1.24,y0=-0.001,h=H,seed=None):
    x,y,th=0.91,y0,math.radians(yaw0); wheel,motor=wheel0,motor0
    r=None; est=0.0; tr=None; out={}; v=0.06; worst=0; t=0
    cfg=TrackerConfig(cruise_speed_mps=0.06,lookahead_m=0.28,max_curvature_inv_m=0.3616,position_tolerance_m=0.008)
    tr=RearAxlePathTracker(*path(0.9,split),cfg); leg=0
    ew=motor0  # the play model's own wheel estimate (comp): contact side as the true one
    if mode=="comp": ew=motor0+comp_h if wheel0>motor0 else motor0-comp_h
    while True:
        held = x>=hold_x
        if r is None or not held: r=[x+0.0,y+slam_y,th+math.radians(slam_yaw)]
        c=tr.update(r,v,DT)
        if c.status in("arrived","failed") or r[0]>=(split if leg==0 else end)-0.004:
            if leg==0: leg=1; out["yaw_at_insert"]=math.degrees(th); out["tip_at_insert"]=1e3*(y+TIP*math.sin(th)); tr=RearAxlePathTracker(*path(min(r[0],split),end),cfg); continue
            break
        q=max(-0.2326,min(0.2326,c.curvature_inv_m/KW))
        motor+=max(-1.0*DT,min(1.0*DT,q-motor))
        wheel=max(motor-h,min(motor+h,wheel)); ew=max(motor-comp_h,min(motor+comp_h,ew))
        ds=v*DT; dth=KW*wheel*ds
        x+=ds*math.cos(th+dth/2); y+=ds*math.sin(th+dth/2); th+=dth
        if mode=="motor": d=KW*motor*ds
        elif mode=="comp": d=KW*ew*ds
        elif mode=="gyro": d=dth*gscale+math.radians(gbias)*DT
        r=[r[0]+ds*math.cos(r[2]+d/2),r[1]+ds*math.sin(r[2]+d/2),r[2]+d]; t+=DT
        if t>120: break
    out.update(yaw=math.degrees(th),rear=1e3*y,tip=1e3*(y+TIP*math.sin(th)),s=t,x=x); return out
f=lambda o: "insert start: yaw %+.2f tips %+4.0f mm | end: yaw %+.2f deg rear %+4.0f tips %+5.0f mm"%(o["yaw_at_insert"],o["tip_at_insert"],o["yaw"],o["rear"],o["tip"])
if __name__=="__main__":
    print("recorded 29597                          insert start: yaw -3.38            | end: yaw -5.33 deg rear  -53 tips  -173 mm")
    EP=dict(end=2.325,split=1.895); BU=dict(end=2.012+0.177-0.0,split=1.91)
    for nm,g in (("EPAL6",EP),("bundled",BU)):
        print("==",nm,"insert run %.2f m"%(g["end"]-g["split"]))
        for name,kw in (("motor angle, hold early (today)",dict(mode="motor")),
            ("motor angle, hold at 0.5 m+brake",dict(mode="motor",hold_x=g["split"]-0.5)),
            ("motor angle, hold at the insert",dict(mode="motor",hold_x=g["split"])),
            ("comp exact 0.0585",dict(mode="comp",comp_h=H)),("comp 0.045",dict(mode="comp",comp_h=0.045)),
            ("comp 0.045, hold at the insert",dict(mode="comp",comp_h=0.045,hold_x=g["split"])),
            ("gyro, perfect",dict(mode="gyro")),
            ("gyro, 0.2 deg drift over the hold",dict(mode="gyro",gbias=-0.2/23)),
            ("gyro, 0.5 deg drift",dict(mode="gyro",gbias=-0.5/23)),
            ("gyro, 0.2 drift + SLAM yaw 0.22 off at hold",dict(mode="gyro",gbias=-0.2/23,slam_yaw=0.22)),
            ("gyro, 0.2 drift + SLAM yaw 0.92 off at hold",dict(mode="gyro",gbias=-0.2/23,slam_yaw=0.92)),
            ("gyro+hold at insert, 0.1 drift, SLAM 0.22",dict(mode="gyro",gbias=-0.1/7,slam_yaw=0.22,hold_x=g["split"]))):
            print("%-46s"%name,f(run(**g,**kw)))
