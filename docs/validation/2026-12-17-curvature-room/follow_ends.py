"""The return (and transport) legs followed by the real tracker with the wheel's reach short by play: the end's miss."""
import sys,math,time,json
from pathlib import Path
import numpy as np
sys.path.insert(0,"docs/validation/2026-12-17-insert-drift")
from play_sim import KW,DT
from forklift_core.control.path_tracking import RearAxlePathTracker,TrackerConfig
from forklift_core.live import real_run as rr
from forklift_core.planning import placement_check as pc
from forklift_core.planning.pallet_mission import make_transport_planner_config
from forklift_core.plant.real_vehicle import chassis_model_path
G=rr.mission_geometry(chassis_model_path(Path("config/real/vehicle.yaml")).parent/"forklift.urdf",0.295,0.455)
sys.path.insert(0,"tests/unit/planning")
from test_placement_check import rasterize,Bounds,Rectangle
B=Bounds(-1.0,7.0,-2.5,2.5)
OCC=rasterize([Rectangle(5.8,2.0,0.4,2.0,0.0),Rectangle(2.0,-2.45,1.0,1.1,0.0)],B,0.05)
WB=math.tan(0.2326)/0.3616  # the steering map at the AUTO cap: 0.2326 rad turns 0.3616 /m
def plan(truck=(0,0,0),pallet=(3.6,0,0),drop=(4.0,-1.5,-math.pi/2),k=0.3616,home=(0,0,0)):
    return pc.check_route(pallet,drop,truck,home,geometry=G,bounds=B,occupancy=OCC,planner=make_transport_planner_config(curvature_limit_inv_m=k))[1]
def legs(p):
    d=np.asarray(p.directions); P=np.asarray(p.poses); C=np.asarray(p.curvatures_inv_m); out=[]; s=0
    for i in range(1,len(d)):
        if i==len(d)-1 or d[i+1]!=d[i]: out.append((P[s:i+1],d[s:i+1].copy(),C[s:i+1].copy())); s=i
    for q,e,c in out: e[0]=e[1]; c[0]=c[1]
    return out
def follow(p,h,c,replan=False,v0=0.1,la=0.28):
    """h: the truck's half play, c: the entry's. The motor goes to the wheel target + c, the wheel trails by h."""
    L=legs(p); x,y,th=L[0][0][0]; wheel=motor=0.0; miss=[]
    for n,(P,D,C) in enumerate(L):
        s=int(D[-1]); tr=RearAxlePathTracker(P,D,C,TrackerConfig(cruise_speed_mps=v0,lookahead_m=la,max_curvature_inv_m=0.3616,position_tolerance_m=0.008,max_cross_track_error_m=5.))
        sp=np.linalg.norm(np.diff(P[:,:2],axis=0),axis=1).sum(); gone=0; side=1
        for k in range(20000):
            t=tr.update((x,y,th),s*v0,DT)
            # the end: abeam of the last pose
            e=P[-1]; along=s*((e[0]-x)*math.cos(e[2])+(e[1]-y)*math.sin(e[2]))
            if gone>0.6*sp and along<=0.004: break
            q=max(-0.2326,min(0.2326,math.atan(WB*t.curvature_inv_m)))
            m=q+(c if q>wheel+1e-3 else -c if q<wheel-1e-3 else side*c) if c else q
            side=1 if m>=q else -1
            motor+=max(-DT,min(DT,m-motor)); wheel=max(motor-h,min(motor+h,wheel))
            ds=s*v0*DT; a=math.tan(wheel)/WB*ds; x+=ds*math.cos(th+a/2); y+=ds*math.sin(th+a/2); th+=a; gone+=abs(ds)
        e=P[-1]; miss.append((round(1e2*math.hypot(x-e[0],y-e[1]),1),round(math.degrees(math.remainder(th-e[2],2*math.pi)),1)))
    return miss
if __name__=="__main__":
    print("KW",KW)
    for k in (0.3616,0.339,0.32):
        t=time.time(); p=plan(k=k); print("plan k",k,p.status,"%.1f s"%(time.time()-t))
        if not p.success: continue
        for nm in ("transport","return_home"):
            r=getattr(p,nm); K=np.abs(r.curvatures_inv_m); d=np.linalg.norm(np.diff(np.asarray(r.poses)[:,:2],axis=0),axis=1)
            print(" ",nm,"%.2f m, at the limit %.2f m, legs"%(r.length_m,d[K[1:]>0.97*k].sum()),[(len(a),int(b[-1]),[round(float(v),2) for v in a[-1]]) for a,b,_ in legs(r)])
            for h,c in ((0,0),(.0585,.0585),(.0585,.045),(.0585,0),(0,.045)): print("    play %.4f entry %.4f"%(h,c),follow(r,h,c))
