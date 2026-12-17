"""Missions the planner finds on the mock day's surveyed map with two pallets, by the AUTO steering angle it keeps free.

The second mission of a pair has the first pallet standing on its drop. MAP: the bundle's folder (grid.npz, manifest.json); SIZE: depth,width.
RUNG=1: the free angle as the planner's first try only (PlannerConfig.margin_ratio), the full limit after it; "src" says what each leg kept."""
import json,math,os,sys,time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
from forklift_core.live import real_run as rr
from forklift_core.localization.slam_map import load_bundle
from forklift_core.planning import placement_check as pc
from forklift_core.planning.pallet_mission import make_transport_planner_config,margin_record
from forklift_core.plant.real_vehicle import chassis_model_path,load_real_vehicle
sys.path.insert(0,"tests/unit/planning")
from test_placement_check import rasterize,Bounds,Rectangle
RUNG=os.environ.get("RUNG")=="1"; ROOMS=tuple(float(v) for v in os.environ.get("ROOMS","0,.015,.02").split(","))
DEPTH,WIDTH=(float(v) for v in os.environ.get("SIZE","0.295,0.455").split(","))
V=load_real_vehicle("config/real/vehicle.yaml"); G=rr.mission_geometry(chassis_model_path(Path("config/real/vehicle.yaml")).parent/"forklift.urdf",DEPTH,WIDTH)
B=Bounds(-1.0,7.0,-2.5,2.5); M=rr.map_occupancy(load_bundle(os.environ["MAP"]).grid); TOP=V.steering.angle(0.3616)
def occ(rects):
    r=rasterize(rects,B,0.05) if rects else None; c=np.array(M.occupied)
    if r is not None:
        for ix,iy in np.argwhere(r.occupied):
            x,y=r.origin_x_m+(ix+.5)*r.resolution_m,r.origin_y_m+(iy+.5)*r.resolution_m; i,j=int((x-M.origin_x_m)/M.resolution_m),int((y-M.origin_y_m)/M.resolution_m)
            if 0<=i<c.shape[0] and 0<=j<c.shape[1]: c[i,j]=True
    return type(M)(M.origin_x_m,M.origin_y_m,M.resolution_m,c)
rng=np.random.default_rng(2); W=[((3.6,0.,0.),(4.0,-1.5,-math.pi/2),(5.0,-1.5,-math.pi/2))]
while len(W)<40:
    u=rng.uniform; W.append(((3.6+u(-.4,.6),u(-.3,.3),u(-.1,.1)),(4.0+u(-.4,.3),-1.5+u(-.1,.1),-math.pi/2+u(-.1,.1)),(5.0+u(-.2,.4),-1.5+u(-.1,.1),-math.pi/2+u(-.1,.1))))
def one(a):
    i,n,room=a; p,d1,d2=W[i]; t=time.time()
    o=M if n==1 else occ([Rectangle(d1[0],d1[1],DEPTH,WIDTH,d1[2])])
    k=float(V.steering.curvature(TOP-room)) if room else 0.3616
    ans,pl=pc.check_route(p,d1 if n==1 else d2,(0,0,0),(0,0,0),geometry=G,bounds=B,occupancy=o,planner=make_transport_planner_config(curvature_limit_inv_m=0.3616,margin_ratio=k/0.3616) if RUNG and room else make_transport_planner_config(curvature_limit_inv_m=k))
    legs={x:margin_record(getattr(pl,x)) for x in("approach","transport","return_home") if getattr(pl,x,None) is not None} if RUNG else {}
    return {"i":i,"n":n,"room":room,"k":k,"ok":bool(pl.success),"why":pl.status,"s":round(time.time()-t,1),"src":{x:[v.get("path_source"),round((v.get("margin_attempt") or {}).get("wall_s",0),2)] for x,v in legs.items()},"m":[float(getattr(pl,x).length_m) for x in("approach","transport","return_home")] if pl.success else None}
if __name__=="__main__":
    J=[(i,n,r) for i in range(len(W)) for n in(1,2) for r in ROOMS]
    if len(sys.argv)>1: J=J[:int(sys.argv[1])]
    with Pool(int(os.environ.get("SLURM_CPUS_PER_TASK","3"))) as P, open(os.environ.get("OUT","count_map.jsonl"),"w") as f:
        for r in P.imap_unordered(one,J): print(json.dumps(r),file=f,flush=True); len(J)<9 and print(r,flush=True)
