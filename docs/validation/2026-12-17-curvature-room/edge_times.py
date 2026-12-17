"""Plan time near the zone's edge (2026-12-17): plan_time_bench.py's plan() over drops and pallets towards the edge of the
empty 8 x 5 m zone, at the full limit alone and with the first try 0.02 rad inside it. One JSON line each."""
import json,math,os,sys
from multiprocessing import Pool
sys.path.insert(0,"tools/hwday")
import numpy as np
import plan_time_bench as b
D=-math.pi/2
P=[((3.6,0.,0.),(x,y,D)) for x in(5.6,5.9,6.2,6.5) for y in(-1.5,-1.7,-1.9)]+[((x,y,0.),(4.0,-1.5,D)) for x in(4.4,4.9,5.4) for y in(-1.7,-1.4,1.4,1.7)]
V=b.load_real_vehicle(b.ROOT/"config/real/vehicle.yaml"); G=b.rr.mission_geometry(b.chassis_model_path(b.ROOT/"config/real/vehicle.yaml").parent/"forklift.urdf",b.DEPTH_M,b.WIDTH_M)
E=b.OccupancyGrid(-1.0,-2.5,.05,np.zeros((160,100),bool)); CAP=0.3616; S=b.rr.planning_margin_ratio(V.steering,CAP)
def one(a): return {"i":a[0],"pallet":P[a[0]][0],"drop":P[a[0]][1],"margin":a[1],**b.plan(*P[a[0]],G,E,CAP,S if a[1] else None)}
if __name__=="__main__":
    with Pool(int(os.environ.get("SLURM_CPUS_PER_TASK","2"))) as p, open(os.environ["OUT"],"w") as f:
        for r in p.imap_unordered(one,[(i,m) for i in range(len(P)) for m in(0,1)]): print(json.dumps(r),file=f,flush=True)
