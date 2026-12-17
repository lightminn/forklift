"""The carry with and without the steering room (PlannerConfig.margin_ratio, 0.02 rad) on the surveyed map: whether a way is
found, its length, where it came from, and how far its cusps and its end miss when followed with no play and no compensation.

count_map.py's 40 placements and its env (MAP, SIZE); follow_ends.py's follower."""
import json,os,sys,time
from multiprocessing import Pool
os.environ["RUNG"]="1"; H=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,H)
import count_map as m
from follow_ends import follow
from forklift_core.planning.pallet_mission import margin_record
def one(a):
    i,n,room=a; p,d1,d2=m.W[i]; t=time.time(); o=m.M if n==1 else m.occ([m.Rectangle(d1[0],d1[1],m.DEPTH,m.WIDTH,d1[2])])
    k=float(m.V.steering.curvature(m.TOP-room)) if room else .3616
    ans,pl=m.pc.check_route(p,d1 if n==1 else d2,(0,0,0),(0,0,0),geometry=m.G,bounds=m.B,occupancy=o,planner=m.make_transport_planner_config(curvature_limit_inv_m=.3616,**({"margin_ratio":k/.3616} if room else {})))
    r={"i":i,"n":n,"room":room,"ok":bool(pl.success),"why":pl.status,"s":round(time.time()-t,1)}
    if pl.success:
        for x in("transport","return_home"):
            q=getattr(pl,x); r[x]={"m":float(q.length_m),"src":(margin_record(q) or {}).get("path_source"),"miss":follow(q,0,0)}
    return r
if __name__=="__main__":
    with Pool(int(os.environ.get("SLURM_CPUS_PER_TASK","3"))) as P,open(os.environ["OUT"],"w") as f:
        for r in P.imap_unordered(one,[(i,n,r) for i in range(int(os.environ.get("N",40))) for n in(1,2) for r in(0,.02)]): print(json.dumps(r),file=f,flush=True)
