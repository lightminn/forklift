"""How many missions the planner still finds, and how far their ends miss, by the curvature it may ask."""
import sys; sys.argv=[""]
sys.path.insert(0,"..")
from ret import *
from multiprocessing import Pool
rng=np.random.default_rng(1)
W=[]
while len(W)<120:
    px,py,pa=rng.uniform(2.6,4.6),rng.uniform(-.8,.8),rng.uniform(-.35,.35)
    dx,da=rng.uniform(2.8,5.2),-math.pi/2*rng.choice([1,1,-1]); dy=-1.5 if da<0 else 1.5
    W.append(((rng.uniform(-.1,.1),rng.uniform(-.1,.1),rng.uniform(-.1,.1)),(px,py,pa),(dx,dy,da)))
def one(a):
    i,k=a; t=time.time(); p=plan(*W[i],k=k); r={"i":i,"k":k,"ok":bool(p.success),"why":p.status,"s":time.time()-t}
    if p.success:
        r["m"]=[float(getattr(p,n).length_m) for n in("approach","transport","return_home")]
        for h,c in((0,0),(.0585,.045),(.0585,.0585),(.0585,.0315)):
            r[f"{h}/{c}"]=[follow(getattr(p,n),h,c) for n in("transport","return_home")]
    return r
if __name__=="__main__":
    KS=(.3616,.35,.339,.33); R=[]
    with Pool(int(__import__("os").environ.get("SLURM_CPUS_PER_TASK","8"))) as P:
        for r in P.imap_unordered(one,[(i,k) for i in range(len(W)) for k in KS]): R.append(r); print(json.dumps(r),file=open("cnt.jsonl","a"),flush=True)
