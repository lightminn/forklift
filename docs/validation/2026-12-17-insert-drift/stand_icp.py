"""The A2M12's standing records: each scan matched (point-to-line ICP) to a map of the record's own first 60 scans; the pose's wander."""
import sys,json,base64,math,numpy as np
from forklift_core.sensors import scan_feed as sf
from scipy.spatial import cKDTree
D=sys.argv[1].rstrip("/")+"/"  # the folder of the standing records (data/a2m12_check, not in git)
def load(f):
    out=[]
    for l in open(f):
        b=base64.b64decode(json.loads(l)["frame"]); n=int.from_bytes(b[4:8],"little"); h=json.loads(b[8:8+n]); body=b[8+n:]
        m=round((2*math.pi)/h["angle_increment"]); r=np.frombuffer(body[:4*m],dtype="<f4")
        a=h["angle_min"]+h["angle_increment"]*np.arange(len(r)); ok=np.isfinite(r)&(r>0.2)&(r<12); r,a=r[ok],a[ok]
        keep=np.r_[True,np.diff(r)!=0]; out.append((h["ros_stamp_ns"]*1e-9,np.c_[r[keep]*np.cos(a[keep]),r[keep]*np.sin(a[keep])]))
    return out
for f in sys.argv[2:]:
    S=load(D+f); P=np.concatenate([p for _,p in S[:60]]); t=cKDTree(P); _,i=t.query(P,k=40); Q=P[i]-P[i].mean(1,keepdims=True)
    C=np.einsum("nki,nkj->nij",Q,Q); w,v=np.linalg.eigh(C); N=v[:,:,0]; good=w[:,0]<0.05*w[:,1]
    out=[]
    for ts,p in S[60:]:
        x=np.zeros(3)
        for _ in range(12):
            c,s=math.cos(x[2]),math.sin(x[2]); q=p@np.array([[c,s],[-s,c]])+x[:2]; d,j=t.query(q); m=(d<0.15)&good[j]
            n=N[j[m]]; e=((q[m]-P[j[m]])*n).sum(1); J=np.c_[n,(-(q[m][:,1]-x[1])*n[:,0]+(q[m][:,0]-x[0])*n[:,1])]; W=1/np.maximum(1,np.abs(e)/0.02)
            dx=np.linalg.solve((J*W[:,None]).T@J+1e-9*np.eye(3),-(J*W[:,None]).T@e); x+=dx
            if np.abs(dx).max()<1e-6: break
        out.append([ts,*x])
    A=np.array(out); A[:,0]-=A[0,0]; dt=np.median(np.diff(A[:,0])); print("%s: %d scans, %.0f s, %.1f Hz"%(f,len(A),A[-1,0],1/dt))
    for nm,k,u in (("x mm",1,1e3),("y mm",2,1e3),("yaw deg",3,math.degrees(1))):
        z=(A[:,k]-A[:,k].mean())*u; n=int(round(3/dt)); m3=np.convolve(z,np.ones(n)/n,"valid")
        ac=[np.corrcoef(z[:-l],z[l:])[0,1] for l in (1,int(1/dt),int(3/dt),int(10/dt))]
        print("   %-8s sd %.3f  max %.3f | 3 s mean: sd %.3f max %.3f | autocorr 1 scan/1/3/10 s: %s"%(nm,z.std(),abs(z).max(),m3.std(),abs(m3).max()," ".join("%.2f"%v for v in ac)))
