"""How far scan matching leans while the truck rolls, from day 1's slow straights, and whether the gyro should give the heading.

    moving_slam.py TELEOP.jsonl IMU.jsonl

TELEOP is a teleop record with its scans (조사 시작 pressed), IMU the D435i record taken with it (tools/hwday/jetson_steer_yaw.sh).
Each forward roll between two stands of 10 s and more: every scan is matched (point-to-line ICP, as stand_icp.py) to the
scans of the stand before it, and set beside the gyro's turn and the left wheel's way. Printed per roll: the gyro's turn
against the scans' from stand to stand (its drift), and the matching's side and yaw off that way while rolling, a line
taken out. Then play_var.py's table with an error of that size and length: today's way beside the gyro's.

It is the matching of one scan to a near map, not slam_toolbox itself, and a lean that grows evenly with the way is taken
for the gyro's drift and does not show.
"""
import math,sys
import numpy as np
from pathlib import Path
from scipy.spatial import cKDTree
from forklift_core.live.survey_scans import walk
from forklift_core.plant import steer_yaw as sy
from forklift_core.plant.real_vehicle import load_real_vehicle
from forklift_core.sensors import gyro_yaw
from forklift_core.sensors.lidar_cfg import load_lidar_config
from forklift_core.sensors.scan_feed import ScanFeed
ROOT=Path(__file__).resolve().parents[3]
MAP_SCANS=60
def mul(a,b): c,s=math.cos(a[2]),math.sin(a[2]); return np.array([a[0]+c*b[0]-s*b[1],a[1]+s*b[0]+c*b[1],a[2]+b[2]])
def inv(a): c,s=math.cos(a[2]),math.sin(a[2]); return np.array([-c*a[0]-s*a[1],s*a[0]-c*a[1],-a[2]])
def points(scan):
    r,a=np.asarray(scan.ranges,float),np.asarray(scan.angles,float); ok=np.isfinite(r)&(r>.2)&(r<12); r,a=r[ok],a[ok]
    k=np.r_[True,np.diff(r)!=0]; return np.c_[r[k]*np.cos(a[k]),r[k]*np.sin(a[k])]
def line_map(clouds):
    """Cells of 2 cm averaged first: of scans taken at a stand the nearest points all lie along one beam, not along the wall."""
    P=np.concatenate(clouds); _,c,n=np.unique(np.floor(P/.02).astype(int),axis=0,return_inverse=True,return_counts=True); c=c.ravel()
    P=np.c_[np.bincount(c,P[:,0]),np.bincount(c,P[:,1])]/n[:,None]; P=P[n>=3]; t=cKDTree(P); N=np.zeros_like(P); good=np.zeros(len(P),bool)
    for k,i in enumerate(t.query_ball_point(P,.12)):
        if len(i)<5: continue
        Q=P[i]-P[i].mean(0); w,v=np.linalg.eigh(Q.T@Q); N[k]=v[:,0]; good[k]=w[0]<.05*w[1]
    return t,P,N,good
def match(m,p,x):
    t,P,N,good=m; x=np.array(x,float)
    for _ in range(20):
        c,s=math.cos(x[2]),math.sin(x[2]); q=p@np.array([[c,s],[-s,c]])+x[:2]; d,j=t.query(q); k=(d<.15)&good[j]
        if k.sum()<50: return None
        n=N[j[k]]; e=((q[k]-P[j[k]])*n).sum(1); J=np.c_[n,-(q[k][:,1]-x[1])*n[:,0]+(q[k][:,0]-x[0])*n[:,1]]; W=1/np.maximum(1,np.abs(e)/.02)
        dx=np.linalg.solve((J*W[:,None]).T@J+1e-9*np.eye(3),-(J*W[:,None]).T@e); x+=dx
        if np.abs(dx).max()<1e-6: break
    return x
def rolls(teleop,imu_path,vehicle=ROOT/"config/real/vehicle.yaml",lidar=ROOT/"config/real/lidar.yaml"):
    veh=load_real_vehicle(Path(vehicle)); mpc=2*math.pi*veh.wheel_radius_m[0]/veh.counts_per_wheel_rev[0]; y_left=veh.track_m/2
    mt=load_lidar_config(Path(lidar)).mount; X=np.array([mt[0],mt[1],mt[3]],float)
    st,imu=sy.load_state(teleop),sy.load_imu(imu_path); sy.check_together(st,imu)
    stands=sy.still_windows(st,sy.left_speed(st,mpc)); biases,up=sy.bias_and_up(imu,stands)
    scans=[(s.stamp_mono_ns,points(s)) for _,_,_,s in walk([str(teleop)],ScanFeed()) if s is not None]; ts=np.array([t for t,_ in scans])
    for a,b in zip(biases,biases[1:]):
        (a0,a1),(b0,b1)=a["span_ns"],b["span_ns"]; way=(np.interp(b0,st.t_ns,st.count_l)-np.interp(a1,st.t_ns,st.count_l))*mpc
        still=np.flatnonzero((ts>=a0)&(ts<=a1))[-MAP_SCANS:]; go=np.flatnonzero((ts>a1)&(ts<b0)); after=np.flatnonzero((ts>=b0)&(ts<=b1))[:MAP_SCANS]
        if way<.5 or len(still)<20 or len(after)<20 or len(go)<30: continue
        m=line_map([scans[i][1] for i in still]); dr=np.zeros(3); last=int(a1); out=[]
        for i in [*go,*after]:
            t=int(min(ts[i],b0)); d=0.
            if t>last:
                d=gyro_yaw.yaw_change(imu.gyro_t_ns,imu.gyro,[a],up,last,t,gap_s=sy.SEG_GAP_S)  # the bias of the stand before alone, as on line
                if d is None: out=[]; break
                ds=(np.interp(t,st.t_ns,st.count_l)-np.interp(last,st.t_ns,st.count_l))*mpc+y_left*d  # the axle's middle
                dr=mul(dr,(ds*math.cos(d/2),ds*math.sin(d/2),d)); last=t
            z=match(m,scans[i][1],mul(mul(inv(X),dr),X))
            if z is not None: out.append([ts[i]*1e-9,*dr,*mul(mul(X,z),inv(X)),i>=after[0]])
        if len(out)<50: continue
        o=np.array(out); o[:,0]-=a1*1e-9; go=o[o[:,7]==0]; end=o[o[:,7]==1]
        e=np.c_[-np.sin(go[:,3])*(go[:,4]-go[:,1])+np.cos(go[:,3])*(go[:,5]-go[:,2]),go[:,6]-go[:,3]]; t=go[:,0]
        for k in (0,1): e[:,k]-=np.polyval(np.polyfit(t,e[:,k],1),t)
        yield {"way_m":float(way),"s":float((b0-a1)*1e-9),"drift_deg":math.degrees(float(np.median(end[:,3]-end[:,6]))),"t":t,"e":e}
def length_s(t,z):
    """The lean's length: the first lag at which its autocorrelation is under 1/e."""
    dt=float(np.median(np.diff(t))); z=z-z.mean(); v=float(z@z)
    for k in range(1,len(z)//2):
        if v<=0 or z[:-k]@z[k:]/v<math.exp(-1): return k*dt
    return len(z)//2*dt
def main():
    R=list(rolls(sys.argv[1],sys.argv[2]))
    if not R: print("no forward roll of 0.5 m and more between two stands with scans and gyro"); return 1
    for r in R:
        e=r["e"]; print("roll %.2f m %4.0f s | gyro - scans %+.2f deg (%.3f deg/s) | while rolling: side sd %.1f max %.1f mm, yaw sd %.2f deg, length %.1f s"
              %(r["way_m"],r["s"],r["drift_deg"],abs(r["drift_deg"])/r["s"],1e3*e[:,0].std(),1e3*np.abs(e[:,0]).max(),math.degrees(e[:,1].std()),length_s(r["t"],e[:,0])))
    side=float(np.sqrt(np.mean([r["e"][:,0].var() for r in R]))); yaw=math.degrees(float(np.sqrt(np.mean([r["e"][:,1].var() for r in R])))); tau=max(.1,float(np.median([length_s(r["t"],r["e"][:,0]) for r in R])))
    drift=max(abs(r["drift_deg"])/r["s"] for r in R)
    from multiprocessing import Pool
    import gyro_drift as gd
    got=[]
    with Pool(6) as P:
        for label,v,d in (("SLAM followed, motor angle",("follow",.28,.6,0),0.),("gyro heading, SLAM 4 s",("gyro",.28,.6,4.),drift)):
            q=P.map(gd.run_g,[((d,0.),(s,1000*i+n,("ou",side,yaw,tau),0,v,None)) for n,s in enumerate(gd.S) for i in range(2)],chunksize=7); x=np.array([r[0] for r in q]); got.append(x)
            print("  %-28s fork tips %3.0f /%4.0f /%4.0f mm, over 45 mm: %d of 108"%(label,np.median(x),np.percentile(x,90),x.max(),(x>45).sum()))
    now,gyro=((x>45).sum() for x in got)
    print("VERDICT:","the gyro heading helps (%d -> %d): bring it to the lead"%(now,gyro) if now-gyro>=5 and drift<=.04 else "leave the gyro heading off (%d -> %d, drift %.3f deg/s)"%(now,gyro,drift)); return 0
if __name__=="__main__": sys.exit(main())
