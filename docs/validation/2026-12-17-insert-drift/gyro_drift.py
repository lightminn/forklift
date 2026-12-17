"""The gyro for the heading in the docking, with an error that grows with time: how much drift the bundled pallet's margin bears.
The same plant and starts as play_var.py; beside it, following the SLAM with the motor angle for the heading (today's)."""
import play_var as pv
from play_var import *
def run_g(args):
    """play_var.run with the gyro's turn off by ``drift`` deg/s (a constant of the run, either sign) and white noise ``sd`` deg at 10 Hz."""
    (drift,sd),rest=args[0],args[1]
    rng=np.random.default_rng(10**6+rest[1]); g=math.radians(drift)*rng.choice([-1,1])
    pv.GYRO=lambda dth: dth+g*DT+math.radians(sd)*math.sqrt(DT/.1)*rng.normal()
    return pv.run(rest)
DRIFT=[0.,.003,.006,.01,.02,.04]  # deg/s; the insert's straight lasts about 21 s at 0.06 m/s
SPECS=[SP[0],SP[1],SP[2],SP[3]]
if __name__=="__main__":
    with Pool(6) as P:
        for nm,sp,by,j in SPECS:
            print("== "+nm,flush=True)
            for label,v,ds in [("SLAM followed, motor angle",("follow",.28,.6,0),[0.]),("gyro heading, SLAM 4 s",("gyro",.28,.6,4.),DRIFT)]:
                for d in ds:
                    R=P.map(run_g,[((d,.0),(s,1000*i+q,sp,by,v,j)) for q,s in enumerate(S) for i in range(2)],chunksize=7); t=np.array([r[0] for r in R])
                    print("  %-28s drift %.3f deg/s %3.0f /%4.0f /%4.0f  (%3d)"%(label,d,np.median(t),np.percentile(t,90),t.max(),(t>45).sum()),flush=True)
