import csv,sys,math,bisect,json,glob
w=lambda a: math.atan2(math.sin(a),math.cos(a)); out=[]
for B in sys.argv[1:]:
    W=B+"/world"
    try: T=[tuple(map(float,r[:9])) for r in list(csv.reader(open(W+"/truth.csv")))[1:] if len(r)>=9]
    except Exception: continue
    tt=[t[0] for t in T]
    for f in sorted(glob.glob(B+"/home/hwday/operating/run_*/run.jsonl"))[:1]:
        seg=[]; last=0; prev=None; same=0
        for l in open(f):
            if '"t": "tick"' not in l[:14]: continue
            r=json.loads(l)
            if r["phase"] not in("approach","transport","return_home") or r["permit"]!="DRIVING": continue
            if r["ns"]-last<95e6: continue
            q=T[min(len(T)-1,bisect.bisect_left(tt,r["ns"]))]; e=r["rear"]; c=w(e[2]-r["odom"][2])
            same=same+1 if prev is not None and abs(c-prev)<2e-5 else 0; prev=c
            if (r["ns"]-last>5e8 or same>30) and seg:
                if len(seg)>=150: out.append(seg[:-30] if same>30 else seg)
                seg=[]
            last=r["ns"]
            if same>30: continue
            dx,dy=e[0]-q[1],e[1]-q[2]; s=q[3]
            seg.append([round(-dx*math.sin(s)+dy*math.cos(s),5),round(w(e[2]-q[3]),6)])
        if len(seg)>=150: out.append(seg)
json.dump(out,sys.stdout)
