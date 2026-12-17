"""The table of count_map.py's rows (with "f": the file's name, cm_ the limit itself lowered, cr_ the first try only)."""
import collections,json,sys
import numpy as np
R=[json.loads(l) for l in open(sys.argv[1]) if l.startswith("{")]; T={(r["f"][3:],r["i"],r["n"],r["f"][:2],r["room"]):r for r in R}
for size in sorted({k[0] for k in T}):
    for n in(1,2):
        base={i:T[size,i,n,"cm",0.0] for i in range(40) if (size,i,n,"cm",0.0) in T}
        for how,room in(("cm",0.),("cm",.015),("cm",.02),("cr",.015),("cr",.02)):
            m={i:T[size,i,n,how,room] for i in base if (size,i,n,how,room) in T}
            if not m: continue
            s=np.array([r["s"] for r in m.values()]); d=np.array([r["s"]-base[i]["s"] for i,r in m.items()]); ok=[i for i in m if m[i]["ok"] and base[i]["ok"]]
            src=collections.Counter(v[0] for r in m.values() for v in r.get("src",{}).values())
            print("%-12s pallet %d %s %.3f: found %d of %d, lost %s; plan s med %.0f, 90%% %.0f, max %.0f; longer than at 0 by med %.0f, max %.0f; carry+return +%.1f m (max +%.1f); legs %s"%(size,n,how,room,sum(r["ok"] for r in m.values()),len(m),[i for i in m if base[i]["ok"] and not m[i]["ok"]],np.median(s),np.percentile(s,90),s.max(),np.median(d),d.max(),np.median([sum(m[i]["m"][1:])-sum(base[i]["m"][1:]) for i in ok]),max(sum(m[i]["m"][1:])-sum(base[i]["m"][1:]) for i in ok),dict(src)))
