"""The table of count_plans.py's rows (cnt.jsonl): plans found, the way's length, the ends' misses by the planning limit."""
import collections,json,sys
import numpy as np
R=[json.loads(l) for l in open(sys.argv[1])]; by=collections.defaultdict(dict)
for r in R: by[r["i"]][r["k"]]=r
KS=sorted({r["k"] for r in R},reverse=True); full={i:m for i,m in by.items() if len(m)==len(KS)}
ok={i:m for i,m in full.items() if all(m[k]["ok"] for k in KS)}
print("missions at every limit %d of %d, found at every limit %d"%(len(full),len(by),len(ok)))
for k in KS:
    bad=collections.Counter(m[k]["why"] for m in full.values() if not m[k]["ok"])
    print("%.4f found %d; %s; plan time med/max %.0f/%.0f s; transport+return med %.1f m"%(k,sum(m[k]["ok"] for m in full.values()),dict(bad),np.median([m[k]["s"] for m in full.values()]),max(m[k]["s"] for m in full.values()),np.median([sum(m[k]["m"][1:]) for m in ok.values()])))
    for c in("0/0","0.0585/0.0585","0.0585/0.045","0.0585/0.0315"):
        re=[m[k][c][1][-1] for m in ok.values()]; tr=[m[k][c][0][-1] for m in ok.values()]
        cu=[max([x[0] for x in m[k][c][0][:-1]+m[k][c][1][:-1]] or [0]) for m in ok.values()]; f=lambda a:"%5.1f /%5.1f /%5.1f"%tuple(np.percentile(a,(50,90,100)))
        print("   play/entry %-14s return end cm %s, deg %s, over 10 cm %3d | drop end cm %s | worst cusp cm %s"%(c,f([x[0] for x in re]),f([abs(x[1]) for x in re]),sum(x[0]>10 for x in re),f([x[0] for x in tr]),f(cu)))
