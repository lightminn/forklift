"""carry_room.py's rows: the carry without and with the room, side by side."""
import collections,json,sys
import numpy as np
for f in sys.argv[1:]:
    g=collections.defaultdict(dict)
    for l in open(f): r=json.loads(l); g[r["n"],r["i"]][r["room"]]=r
    for n in(1,2):
        m=[v for (k,_),v in sorted(g.items()) if k==n and len(v)==2]; b=[v for v in m if v[0]["ok"] and v[.02]["ok"]]
        d=[v[.02]["transport"]["m"]/v[0]["transport"]["m"]-1 for v in b]
        print(f"{f} pallet {n}: {len(m)} placements, no way {sum(not v[0]['ok'] for v in m)} -> {sum(not v[.02]['ok'] for v in m)}; carry over 10 % longer {sum(x>.1 for x in d)}, shorter by 10 % {sum(x<-.1 for x in d)}, most {max(v[.02]['transport']['m']-v[0]['transport']['m'] for v in b):+.1f} m; with the room {collections.Counter(v[.02]['transport']['src'] for v in b)}; planning over 8 s more {sum(v[.02]['s']-v[0]['s']>8 for v in m)}, most {max(v[.02]['s']-v[0]['s'] for v in m):+.1f} s")
        for room in(0,.02):
            T=[v[room]["transport"] for v in b]; c=[[x for x in t["miss"][:-1]] or [(0,0)] for t in T]; w=[max(abs(x[1]) for x in q) for q in c]; p=[max(x[0] for x in q) for q in c]; e=[t["miss"][-1] for t in T]
            print(f"   room {room}: carry median {np.median([t['m'] for t in T]):.2f} m, cusps {sum(len(t['miss'])-1 for t in T)}; carries with a cusp off by > 2.9 deg {sum(x>2.9 for x in w)}, > 5 cm {sum(x>5 for x in p)}, worst {max(w):.1f} deg {max(p):.1f} cm; put-down worst {max(x[0] for x in e):.1f} cm")
