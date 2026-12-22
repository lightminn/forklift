import json,sys,collections as C
g=C.defaultdict(list)
for l in open(sys.argv[1]):
    if l.startswith('CASE '): d=json.loads(l[5:]); g[d['mode']].append(d)
for k in sorted(g):
    x=g[k]; e=C.Counter(a['end'] for a in x); w=C.Counter(); h=sorted(a['home'] for a in x if a['end'] in('complete','partial'))
    for a in x: w.update(a['why'])
    print(k,len(x),dict(e),'touched',sum(a['touched'] for a in x),'home med/p90/max',(h[len(h)//2],h[int(.9*len(h))],h[-1]) if h else None,'wrong matches',sum(a['wrong'] for a in x),'worst accepted m/deg',max((a['acc_err'] or 0 for a in x)),max((a['acc_yaw'] or 0 for a in x)),'min share',min((a['min_share'] for a in x if a['min_share']),default=None),dict(w))
    for a in x:
        if a['wrong'] or a['touched'] or (k.endswith('new') and a['end'] not in('complete','partial')): print('   ',a['seed'],a['end'],'touched',a['touched'],'wrong',a['wrong'],a['acc_err'],a['acc_yaw'],a['hand'],a['why'])
