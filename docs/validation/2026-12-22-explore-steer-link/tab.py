import json,sys,collections as c
r=[json.loads(l[5:]) for l in open(sys.argv[1]) if l.startswith('CASE ')]
import statistics
q=lambda v,p: None if not v else statistics.median(v) if p==.5 else sorted(v)[min(len(v)-1,int(p*len(v)))]
for m in ('rigid','before','after'):
    x=[a for a in r if a['mode']==m]
    if not x: continue
    home=[a['home_off_m'] for a in x if a['end'] in ('complete','partial')]
    print(m,len(x),dict(c.Counter(a['end'] for a in x)),'touched',sum(a['touched'] for a in x),'| home m med/p90/max',q(home,.5),q(home,.9),max(home,default=None),'| home yaw med',q([abs(a['home_yaw_deg']) for a in x if a['end'] in ('complete','partial')],.5),'| >0.3 m',sum(h>0.3 for h in home),'| path med',q([a['path_m'] for a in x],.5),'sim_s med',q([a['sim_s'] for a in x],.5),'| refused',sum('match_refused' in a['warnings'] for a in x),'uncertain',sum('position_uncertain' in a['warnings'] for a in x),'| looks med',q([a['looks'] for a in x],.5))
