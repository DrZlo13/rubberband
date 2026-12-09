# SPDX-FileCopyrightText: 2026 Sergei Gavrilov
# SPDX-License-Identifier: AGPL-3.0-only
import json, re, sys, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from shapely.geometry import LineString
from rb.viz import draw
bj, rj, dj, out = sys.argv[1:5]
b=json.load(open(bj)); r=json.load(open(rj)); d=json.load(open(dj))
vs=[]
for v in d['violations']:
    if v['type'] not in ('clearance','shorting_items','tracks_crossing'): continue
    m=re.search(r'actual ([\d.]+)',v['description'])
    vs.append((float(m.group(1)) if m else 0,v))
vs.sort(key=lambda x:x[0])
sel=vs[::max(1,len(vs)//4)][:4]
if len(sys.argv)>5:
    pts=[tuple(map(float,a.split(','))) for a in sys.argv[5:]]
    sel=[min(vs,key=lambda x:(x[1]['items'][0]['pos']['x']-q[0])**2+(x[1]['items'][0]['pos']['y']-q[1])**2) for q in pts]
fig,axs=plt.subplots(2,2,figsize=(14,14))
for ax,(a,v) in zip(axs.flat,sel):
    draw(dict(b,tracks=[],vias=[]),ax,tracks=False)
    for t in r['tracks']:
        g=LineString(t['pts']).buffer(t['width']/2)
        x,y=g.exterior.xy; ax.fill(x,y,alpha=0.35,color='r' if t['layer']=='F.Cu' else 'b')
        X,Y=zip(*t['pts']); ax.plot(X,Y,'k-',lw=0.4)
    for vv in r['vias']: ax.add_patch(plt.Circle(vv['pos'],vv['diameter']/2,fc='#555',alpha=.6))
    p=v['items'][0]['pos']
    ax.plot(p['x'],p['y'],'kx',ms=12,mew=2)
    z=float(__import__('os').environ.get('Z','1.5')); ax.set_xlim(p['x']-z,p['x']+z); ax.set_ylim(p['y']+z,p['y']-z)
    ax.set_title(f"{a} | "+' / '.join(i['description'][:40] for i in v['items']),fontsize=7)
fig.savefig(out,dpi=80)
