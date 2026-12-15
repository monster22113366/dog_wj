"""Independent stronger slip witness. Avoid selecting one weak contact point."""
from common import *

def slip(out,obs=None,dest=None):
    if dest is None: dest=out/"matched"
    case=out/'push_BASELINE_500'
    d=read(case/'ticks0.csv.gz',True)
    if obs is None: obs={k:read(out/'dataset'/k/'push.csv.gz') for k in ['G01','A03','A04','all']}
    contacts={}
    with gzip.open(case/'contacts_ticks0.csv.gz','rt') as f:
        for row in csv.DictReader(f):
            if not 3200000<=int(row['now_us'])<3400000:continue
            key=(int(row['tick']),row['leg'])
            contacts.setdefault(key,[]).append([float(row[k]) for k in ('fz_W','vx_W','vy_W')])
    rows=[]
    for (j,l),points in sorted(contacts.items()):
        values=np.asarray(points)
        f=values[:,0].sum()
        if f<20:continue
        v=np.average(values[:,1:],weights=values[:,0],axis=0)
        if norm(v)<.10:continue
        r=dict(us=j*2000,leg=l,Fz=f,weighted_vx=v[0],weighted_vy=v[1],weighted_xy=norm(v),
               base_vx=d['vel_x'][j],tip_xy=norm([d[l+'_fk_true_velocity_W_'+s][j] for s in 'xy']))
        for k,s in obs.items():
            assert int(s['valid_stages'][j])&4 and int(s['us'][j])==r['us']
            r[k]=s[l+'_static'][j] if s[l+'_ok'][j] else np.nan
        rows.append(r)
    table(dest/'weighted.csv',rows)
    save(dest/'weighted.json',dict(n=len(rows),peak=max(r['weighted_xy'] for r in rows),
          yes={k:sum(r[k]==1 for r in rows) for k in obs},
          unknown={k:sum(np.isnan(r[k]) for r in rows) for k in obs}))
