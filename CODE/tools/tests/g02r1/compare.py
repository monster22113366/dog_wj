from run import *
from collections import Counter
def read(p):
 with gzip.open(p,'rt') as f:return {int(r['us']):r for r in csv.DictReader(f)}
def label(r,l):
 if not int(r['stage_valid'])&4:return 'SKIP'
 if not int(r[l+'_valid']):return 'UNKNOWN'
 return 'STATIC' if int(r[l+'_static']) else 'NOT_STATIC'
def updated(r,l):
 return int(r['stage_valid'])&8 and int(r[l+'_observation_us'])==int(r['us'])
def write(name,rows):
 with (E/(name+'.csv')).open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
legs=['fr','rr','rl','fl']
detail=[];matrix=[];events=[];rr=[]
for owner in ['G01','Batch01']:
 slip=[r for r in csv.DictReader((A/'slip/raw/weighted_positive.csv').open()) if r['owner']==owner]
 assert len(slip)==(109 if owner=='Batch01' else 111)
 for version in ['G01','Batch01','R1']:
  def data(case):
   name=f'{owner}_{case}__{version}.csv.gz'
   rows=read(E/name)
   if version!='R1':
    ref=read(A/'slip/raw'/name)
    assert len(rows)==len(ref)
    for t,r in rows.items():
     assert all(r[k]==ref[t][k] for k in ref[t]),(name,t)
   return rows
  rows=data('push')
  for l in legs:
   group=[s for s in slip if s['leg']==l]
   if not group:continue
   times=[int(s['t_us']) for s in group];c=Counter()
   for s,t in zip(group,times):
    r=rows[t];tag=label(r,l);c[tag]+=1
    obs=bool(updated(r,l)); c['updates']+=obs
    provisional=bool(int(r['reacquiring'])&(1<<legs.index(l)))
    conf=float(r[l+'_conf'])
    detail.append(dict(owner=owner,version=version,leg=l,us=t,truth=s['weighted_xy'],truth_vx=s['base_truth_x'],label=tag,sources=r[l+'_source'],confidence=conf,load=r[l+'_load'],touch=r[l+'_touch'],obs_us=r[l+'_observation_us'],kf='velocity' if obs and provisional else 'full' if obs else 'none',precision_factor=conf**2 if obs and not provisional else 0,**{k:r[k] for k in ('prior_vx','kf_vx','kf_vy','kf_vz','height','Pvx','Pz','observations',l+'_est_vx') if not k.startswith(l+'_')},foot_vx=r[l+'_est_vx']))
   matrix.append(dict(owner=owner,version=version,leg=l,n=len(times),**{k:c[k] for k in ['STATIC','NOT_STATIC','UNKNOWN','SKIP','updates']},unknown_ratio=c['UNKNOWN']/len(times)))
   for t in times:
    if t-2000 in times:continue
    end=t
    while end+2000 in times:end+=2000
    seq=range(t,end+1,2000)
    events.append(dict(owner=owner,version=version,leg=l,start_us=t,end_us=end,not_static_ms=next(((q-t)/1000 for q in seq if label(rows[q],l)=='NOT_STATIC'),'censored'),excluded_ms=next(((q-t)/1000 for q in seq if label(rows[q],l) in ['UNKNOWN','NOT_STATIC']),'censored'),next_full_ms=next(((q-end)/1000 for q,r in rows.items() if q>end and updated(r,l) and label(r,l)=='STATIC'),'censored')))
  t=3538000 if owner=='G01' else 3262000
  r=data('rr')[t];rr.append(dict(owner=owner,version=version,us=t,tag=label(r,'rr'),source=r['rr_source'],touch=r['rr_touch'],load=r['rr_load'],updated=updated(r,'rr')))
  near=data('near')
  tags=Counter(label(r,l) for q,r in near.items() if 3200000<=q<5000000 for l in legs)
  print(owner,version,matrix[-2:],rr[-1],tags)
write('slip',detail);write('confusion',matrix);write('events',events);write('rr',rr)
