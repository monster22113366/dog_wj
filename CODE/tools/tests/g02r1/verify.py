"""Fail on loss of an observed anchor safety property. Controller receives only the replay stream."""
from run import *
from collections import Counter
import math
def rows(name):
 path=E/name
 with (gzip.open(path,'rt') if name.endswith('.gz') else open(path)) as f:return list(csv.DictReader(f))
def write(filename,rs):
 with (E/filename).open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
def first(seq,key):return next((int(r['us']) for r in seq if r['tag']==key),None)
for v in ['G01','Batch01','R1']:
 for k,h in json.loads((E/(v+'.json')).read_text()).items():
  assert sha(B/('sim'+v)/k)==h
  if v=='R1' and k.startswith('CODE/'):assert sha(P(k[5:]))==h
for v,n in [('G01',111),('Batch01',109)]:
 slip=[r for r in rows('slip.csv') if r['version']=='R1' and r['owner']==v]
 assert len(slip)==n and all(r['kf']=='none' and r['label'] in ('UNKNOWN','NOT_STATIC') for r in slip)
 for event in rows('events.csv'):
  if event['version']=='R1':assert int(float(event['excluded_ms']))==0 and float(event['not_static_ms'])<=4
 assert all(r['tag']=='UNKNOWN' and r['source']=='15' and r['load']==r['touch']=='1' and r['updated']=='False' for r in rows('rr.csv') if r['version']=='R1')
 near=rows(v+'_near__R1.csv.gz')
 assert sum(int(r[l+'_static']) for r in near if 3200000<=int(r['us'])<5000000 for l in ['fr','rr','rl','fl'])==3600
 print(v,n,Counter(r['label'] for r in slip),'peak abs vx error',max(abs(float(r['kf_vx'])-float(r['truth_vx'])) for r in slip))
print('PASS frozen inputs, two RR rate witnesses and near support')
stats=[]
for version in ['G01','Batch01','R1']:
 rs=[r for r in rows('closed_slip.csv') if r['name']==version]
 if version=='R1':assert rs and all(r['tag'] in ('NOT_STATIC','UNKNOWN') and float(r['kf'])==0 for r in rs)
 trace=rows(version+'_push_500_0.csv.gz')
 for leg in ['fr','rr','rl','fl']:
  ts={int(r['us']):r for r in rs if r['leg']==leg}
  for start in ts:
   if start-2000 in ts:continue
   end=start
   while end+2000 in ts:end+=2000
   grp=[ts[t] for t in range(start,end+1,2000)]
   c=Counter(r['tag'] for r in grp)
   def delay(tag):
    t=first(grp,tag);return 'censored' if t is None else (t-start)/1000
   recovered=next(((round(float(r['t'])*1e6)-end)/1000 for r in trace if round(float(r['t'])*1e6)>end and int(r['valid_stages'])&8 and int(r[leg+'_static']) and float(r.get(leg+'_kf_consumed',1))==1),'censored')
   stats.append(dict(version=version,leg=leg,start=start,end=end,n=len(grp),static=c['STATIC'],unknown=c['UNKNOWN'],unknown_fraction=c['UNKNOWN']/len(grp),not_static=c['NOT_STATIC'],kf=sum(int(float(r['kf'])) for r in grp) if version!='G01' else 'NA',delay_not_static_ms=delay('NOT_STATIC'),delay_unknown_ms=delay('UNKNOWN'),next_static_ms=recovered))
write('closed_events.csv',stats)
for r in stats:print(r)
for case,mask in [('single',14),('paired',6),('paired_only',0),('common',0),('reverse',0),('common_prior_cancelled',0)]:
 data=[r for r in rows('common.csv') if r['case']==case and int(r['n'])>30]
 assert len(data)==170 and all(int(r['static_mask'])==mask and int(r['recovery_mask'])==0 and int(r['observations'])==mask.bit_count() for r in data),(case,data[0])
for case in ['all_common_small','two_loaded_common_small','all_common_large','two_split']:
 assert all(not int(r['observations']) and not int(r['static_mask']) and not int(r['recovery_mask']) for r in rows('R1-kf.csv') if r['case']==case and int(r['n'])>30)
print('PASS sustained common and partial slip, no provisional update')
for r in rows('loop.csv'):
 if r['version']!='R1':continue
 if r['age']=='4000':assert float(r['peak'])==0 and int(r['reason'])==4
 if r['case']=='long':assert not r['fault'] and int(r['support_ticks'])>=10000 and float(r['min_after302'])>.35
 if r['case']=='lowLong':assert float(r['peak42'])<.001 and int(r['sat'])==0
for r in rows('impulse.csv'):
 if int(r['lag_us'])<=2000:assert float(r['final20_rads'])<.02
assert sha(E/'spectrum.csv')==sha(A/'pd/spectrum.csv')
outliers=[]
for r in rows('spectrum.csv'):
 if r['policy']!='Batch01':continue
 if int(r['lag'])<=2000 and int(r['unstable']):outliers.append((r['pose'],r['eps'],r['step'],r['lag']))
 if int(r['lag'])==4000 and r['pose'] in ('low','mid'):assert float(r['rho'])>1.06
assert set(outliers)=={('cross','2.5e-07',s,a) for s in ('500','250') for a in ('0','2000')}
print('LIMIT: four solver-sensitive small FD outliers in archived sweep',outliers)
for r in rows('sweep-tight.csv'):
 if r['policy']=='Batch01':assert bool(int(r['unstable']))==(int(r['lag'])==4000)
assert len(rows('modes.csv'))==756 and max(float(r['radius']) for r in rows('modes.csv') if r['law']=='scheduled')<1
print('PASS delay envelope and 20s support')
for before,after in zip(rows('Batch01-eskf.csv'),rows('R1-eskf.csv'),strict=True):
 if after['case']=='initial_error_45deg_mag_5pct' and after['version']=='new':
  assert float(before['last_tilt_error'])>44 and float(after['last_tilt_error'])<.01
  assert int(after['last_over_one_us'])<3100000
 else:assert before==after,(before,after)
assert '141 → 142 → 142' in (E/'R1-mcu.log').read_text()
assert len(json.loads((E/'offline.json').read_text())['tests'])==28
print('PASS ESKF, MCU and regression')
