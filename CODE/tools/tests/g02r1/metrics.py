from run import *
import math,collections
def write(name,rows):
 with (E/name).open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
legs=['fr','rr','rl','fl']
def scan(d):
 name=d.parent.name[3:];case,step,age=d.name.split('_')
 first={};peak=0;sat=0;v42=0.;swing=0;support=0;minimum=1;errors=[];votes=[];slips=[]
 points=collections.defaultdict(list)
 if case=='push':
  with (d/'contacts_ticks0.csv').open() as f:
   for v in csv.DictReader(f):
    if 3200000<=int(v['now_us'])<3400000:
     points[int(v['now_us']),v['leg']].append(tuple(float(v[k]) for k in ['fz_W','vx_W','vy_W']))
 with (d/'ticks0.csv').open() as f:
  reader=csv.DictReader(f);axes=[k[:-5] for k in reader.fieldnames if k.endswith('_sent')]
  for r in reader:
   t=float(r['t']);us=round(t*1e6)
   stage=int(r['stage']);support+=stage==2
   effort=max(abs(float(r[k+'_sent'])) for k in axes);peak=max(peak,effort);sat+=effort>=19.999
   if t<.042:v42=max(v42,abs(float(r['fr_knee_motor_dq'])))
   if t>=3.02:minimum=min(minimum,float(r['pos_z']))
   if int(r['health'])==2 and t>=.02 and 'fault' not in first:first.update(fault=t,reason=r['reason'])
   if stage==2:first.setdefault('support',t)
   if int(r['contacts']):first.setdefault('contact',t)
   if int(r['fr_phase'])==1:swing+=1
   if stage==1 and int(r['joint_ref_valid']) and .02<=t<=.5:
    errors.extend((float(r[k+'_q'])-float(r[k+'_ref']))**2 for k in axes)
   if us==174000:
    def tilt(p):return math.degrees(math.acos(max(-1,min(1,1-2*sum(float(r[p+k])**2 for k in '12')))))
    first['tilt_error174']=abs(tilt('quat')-tilt('est'))
   if case in ['push','rr','long','lower','walk','lowLong','attitude'] and (case!='long' or us%20000==0):
    votes.append({k:r[k] for k in fields if k in r})
   if case!='push' or not 3200000<=us<3400000:continue
   for l in legs:
    ps=points[us,l];fz=sum(q[0] for q in ps)
    if fz<20:continue
    slip=math.hypot(*(sum(q[0]*q[k] for q in ps)/fz for k in [1,2]))
    tag='SKIP' if not int(r['valid_stages'])&4 else 'UNKNOWN' if not int(r[l+'_static_ok']) else 'STATIC' if int(r[l+'_static']) else 'NOT_STATIC'
    if slip>=.1:
     slips.append(dict(name=name,leg=l,us=us,fz=fz,speed=slip,tag=tag,kf=r.get(l+'_kf_consumed','NA'),vx=r['est_vel_x'],height=r['height_est'],pvx=r['covariance3'],pz=r['covariance2']))
 if votes:
  with gzip.open(E/f'{name}_{d.name}.csv.gz','wt') as f:
   w=csv.DictWriter(f,fieldnames=list(votes[0]));w.writeheader();w.writerows(votes)
 return dict(version=name,case=case,step=step,age=age,**{k:first.get(k,'')for k in ['contact','support','fault','reason','tilt_error174']},end=t,z=r['pos_z'],min_after302=minimum if t>=3.02 else '',support_ticks=support,swing_fr=swing,peak=peak,sat=sat,peak42=v42,rms=math.sqrt(sum(errors)/len(errors))if errors else '',settings=sha(d/'settings'),script=sha(d/'script'),ticks=sha(d/'ticks0.csv')),slips
fields='t reason stage health valid_stages torque_valid quat0 quat1 quat2 quat3 est0 est1 est2 est3 pos_z height_est est_vel_x est_vel_z covariance3 covariance2 observations reacquiring fr_knee_motor_dq fr_knee_motor_sent motor_us'.split()+[l+'_'+s for l in legs for s in 'static static_confidence static_ok static_sources load touch kf_consumed phase'.split()]
summary=[];slips=[]
for n in sys.argv[1:]:
 for p in sorted((B/('sim'+n)).glob('*_*/ticks0.csv')):
  if len(p.parent.name.split('_'))!=3:continue
  row,detail=scan(p.parent);summary.append(row);slips.extend(detail)
  if row['case'] in ['long','push','rr','lower','walk','lowLong']:
   print(*list(row.values())[:14],collections.Counter(s['tag'] for s in detail),flush=True)
write('loop.csv',summary);write('closed_slip.csv',slips)
