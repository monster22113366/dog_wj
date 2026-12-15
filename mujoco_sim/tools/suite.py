"""Run each motion independently and retain failed segments."""
import csv
import json
from collections import Counter
from run import root,run
from compare import compare

stand=json.loads((root/'config/stand.json').read_text())
cases={'disabled':{},'stand':stand,'repeat':stand,
       'stand250':dict(stand,step_us=250),'stand1000':dict(stand,step_us=1000),
       'rise':json.loads((root/'config/rise.json').read_text()),
       'fault':json.loads((root/'config/fault.json').read_text()),
       'push':dict(stand,push_us=3000000,push_end_us=3100000,fy=20),
       'noise':dict(stand,imu_delay=1000,motor_delay=1000,gyro_noise=.002,acc_noise=.02,q_noise=.0005,dq_noise=.005,tau_noise=.02),
       'low_limit':dict(stand,core_limit=5),
       'lower':dict(stand,duration=7,commands=stand['commands']+[[3500000,0,0,.36,0,0]]),
       'height':dict(stand,duration=6,commands=stand['commands']+[[3500000,1,0,.38,0,0]]),
       'estop':dict(stand,commands=stand['commands']+[[3000000,1,0,.36,0,1],[3100000,0,0,.36,0,2]])}
for key,v,w in [('trot',0,0),('forward',.12,0),('back',-.12,0),('left',0,.25),('right',0,-.25),('curve',.1,.25),('reverse',-.1,-.25)]:
    cases[key]=dict(duration=7,commands=stand['commands']+[[3000000,2,v,.36,w,0],[5500000,1,0,.36,0,0]])

def summarize(path):
    reasons=Counter()
    qp=Counter()
    swings=Counter()
    stages=Counter()
    first={}
    closure=branch=peak=0
    legs=('fr','rr','rl','fl')
    flight={l:0 for l in legs}
    samples=[]
    with (path/'ticks0.csv').open() as f:
        for row in csv.DictReader(f):
            def val(k):
                return float(row[k])
            t=val('t')
            reasons[row['reason']]+=1
            if val('reason'):
                first.setdefault(row['reason'],t)
            stage=row['stage'] if val('torque_valid') else 'off'
            stages[stage]+=1
            if val('torque_valid'):
                qp[row['qp']]+=1
                for l in legs:
                    if val(l+'_phase')==1:
                        swings[l]+=1
            if val('residual')>=closure:
                closure,when=val('residual'),t
            for l in legs:
                branch=max(branch,abs(val(l+'_branch')))
                if 3<=t<5.5 and stage=='3':
                    flight[l]+=int(not val(l+'_contact'))
            peak=max(peak,abs(val('height_est')-val('pos_z')) if val('torque_valid') else 0)
            if int(row['tick'])%250==0:
                samples.append([t,val('pos_x'),val('pos_y'),val('pos_z'),val('height_est'),stage])
    return dict(qp=qp,swing_ticks=swings,run=path.name,reasons=reasons,first=first,stages=stages,flight_ticks=flight,
                max_closure_m=closure,peak_s=when,max_passive_error_rad=branch,max_height_error_m=peak,
                end_z=val('pos_z'),samples=samples)

summary={}
for name,settings in cases.items():
    path=run(__import__('pathlib').Path((root/'build-current.txt').read_text().strip())/'dw_sim',settings,frozen=True)
    summary[name]=summarize(path)
    summary[name]['config']=settings
    if name=='repeat':
        compare(root/'results'/summary['stand']['run'],path)
    (root/'results/suite.json').write_text(json.dumps(summary,indent=2))
