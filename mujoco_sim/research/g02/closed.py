import shutil
from common import *

def config(case,profile,step):
    change=dict(step_us=step,duration=.62,commands=[[20000,1,0,.36,0,0]],**PROFILES[profile])
    if case in ('lowLong','midLong'):
        change.update(POSES[case[:-4]],duration=2.4)
        return settings(change,False)
    if case in POSES:
        change.update(POSES[case],duration=5 if case=='near' else 1.4)
    elif case=='off':
        change.update(POSES['low'],commands=[],duration=.08)
    elif case=='rr':
        change.update(duration=4,commands=change['commands']+[[3000000,2,0,.36,0,0]])
    elif case=='push':
        change.update(duration=3.6,push_us=3200000,push_end_us=3280000,fx=240)
    elif case!='attitude':
        raise ValueError(case)
    return settings(change,False)

def closed(binary,out,case,profile,step):
    folder=out/(case+'_'+profile+'_'+str(step))
    folder.mkdir()
    cfg=config(case,profile,step)
    raw=run(binary,cfg,frozen=True)
    for p in raw.iterdir():
        if p.suffix in ('.json','.csv'):
            with p.open('rb') as f,gzip.open(folder/(p.name+'.gz'),'wb',compresslevel=2) as g:
                shutil.copyfileobj(f,g)
        else:
            shutil.copyfile(p,folder/p.name)
    save(folder/'config.json',cfg)
    return folder

def freeze(folder,path):
    d=read(folder/'ticks0.csv.gz')
    assert np.array_equal(d['tick'],np.arange(len(d['t'])))
    tau=np.column_stack([d[k+'_sent'] for k in AXES])
    # Reconstruct the float outputs from the 16 significant digit log.
    tau=tau.astype('f').astype(float)
    assert np.isfinite(tau).all() and abs(tau).max()<=20
    np.savetxt(path,np.column_stack([2000*d['tick'],tau]),delimiter=',',fmt='%.17g',
               header=','.join(['us']+AXES),comments='')
    save(path.with_suffix('.json'),dict(source=folder.name,source_sha256=sha(folder/'ticks0.csv.gz'),
                                        torque_sha256=sha(path),config=json.loads((folder/'config.json').read_text())))
