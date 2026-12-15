"""Matched observation comparisons, separated from changed closed-loop trajectories."""
import subprocess,io
from phase import angle,tilt
from common import *

def compare(out):
    path=out/'matched'
    path.mkdir()
    errors=[];phases=[];groups=[]
    for tag in ['G01','A01','A02','A03','A04','all']:
        b=out if tag=='G01' else out/'candidates'/tag
        info=json.loads((b/'binding.json').read_text())
        binary=Path(info['identity']['configure'][4])/'dw_sim'
        assert verify(binary,info['version'])==info
        for case in ['near','rr','low','push']:
            d=read(out/(case+'_BASELINE_500')/'ticks0.csv.gz',True)
            stream=read(out/'dataset'/tag/(case+'.csv.gz'))
            valid=(stream['valid_stages'].astype(int)&8)!=0
            if case=='push':valid &= (d['t']>=3.2)&(d['t']<3.4)
            if case=='rr':valid &= (d['t']>=3.5)&(d['t']<3.65)
            valid &= np.isfinite(d['est_vel_x'])
            dv=norm(vec(stream,'kf_v')-vec(d,'vel_'))[valid]
            errors.append(dict(version=tag,source=case,n=len(dv),rms=np.sqrt(np.mean(dv**2)),peak=dv.max()))
            if case=='push':
                with gzip.open(out/'dataset/push/truth.csv.gz','rt') as f:
                    samples=[r for r in csv.DictReader(f) if 'sliding' in r['tags'] and 3200000<=int(r['us'])<3400000]
                result=[]
                for r in samples:
                    j=int(r['us'])//2000
                    l=r['leg']
                    result.append('skip' if not (int(stream['valid_stages'][j])&4) else
                            'unknown' if stream[l+'_ok'][j]==0 else 'yes' if stream[l+'_static'][j] else 'no')
                groups.append(dict(variant=tag,n=len(samples),**{k:result.count(k) for k in ['yes','no','unknown','skip']}))
        if tag not in ('G01','A02','all'):continue
        src=binary.parents[1]/'source/CODE/USER/Component/eskf'
        exe=path/(tag+'_eskf')
        cmd=['cc','-O3','-DNDEBUG','-I',str(src),str(HERE/'eskf_stream.c'),str(src/'eskf.c'),'-lm','-o',str(exe)]
        subprocess.run(cmd,check=True)
        save(path/(tag+'.json'),dict(args=cmd,sha=sha(exe),source_sha=sha(src/'eskf.c'),A=info['A_sha256']))
        for obs in sorted((out/'phase').glob('*_125_*.imu')):
            trace=np.loadtxt(obs.with_suffix('.csv'),delimiter=',',skiprows=1)
            proc=subprocess.run([exe],input=obs.read_text(),text=True,capture_output=True,check=True)
            est=np.loadtxt(io.StringIO(proc.stdout),skiprows=1,delimiter=',')
            np.testing.assert_array_equal(trace[:,0],est[:,0])
            err=angle(trace[:,16:20],est[:,1:5])
            if tag=='G01':np.testing.assert_allclose(err,trace[:,20],atol=1e-7)
            phases.append(dict(version=tag,stream=obs.stem,sha=sha(obs),qerr_cycle174=err[174],peak=err.max(),accepted=sum(est[:,5]==1)))
            (path/(tag+'_'+obs.stem+'.csv')).write_text(proc.stdout)
    table(path/'velocity.csv',errors)
    table(path/'sliding.csv',groups)
    table(path/'phase.csv',phases)
