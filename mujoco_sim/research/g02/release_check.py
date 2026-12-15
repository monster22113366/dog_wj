"""Release comparison, independently recompiled. Only validation reads the oracle."""
from analysis import summarize
from phase import phase,tilt,angle
from contact import stream,export,pack
from replay import replay
from decompose import decomposition
from common import *
import subprocess,io

def validate(root):
    new=root/'Batch01'
    paired=[]
    versions={}
    for tag in ['G01','Batch01']:
        b=root/tag
        rec=json.loads((b/'binding.json').read_text())
        exe=Path(rec['identity']['configure'][4])/'dw_sim'
        assert verify(exe,rec['version'])==rec
        versions[tag]=rec
        for path in sorted(b.glob('*/config.json')):
            folder=path.parent
            assert path.read_bytes()==(root/'G01'/folder.name/'config.json').read_bytes()
            log=json.loads(gzip.open(folder/'manifest.json.gz').read())
            assert log['build_identity']==rec['identity']
            d=read(folder/'ticks0.csv.gz')
            assert np.all(d['diag_revision']==(3 if tag=='Batch01' else 2))
            if tag=='Batch01':
                check_masks(d)
            paired.append(summarize(folder,tag,rec['A_sha256']))
        t0=3262000 if tag=='Batch01' else 3538000
        decomposition(b,[t0-60000,t0+80000],t0)
        replay(b,b/'attitude_BASELINE_500/sent.csv','BASELINE',125,None)
        replay(b,b/'attitude_BASELINE_500/sent.csv','BASELINE',500,None)
        phase(b,exe,['BASELINE'],range(0,1000,125))
    table(root/'paired.csv',paired)
    results=[]
    for tag in versions:
        folder=root/tag/'phase'
        for offset in range(0,1000,125):
            stem='BASELINE_125_'+str(offset)
            source=root/'G01/phase'/(stem+'.imu')
            p=subprocess.run([folder/'eskf_stream'],input=source.read_text(),text=True,capture_output=True,check=True)
            (folder/('frozen_G01_'+stem+'.csv')).write_text(p.stdout)
            expected=np.loadtxt(source.with_suffix('.csv'),skiprows=1,delimiter=',')
            current=np.loadtxt(io.StringIO(p.stdout),skiprows=1,delimiter=',')
            np.testing.assert_array_equal(current[:,0],expected[:,0])
            error=angle(expected[:,16:20],current[:,1:5])
            results.append(dict(version=tag,offset=offset,source=sha(source),at174=error[174],peak=error.max()))
    table(root/'frozen_phase.csv',results)
    contact_tests(root)
    reg=read(root/'headless/near_BASELINE_500/ticks0.csv.gz')
    raw=read(new/'near_BASELINE_500/ticks0.csv.gz')
    assert len(reg['tick'])==2500
    fields=[]
    for k in reg:
        if k in ['control_us','physics_us','wall_s','sample_us'] or k.startswith('profile_'):continue
        np.testing.assert_array_equal(raw[k],reg[k])
        fields.append(k)
    assert len(paired)==48
    save(root/'checks.json',dict(closed=len(paired),identical=len(fields),ticks=2500,
        source_times=True,rate_flags=True,kf_consumption=True,phase_pairs=8))

def check_masks(d):
    np.testing.assert_array_equal(d['tick'],d['diag_tick'])
    np.testing.assert_array_equal(d['epoch'],d['diag_epoch'])
    np.testing.assert_allclose(d['diag_us'],d['t']*1e6,atol=1e-6)
    a=d.copy()
    mask_diagnostics(a)
    ok=np.isfinite(a['observations'])
    count=sum(a[l+'_kf_consumed'] for l in LEGS)
    np.testing.assert_array_equal(count[ok],a['observations'][ok])
    np.testing.assert_array_equal(np.isfinite(a['kf_innovation0']),ok&(a['observations']>0))
    assert not np.isfinite(a['nis'][d['eskf_nis_valid']==0]).any()
    for l in LEGS:
        k=l+'_'
        u=a[k+'rate_uncertain']
        use=np.isfinite(u)
        np.testing.assert_array_equal(u[use],(d[k+'static_sources'][use].astype(int)&8)!=0)
        assert np.isnan(a[k+'static'][u==1]).all() and np.isnan(a[k+'static_confidence'][u==1]).all()
        assert np.all(d[k+'static_ok'][u==1]==0)
        fresh=(a[k+'kf_consumed']==1)
        stamp=a[k+'kf_observed_us'][fresh]
        assert np.all(np.diff(stamp)>0)
        assert np.all(stamp<=a['diag_us'][fresh])
        assert np.all(np.isnan(u[(d['valid_stages'].astype(int)&4)==0]))
        assert not np.any((a[k+'recovery_candidate']==1)&(a[k+'static']==1))

def contact_tests(root):
    dst=root/'observability';dst.mkdir()
    drivers={}
    for tag in ['G01','Batch01']:
        path=dst/tag;path.mkdir()
        drivers[tag]=stream(root/tag,path)
    rows=[]
    for owner in drivers:
        for case in ['push','near','rr']:
            src=root/owner/(case+'_BASELINE_500')
            folder=dst/(owner+'_'+case);folder.mkdir()
            d,labels=export(src,folder)
            with gzip.open(folder/'observations.csv.gz','rt') as f:obs=f.read()
            # An offline run always consumes captured ESKF states from owner.
            for version,exe in drivers.items():
                p=subprocess.run([exe,exe.parent],input=obs,capture_output=True,text=True,check=True)
                a=np.loadtxt(io.StringIO(p.stdout),delimiter=',')
                fields=['us','valid_stages']+[l+'_'+k for l in LEGS for k in ('ok','static','confidence','sources')]+['kf_v'+s for s in 'xyz']
                pack(folder/(version+'.csv.gz'),dict(zip(fields,a.T)))
                np.testing.assert_array_equal(a[:,0],d['tick']*2000)
                if version==owner:
                    np.testing.assert_array_equal(a[:,1],d['valid_stages'])
                    for l,leg in enumerate(LEGS):
                        used=(d['valid_stages'].astype(int)&4)!=0
                        np.testing.assert_array_equal(a[used,2+l*4],d[leg+'_static_ok'][used])
                        np.testing.assert_array_equal(a[used,5+l*4],d[leg+'_static_sources'][used])
                        good=used&np.isfinite(d[leg+'_static'])
                        np.testing.assert_array_equal(a[good,3+l*4],d[leg+'_static'][good])
                groups={'push':[(3200000,3400000,'sliding')],'near':[(3200000,5000000,'still')],
                        'rr':[(3538000,3540000,'rr'),(3262000,3264000,'rr')]}[case]
                for start,end,label in groups:
                    r=dict(owner=owner,consumer=version,case=case,start=start,end=end,label=label,
                           yes=0,no=0,uncertain=0,invalid=0,skipped=0)
                    for point in labels:
                        if not start<=point['us']<end:continue
                        if label=='rr':
                            if point['leg']!='rr':continue
                        elif label not in point['tags'].split('|'):continue
                        i=point['us']//2000;l=LEGS.index(point['leg'])
                        ok,value,conf,sources=a[i,2+4*l:6+4*l]
                        r['skipped' if not int(a[i,1])&4 else
                          ('uncertain' if int(sources)&8 else 'invalid') if not ok else 'yes' if value else 'no']+=1
                    rows.append(r)
    table(dst/'counts.csv',rows)
    for owner,t in [('G01',3538000),('Batch01',3262000)]:
        d=read(dst/(owner+'_rr/Batch01.csv.gz'))
        j=t//2000
        assert d['rr_ok'][j]==0 and int(d['rr_sources'][j])&8
    # Audit the projected rate discrepancy at the *actual new* event.
    f=root/'Batch01/rr_BASELINE_500'
    d=read(f/'ticks0.csv.gz',True)
    pose=Plant(json.loads((f/'config.json').read_text()))
    j=1631
    for l in range(4):
        v=lambda suffix:np.array([d[k+suffix][j] for k in AXES[3*l:3*l+3]])
        pose.d.qpos[pose.q[l]]=E@v('_q')
        mj.mj_forward(pose.m,pose.d)
        jac=np.empty((3,pose.m.nv))
        mj.mj_jacSite(pose.m,pose.d,jac,None,pose.tip[l])
        projected=norm(jac[:,pose.v[l]]@E@v('_rate_error'))
        assert bool(projected>.15)==bool(d[LEGS[l]+'_rate_uncertain'][j])
        if l==1:save(dst/'rr_rate.json',dict(us=j*2000,endpoint_minus_secant=v('_rate_error').tolist(),
                                  projected_mps=projected,source=int(d['rr_static_sources'][j])))
if __name__=='__main__':validate(Path(sys.argv[1]).resolve())
