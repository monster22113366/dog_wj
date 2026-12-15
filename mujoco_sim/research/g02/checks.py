"""Fail on provenance, clock, reference point, phase or data-boundary regressions."""
from closed import *
from replay import load_tau

def repeat(out,binary):
    ref=out/'near_BASELINE_500'
    dest=out/'repeat'
    dest.mkdir()
    second=closed(binary,dest,'near','BASELINE',500)
    a,b=[read(d/'ticks0.csv.gz') for d in (ref,second)]
    assert len(a['tick'])==2500
    excluded={'control_us','physics_us','wall_s','sample_us'}
    matched=[]
    for k in a:
        if k in excluded or k.startswith('profile_'):continue
        np.testing.assert_array_equal(a[k],b[k])
        matched.append(k)
    for k in ['imu0','contacts_ticks0','constraints0']:
        assert gzip.open(ref/(k+'.csv.gz')).read()==gzip.open(second/(k+'.csv.gz')).read()
    save(dest/'result.json',dict(identical_fields=matched,ticks=2500,imu_contact_constraints_equal=True))

def test(out,binary):
    ledger={}
    masses=list(csv.DictReader((out/'local/inertia.csv').open()))
    spectra=list(csv.DictReader((out/'local/poles.csv').open()))
    assert len(masses)==576 and len(spectra)==288
    key=next(x for x in spectra if [x[k] for k in ['profile','pose','dt_us','initial_contact','probe']]==['BASELINE','low','500','0','PD'])
    assert -13.1<float(key['real'])<-12.9
    ledger['local_rows']=len(masses)
    ledger['dominant']=float(key['real'])
    _,tau=load_tau(out/'attitude_BASELINE_500/sent.csv')
    raw=read(out/'attitude_BASELINE_500/imu0.csv.gz')
    for profile in PROFILES:
        for dt in STEPS:
            with np.load(out/f'replay_attitude_BASELINE_500_{profile}_{dt}/trace.npz') as z:
                np.testing.assert_array_equal(z['us'],np.arange(0,620000,dt))
                np.testing.assert_array_equal(z['ctrl'],tau[z['us']//2000])
                np.testing.assert_allclose(z['eq_impulse'],z['eq_force']*dt*1e-6,atol=1e-14)
                np.testing.assert_allclose(np.einsum('ijk,ik->ij',z['eq_J'],z['v']),z['eq_vel'].reshape(-1,12),atol=1e-10)
                assert z['iterations'].max()<100
                if profile=='BASELINE' and dt==500:
                    delta=abs(z['specific'][::2]-vec(raw,'capture_specific_S_ideal_')).max()
                    assert delta<1e-8
                    ledger['matched_specific_max']=delta
                if dt==125:
                    for offset in range(0,1000,125):
                        path=out/f'phase/{profile}_125_{offset}.imu'
                        inputs=np.loadtxt(path)
                        np.testing.assert_array_equal(inputs[:,0],np.arange(offset,620000,1000))
                        np.testing.assert_array_equal(inputs[:,4:],z['specific'][offset//125::8].astype('f'))
    for name in ['off','low','near','rr']:
        d=read(out/f'{name}_BASELINE_500/ticks0.csv.gz',True)
        if name=='off':assert np.all(d['fr_knee_motor_sent']==0)
        if name=='low':
            assert np.flatnonzero(d['contacts'])[0]==21
            assert np.flatnonzero(abs(d['fr_knee_motor_sent'])>=19.999)[0]==17
            assert np.sign(d['fr_knee_motor_dq'][13:19]).tolist()==[-1,1,-1,1,-1,1]
        if name=='near':assert sum(d['stage']==2)==997 and max(d['health'])<2
        if name=='rr':assert d['rr_static'][1769]==0 and d['rr_load'][1769]==1
    witness=next(csv.DictReader((out/'rr_witness.csv').open()))
    for k,x in dict(true_speed=.009179,estimated_speed=.869063,max_slip=.007783,fz_N=71.933288,tree_sub_speed=.031629).items():
        assert abs(float(witness[k])-x)<1e-5
    for f in sorted((out/'dataset').glob('*/observations.csv.gz')):
        d=read(f)
        assert len(d)==74 and not any(s in k for k in d for s in ['true','grf','slip','contact','constraint','passive','pos_','quat','static'])
    assert len(list((out/'dataset').glob('*/observations.csv.gz')))==4
    assert len(list(csv.DictReader((out/'dataset/examples.csv').open())))==7
    assert len(list((out/'candidates').glob('*/binding.json')))==5
    assert json.loads((out/'repeat/result.json').read_text())['ticks']==2500
    ledger.update(replays=8,phases=16,full_repeat=2500,contact_sets=4,verified_rr=True,all_passed=True)
    from replay import replay
    from tempfile import TemporaryDirectory
    # Cross-build contamination and a changed torque source must be rejected.
    with TemporaryDirectory(dir=ROOT/'results') as tmp:
        path=Path(tmp)
        for k in ['sent.csv','sent.json']:
            (path/k).write_bytes((out/'attitude_BASELINE_500'/k).read_bytes())
        with (path/'sent.csv').open('ab') as f:f.write(b'\n')
        try:load_tau(path/'sent.csv')
        except AssertionError:pass
        else:raise AssertionError('altered torque stream accepted')
    try:verify(binary,'0'*64)
    except AssertionError:pass
    else:raise AssertionError('wrong A accepted')
    for tag in ['G01','A01','A02','A03','A04','all']:
        b=out if tag=='G01' else out/'candidates'/tag
        info=json.loads((b/'binding.json').read_text())
        verify(Path(info['identity']['configure'][4])/'dw_sim',info['version'])
        if tag!='G01':
            assert sha(b/'dw_sim')==info['identity']['binaries']['dw_sim']
        for short in ['low','mid']:
            for profile in PROFILES:
                a=read(b/f'{short}_{profile}_500/ticks0.csv.gz')
                u=read(b/f'{short}Long_{profile}_500/ticks0.csv.gz')
                for k in ['pos_z','fr_knee_motor_sent','health','valid_stages']:
                    np.testing.assert_array_equal(a[k],u[k][:len(a[k])])
    assert (out/'report.md').exists() and len(list((out/'plots').glob('*.png')))==5
    weighted=json.loads((out/'matched/weighted.json').read_text())
    assert weighted['n']>0 and 0<weighted['yes']['all']<weighted['n']
    assert len(list(csv.DictReader((out/'matched/phase.csv').open())))==48
    assert len(list(csv.DictReader((out/'closed.csv').open())))==134
    ledger.update(negative_id_and_torque=True,closed=134,matched_phase_runs=48,loaded_axes=24)
    save(out/'assertions.json',ledger)
