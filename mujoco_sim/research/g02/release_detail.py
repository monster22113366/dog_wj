"""Check estimator inputs, last-sample provenance and independent slip labels."""
from phase import *
from sliding import slip
from run import run

def detail(root):
    comparisons=[]
    for owner in ['G01','Batch01']:
        b=root/owner
        path=root/'observability'/(owner+'_push')
        slip(b,obs={tag:read(path/(tag+'.csv.gz')) for tag in ['G01','Batch01']},dest=path)
        for step in STEPS:
            case=b/f'attitude_BASELINE_{step}'
            r=read(case/'imu0.csv.gz')
            t=r['capture_us']
            assert np.array_equal(t,np.arange(0,620000,1000))
            imu=np.column_stack([t,vec(r,'gyro_S_'),vec(r,'specific_S_')])
            q=vec(r,'capture_q_WB_','wxyz')
            source=b/'phase'/f'closed_{step}.imu'
            np.savetxt(source,imu,fmt='%.17g')
            for consumer in ['G01','Batch01']:
                exe=root/consumer/'phase/eskf_stream'
                p=subprocess.run([exe],input=source.read_text(),text=True,capture_output=True,check=True)
                (root/consumer/'phase'/f'from_{owner}_{step}.csv').write_text(p.stdout)
                est=np.loadtxt(io.StringIO(p.stdout),skiprows=1,delimiter=',')
                np.testing.assert_array_equal(est[:,0],t)
                if owner==consumer:
                    np.testing.assert_allclose(est[:,1:5],vec(r,'post_','wxyz'),atol=1e-7,rtol=0)
                comparisons.append(dict(source=owner,consumer=consumer,step=step,input_sha=sha(source),
                    true_tilt=tilt(q)[174],est_tilt=tilt(est[:,1:5])[174],
                    angle_error=angle(q,est[:,1:5])[174],update=est[174,5]))
    table(root/'captured.csv',comparisons)
    # Duplicate acquisition timestamp and delayed samples, without touching the producer.
    meta=json.loads((root/'Batch01/binding.json').read_text())
    binary=Path(meta['identity']['configure'][4])/'dw_sim'
    verify(binary,meta['version'])
    trial=run(binary,dict(duration=.22,motor_us=4000,imu_delay=1000,
            commands=[[20000,1,0,.36,0,0],[190000,1,0,.36,0,1]]),frozen=True)
    d={}
    with (trial/'ticks0.csv').open() as f:
        d=dict(zip(f.readline().strip().split(','),np.loadtxt(f,delimiter=',').T))
    mask_diagnostics(d)
    repeat=(np.diff(d['motor_us'],prepend=-1)==0)&np.isfinite(d['observations'])
    assert repeat.any() and np.all(d['observations'][repeat]==0)
    assert np.isnan(d['kf_innovation0'][repeat]).all()
    assert np.isnan(d['rr_rate_uncertain'][95:]).all()
    assert np.all(d['eskf_correction_us'][10:]==d['diag_us'][10:]-1000)
    folder=root/'delayed'
    folder.mkdir()
    for p in trial.glob('*'):
        with gzip.open(folder/(p.name+'.gz'),'wb') as g:g.write(p.read_bytes())
    save(folder/'result.json',dict(duplicate_motor_ticks=int(sum(repeat)),imu_age_us=1000,
                                   stop_us=190000,stale_suppressed=True))
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(4,1,sharex=True,figsize=(11,8),layout='constrained')
    for owner,center in [('G01',3538000),('Batch01',3262000)]:
        d=read(root/owner/'rr_BASELINE_500/ticks0.csv.gz',True)
        x=d['tick']*2-center/1000
        v=norm(vec(d,'rr_static_velocity_used_W_'));tip=norm(vec(d,'rr_fk_true_velocity_W_'))
        sel=(x>=-16)&(x<=18)
        for ax,y in zip(axs,[v,tip,d['rr_grf_z'],d['rr_static']]):
            ax.plot(x[sel],y[sel],'.-',label=owner)
        if owner=='Batch01':
            ids=sel&(d['rr_rate_uncertain']==1)
            axs[3].scatter(x[ids],np.ones(ids.sum())*.5,c='red',marker='x',s=80,label='unknown (marker only)')
    for ax,title in zip(axs,['Static input [m/s]','Tip speed [m/s]','Pad Fz [N]','Static [0/1]']):
        ax.set_ylabel(title);ax.legend(loc='center left',bbox_to_anchor=(1,.5));ax.grid(alpha=.2)
    axs[3].set_yticks([0,1]);axs[3].set_xlabel('Time relative to first GATHER [ms]')
    axs[0].set_title('RR   /   Event aligned   /   G01 at 3.538 s, Batch01 at 3.262 s',loc='left')
    fig.savefig(root/'rr_events.png',dpi=145)
    plt.close(fig)

if __name__=='__main__':detail(Path(sys.argv[1]).resolve())
