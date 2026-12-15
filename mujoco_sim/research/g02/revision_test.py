"""Check published revision 3 diagnostics without changing any raw data."""
from common import *

def validate(release):
    mid=read(release/'Batch01/midLong_RIGID_REFERENCE_500/ticks0.csv.gz')
    check=mid.copy()
    mask_diagnostics(check)
    ids=np.where(check['reacquiring']==9)[0]
    np.testing.assert_array_equal(ids,[161,162,163])
    for l in ['fr','fl']:
        assert np.all(check[l+'_recovery_candidate'][ids]==1)
        assert np.all(check[l+'_kf_consumed'][ids]==1)
        assert np.all(check[l+'_static'][ids]==0)
        assert np.all(check[l+'_anchor_us'][ids]<mid['diag_us'][ids])
    for k in ['diag_epoch','diag_tick','diag_us']:
        changed=mid.copy()
        changed[k]=mid[k]+1
        mask_diagnostics(changed)
        for field in ['kf_innovation1','fr_recovery_candidate','fr_kf_consumed',
                      'fr_rate_uncertain','fr_hip_rate_error','fr_anchor_us']:
            assert np.isnan(changed[field]).all()
    low=read(release/'Batch01/lowLong_BASELINE_500/ticks0.csv.gz',True)
    assert low['valid_stages'][819]==14 and low['observations'][819]==1
    assert np.isfinite(low['kf_innovation0'][819]) and np.isnan(low['transfer'][819])
    assert np.isnan(low['fr_knee_motor_ref'][819]) and not low['torque_valid'][819]
    rr=read(release/'Batch01/rr_BASELINE_500/ticks0.csv.gz',True)
    assert rr['rr_rate_uncertain'][1631]==1
    assert np.isnan(rr['rr_static'][1631]) and np.isnan(rr['kf_innovation0'][1631])
    assert rr['rr_static'][1632]==0 and rr['rr_rate_uncertain'][1632]==0
    for leg in LEGS:
        for key in JOINTS[:3]:
            f=leg+'_'+key+'_'
            valid=np.isfinite(rr[f+'rate_error'])
            j=np.where(valid)[0]
            prior=rr[f+'rate_from_us'][j].astype(int)//2000
            dt=(rr[f+'joint_stamp_us'][j]-rr[f+'rate_from_us'][j]).astype('f')
            q=rr[f+'q'].astype('f')
            expected=rr[f+'dq'][j].astype('f')-(q[j]-q[prior])*np.float32(1e6)/dt
            np.testing.assert_allclose(rr[f+'rate_error'][j],expected,atol=1e-6,rtol=0)
    print('PASS revision 3: 12 angular rate histories, recovery, stale source, fault, uncertainty')
if __name__=='__main__':validate(Path(sys.argv[1]))
