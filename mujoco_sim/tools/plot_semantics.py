"""Validity of controller diagnostics. Raw arrays on disk are never changed."""
import numpy as np
GROUPS={
 8:set('height_est observations reacquiring'.split()),
 16:set('accepted_vx accepted_yaw accepted_h transfer recovery retries explore_candidate explore_verified explore_mode explore_evidence'.split()),
 32:set('hz duty clearance'.split()),
 64:set('qp gap violation sweeps support_ratio support_outage torque_usage'.split()),
}
def stage_bit(key):
    if key.endswith(('_rate_uncertain','_recovery_candidate','_rate_error','_previous_q',
                     '_rate_from_us','_joint_stamp_us')):return 4
    if key.endswith(('_kf_consumed','_kf_observed_us','_anchor_us')):return 8
    for bit,keys in GROUPS.items():
        if key in keys:return bit
    if key.startswith(('est_pos_','est_vel_','kf','covariance')):return 8
    if key.startswith(('desired','allocated','error')):return 64
    if key.endswith(('_ref','_speed_ref')) and key not in ('vx_ref','height_ref','yaw_ref'):return 64
    if '_goal_' in key or key.endswith(('_phase','_weight')):return 32
    if '_force_' in key:return 64
    if '_fk_' in key and '_true_' not in key:return 2
    if '_estimated_foot_' in key:return 8
    if '_kinematic_relative_' in key or '_static_velocity_used_' in key or '_contact_base_velocity_' in key:return 4
    if key.endswith('_normal'):return 4
    if '_ik_' in key:return 64
    if key.startswith('rise_'):return 16
    if key.startswith('guard_'):return 32
    if key=='stage':return 16
    return 0

def mask_diagnostics(d):
    # A rejected observation may have exited before NIS was computed.
    if 'eskf_attempt' in d:
        attempt=(d['eskf_attempt']!=0)&(d['eskf_correction_us']==d['imu_us'])&(d['imu_ok']!=0)
        for key,valid in [('innovation',d['eskf_innovation_valid']),('nis',d['eskf_nis_valid']),
                          ('eskf_r_scale',d['eskf_nis_valid']),('update',attempt)]:
            d[key]=np.where(attempt&(valid!=0),d[key],np.nan)
    if 'torque_valid' not in d:return
    t=d['t']*1e6
    current=(d.get('diag_tick',d['tick'])==d['tick'])&(d.get('diag_epoch',d['epoch'])==d['epoch'])&(np.abs(d.get('diag_us',t)-t)<.5)
    stages=d.get('valid_stages',np.where(d['torque_valid']!=0,126,0)).astype(int)
    active=d.get('stage',np.ones(len(t)))!=0
    # Completion masks, not torque_valid, decide each current diagnostic.
    # Compute all masks before replacing any value used by another predicate.
    masks={}
    for key in d:
        bit=stage_bit(key)
        if bit:
            valid=current&active&((stages&bit)!=0)
            if key.startswith('kf_innovation') and 'observations' in d:
                valid &= d['observations']>0
                if 'kf_innovation_us' in d:
                    valid &= (d['kf_innovation_us']<=t+.5)&(t-d['kf_innovation_us']<=d['core_motor_window']+.5)
            if key.endswith('_rate_uncertain'):
                # This is reason bit 8 even when the estimate itself is invalid.
                leg=key.split('_')[0]
                stamp=d[leg+'_static_us']
                valid &= (d['diag_revision']==3)&(stamp<=t+.5)&(t-stamp<=d['core_motor_window']+.5)
            if key.startswith('guard_'):
                valid &= d.get('guard_diag_valid',np.zeros(len(t)))!=0
                if key in ('guard_distance','guard_arm'):valid &= d.get('guard_geometry_valid',np.zeros(len(t)))!=0
            if key.startswith('rise_'):valid &= d.get('rise_diag_valid',np.zeros(len(t)))!=0
            if key.endswith(('_ref','_speed_ref')) and key not in ('vx_ref','height_ref','yaw_ref'):
                valid &= d.get('joint_ref_valid',d['torque_valid'])!=0
            if '_ik_' in key:
                leg=key.split('_')[0]
                valid &= d.get(leg+'_phase',np.zeros(len(t)))!=0
            if key.startswith('explore_'):
                # The public ABI has no per-field tag and the runtime enable bit
                # is not a schema1/2/3 timeline field. Keep raw, display N/A.
                valid &= False
            masks[key]=valid
    for leg in ('fr','rr','rl','fl'):
        for kind in ('touch','load','static'):
            k=leg+'_'+kind
            valid=current&active&((stages&4)!=0)&(d[k+'_ok']!=0)&(t+.5>=d[k+'_us'])&(t-d[k+'_us']<=d.get('core_motor_window',20000)+.5)
            masks[k]=masks[k+'_confidence']=valid
    for k,mask in masks.items():d[k]=np.where(mask,d[k],np.nan)
