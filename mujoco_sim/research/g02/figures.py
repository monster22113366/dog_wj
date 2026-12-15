"""All charts use masked copies, and unshifted physical time."""
from common import *
from phase import angle
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def plot(out):
    path=out/'plots'
    path.mkdir(exist_ok=True)
    plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,
        'axes.grid':True,'grid.alpha':.2,'font.size':10,'lines.linewidth':1.5,
        'axes.prop_cycle':plt.cycler(color=['#126786','#df691d','#008469','#8f4897','#262a44'])})
    def page(title,t,rows,marks,name):
        fig,axes=plt.subplots(len(rows),1,sharex=True,figsize=(11,1.95*len(rows)+.75),layout='constrained')
        axes[0].set_title(title,loc='left',fontweight='bold',pad=12)
        for i,(ylabel,series) in enumerate(rows):
            ax=axes[i]
            for label,y in series.items():ax.plot(t,y,label=label)
            for x,tag in marks:
                ax.axvline(x,c='#aa2a36',ls='--',lw=1)
                if not i:ax.annotate(tag,(x,.86),xycoords=('data','axes fraction'),ha='right',color='#aa2a36')
            ax.set_ylabel(ylabel)
            ax.legend(loc='center left',bbox_to_anchor=(1, .5),frameon=False)
            ax.set_xlim(t.min(),t.max())
        axes[-1].set_xlabel('Simulation time [ms]')
        fig.savefig(path/(name+'.png'),dpi=145)
        plt.close(fig)
    d=read(out/'low_BASELINE_500/ticks0.csv.gz',True)
    k='fr_knee_motor_'
    x=lambda s:d[k+s][:24]
    page('G01   /   Folded, FR knee   /   0.5 ms plant, 2 ms hold',d['t'][:24]*1000,[
        ('Angle [rad]',{'reference':x('ref'),'actual':x('true')}),
        ('Speed [rad/s]',{'reference':x('speed_ref'),'actual':x('vtrue')}),
        ('Torque [Nm]',{'P (pre-limit)':48*(x('ref')-x('q')),'D (pre-limit)':2*(x('speed_ref')-x('dq')),'sent':x('sent')}),
        ('Contact [N]',{'FR normal':d['fr_grf_z'][:24]})],
        [(34,'saturation'),(42,'contact')],'low')
    with gzip.open(out/'foot.csv.gz','rt') as f:
        rows=[r for r in csv.DictReader(f) if r['leg']=='rr' and 3500000<=int(r['us'])<=3560000]
    if rows:
        y=lambda key:np.array([float(r[key]) for r in rows])
        page('RR   /   First swing command and loss of Static',y('us')/1000,[
          ('Loop [mm]',{'gap':1000*norm(np.stack([y('eq_pos_'+s) for s in 'xyz'],axis=1))}),
          ('Rate [m/s]',{'loop speed':norm(np.stack([y('eq_vel_'+s) for s in 'xyz'],axis=1))}),
          ('Rate [rad/s]',{'knee passive':y('dq_knee_passive'),'ideal':y('ideal_dq_knee_passive')}),
          ('Speed [m/s]',{'Static input':y('estimated_speed'),'true tip':y('true_speed'),'contact XY max':y('max_slip'),'tree substitution':y('tree_sub_speed')}),
          ('Force [N]',{'true pad Fz':y('fz_N'),'proxy':y('normal_proxy_N')}),
          ('Evidence [1]',{'Static confidence':y('static_confidence'),'Load':y('load'),'pad contact':(y('contact_count')>0).astype(float)})],
          [(3538,'GATHER')],'rr')
    d=read(out/'attitude_BASELINE_125/ticks0.csv.gz',True)
    page('G01   /   Near stand   /   0.125 ms plant',d['t'][:108]*1000,[
        ('Specific [m/s²]',{s:d['acc_'+s][:108] for s in 'xyz'}),
        ('Error [deg]',{'ESKF vs truth':angle(vec(d,'quat','0123'),vec(d,'est','0123'))[:108]}),
        ('Error [m/s]',{s:(d['est_vel_'+s]-d['vel_'+s])[:108] for s in 'xyz'}),
        ('Error [m]',{'KF height':(d['height_est']-d['pos_z'])[:108]})],[(174,'ATTITUDE')],'attitude')
    traces={p:dict(np.load(out/f'replay_attitude_BASELINE_500_{p}_125/trace.npz')) for p in PROFILES}
    t=traces['BASELINE']['us']/1000
    page('Matched torque   /   0.125 ms plant   /   Maximum across legs',t,[
        (label,{p:scale*norm(a[k]).max(axis=1) for p,a in traces.items()})
        for label,k,scale in [('Gap [mm]','eq_pos',1000),('Loop [m/s]','eq_vel',1),('Impulse [Ns]','eq_impulse',1),('Passive Δ [m/s]','passive_delta',1)]],[],'replay')
    phase={str(n)+' µs':np.loadtxt(out/f'phase/BASELINE_125_{n}.csv',skiprows=1,delimiter=',') for n in (0,125,250,875) if (out/f'phase/BASELINE_125_{n}.csv').exists()}
    if phase:
        fig,axs=plt.subplots(2,1,figsize=(11,5),layout='constrained')
        for label,x in phase.items():
            axs[0].plot(x[:,0]/1000,norm(x[:,6:9]),label=label)
            axs[1].plot(x[:,0]/1000,x[:,20],label=label)
        for ax,xlim,unit in zip(axs,[(28,56),(0,200)],['Specific [m/s²]','Error [deg]']):
            ax.set(xlim=xlim,xlabel='Capture time [ms]',ylabel=unit)
            ax.legend(loc='center left',bbox_to_anchor=(1,.5),frameon=False)
        axs[0].set_title('BASELINE   /   Same trajectory, shifted 1 kHz sampling',loc='left',fontweight='bold')
        fig.savefig(path/'phase.png',dpi=145)
        plt.close(fig)
