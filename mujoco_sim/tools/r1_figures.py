import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/r1mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np,json,csv
from derive import root
E=root/'docs/CLASS_CTRL/G01_B_R1/evidence'
r=json.loads((E/'numerical.json').read_text())
f,ax=plt.subplots(1,2,figsize=(11,4),layout='constrained')
for mode in ['zero','pulse','load','replay']:
 rows=[v for v in r['runs'].values() if v['mode']==mode][:4]
 ax[0].plot([v['dt']*1e3 for v in rows],[max(v['peak'])*1e3 for v in rows],'-o',label=mode)
ax[0].set(xlabel='Physics timestep [ms]',ylabel='Peak 3D closure [mm]');ax[0].legend();ax[0].grid(alpha=.2)
for dt in [1000,500,250,125]:
 a=np.genfromtxt(E/f'imu-{dt}.csv',delimiter=',',names=True)
 def tilt(prefix):return np.degrees(np.arccos(np.clip(1-2*(a[prefix+'x']**2+a[prefix+'y']**2),-1,1)))
 ax[1].plot(a['sampled_us']*1e-6,tilt('post_'),label=f'ESKF {dt} us')
 ax[1].plot(a['sampled_us']*1e-6,tilt('true_'),'--',alpha=.5,label=f'Truth {dt} us')
ax[1].set(xlabel='Sample time [s]',ylabel='Tilt [deg]',xlim=(.14,.19));ax[1].legend(fontsize=7,ncols=2);ax[1].grid(alpha=.2)
f.savefig(E/'numerical.png',dpi=150)
