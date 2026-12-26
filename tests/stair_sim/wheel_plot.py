"""Plot the free wheel paths after dynamics.py."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path
P=Path(__file__).resolve().parent
fig,axes=plt.subplots(2,1,figsize=(9,8),layout='constrained')
for ax,h in zip(axes,[150,200]):
    ax.fill_between([0,100],0,h,color='#c4ccd5')
    ax.axhline(h+63.5,ls=':',color='#516278',label='Center height on upper floor')
    for name,color,label in [('probe','#c65d24','Timed continuation'),('dynamic','#1557a0','LR with guards')]:
        t=np.loadtxt(P/f'{name}_{h}_0.6.csv',delimiter=',',skiprows=1)
        x,z=t[:,9:11].T
        ax.plot(x,z,color=color,label=label,lw=2.4)
        i=z.argmax() if name=='probe' else -1
        ax.scatter(x[i],z[i],color=color)
        ax.add_patch(plt.Circle((x[i],z[i]),63.5,fill=False,color=color,alpha=.7))
        ax.annotate(f'{t[i,0]:.0f} ms',(x[i],z[i]),xytext=(6,6),textcoords='offset points',color=color)
    ax.set(xlim=(-500,100),ylim=(0,310),aspect='equal',title=f'{h} mm step, 0.6 m/s',ylabel='Left hub height (mm)',xlabel='Left hub x relative to step edge (mm)')
    ax.grid(alpha=.15)
    ax.legend(loc='upper left',fontsize=8)
fig.savefig(P/'wheel_path.png',dpi=160)
