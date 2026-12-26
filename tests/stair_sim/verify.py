from solid import *
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.collections import PatchCollection
def section(v,y):
    t=v.reshape(-1,3,3)
    t=t[(t[:,:,2].min(1)<y)&(t[:,:,2].max(1)>y)]
    a,b=t,np.roll(t,-1,axis=1)
    hit=(a[:,:,2]<y)!=(b[:,:,2]<y)
    u,v=a[hit],b[hit]
    return (u[:,:2]+(v[:,:2]-u[:,:2])*((y-u[:,2])/(v[:,2]-u[:,2]))[:,None]).reshape(-1,2,2)
def intersect(a,b):
    if not len(a) or not len(b):return 0
    def xs(s,z):
        p,q=s[:,0],s[:,1]
        m=(p[:,1]>z)!=(q[:,1]>z)
        p,q=p[m],q[m]
        x=np.sort(p[:,0]+(z-p[:,1])*(q[:,0]-p[:,0])/(q[:,1]-p[:,1]))
        return x.reshape(-1,2)
    area=0.
    for z in np.arange(max(a[:,:,1].min(),b[:,:,1].min())+.031,min(a[:,:,1].max(),b[:,:,1].max()),.15):
        i,j=xs(a,z),xs(b,z)
        area+=np.maximum(0,np.minimum(i[:,None,1],j[:,1])-np.maximum(i[:,None,0],j[:,0])).sum()*.15
    return area
def vv(i,ff):
    v=xyz[i].copy()
    if ff:
        m,t=ff[groups[i]]
        v[:,:2]=v[:,:2]@m.T+t
    return v
def pose(L,k):
    v=(s.ct.c_double*22)()
    assert s.lib.sample(k,L,-np.pi/2,v)==0
    return poses(k,np.array(v[6:]).reshape(8,2)*[2*k-1,1])[0]
w=writer('section.csv')
w.writerow(['part1','part2','slice_lateral_mm','L','common_area_mm2'])
for side_id,ia,ib,y in [(0,4,5,188.27),(0,5,7,188.19),(1,0,3,-195.21),(1,0,5,-195.21),(0,0,4,184.82),(1,0,4,-184.82)]:
    a,b=find(side_id,keys[ia]),find(side_id,keys[ib])
    vals=[]
    for l in (0,110,180,184,200,210,260,320,336,338,350,360):
        f=pose(l,side(a)) if l else None
        area=intersect(section(vv(a,f),y),section(vv(b,f),y))
        vals.append(round(area,3))
        w.writerow([a,b,y,l or 'CAD',area])
    print(a,b,vals)
fig,axs=plt.subplots(2,3,figsize=(14,6.5),layout='constrained')
for axrow,h in zip(axs,(150,200)):
    drop,idx=support(np.deg2rad(23))
    rows,nodes=s.run(h,'roll',23,0,0,drop,n=91,start=320,end=210)
    for ax,frame_id,title in zip(axrow,[90,180,360],['First support','End of swing','Wheel landing']):
        r=rows[frame_id]
        m=rot(-np.deg2rad(r[3]))
        f=poses(1,nodes[frame_id,1])[0]
        ax.fill_between([-300,0,0,650],[-1,-1,h,h],-30,color='#ccd9df')
        for i in fixed+[find(1,t) for t in keys]:
            g=groups[i]
            mat,vec=(m,r[5:7]) if g=='body' else f[g]
            poly=hulls[i]@mat.T+vec
            color={'body':'#8497ac','wheel':'#172d43','gas':'#ee8a26','rod':'#ee8a26'}.get(g,'#038a83')
            ax.add_patch(Polygon(poly,fc=color,alpha=.74))
        ax.plot(*nodes[:frame_id+1,1,7].T,color='#e15a28',lw=2.3)
        ax.scatter(*nodes[frame_id,1,7],s=18,color='white',zorder=6)
        ax.scatter(*r[5:7],color='#ffba39',edgecolor='k',zorder=6)
        ax.set(xlim=(-235,610),ylim=(-15,525),aspect='equal',title=f'{h} mm   /   {title}',xlabel='Forward (mm)')
        ax.grid(alpha=.15)
    axrow[0].set_ylabel('Height (mm)')
fig.suptitle('RM26    |    CAD projected envelopes    •    320 → 210 mm    •    23° nose down',fontsize=15)
fig.savefig(P/'solid_paths.png',dpi=155)
s.FreeLibrary(s.lib._handle)
s.tmp.cleanup()
