"""Offline sagittal sweep. Run with Python on Windows, gcc on PATH."""
import ctypes as ct
import csv, subprocess, tempfile
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

P=Path(__file__).resolve().parent
A=P.parents[1]/'algorithm'
tmp=tempfile.TemporaryDirectory()
dll=Path(tmp.name)/'model.dll'
subprocess.run(['gcc','-shared','-O2','-Wall','-I',str(A),str(P/'bridge.c'),
                str(A/'rm26_leg_model.c'),str(A/'rm26_leg_parameters.c'),'-o',str(dll)],check=True)
lib=ct.CDLL(str(dll))
lib.sample.argtypes=[ct.c_int,ct.c_double,ct.c_double,ct.POINTER(ct.c_double)]
from _ctypes import FreeLibrary
sin,cos=np.sin,np.cos
R=65.
# O E K B A C D W
links=np.array([[0,2],[0,3],[3,4],[4,1],[1,5],[5,6],[6,2],[2,7]])
with (P.parents[2]/'仿真参数'/'总装各部分质量与主惯量.csv').open(encoding='utf-8-sig') as f:
    parts=list(csv.DictReader(f))
hip_y=float(next(r for r in parts if '22t链轮.1短连杆-1' in r['对象路径'] and r['层级']=='2')['质心Y mm'])
body=np.array([[float(r['质心Z mm']),float(r['质心Y mm'])-hip_y] for r in parts
               if r['层级']=='2' and r['对象路径'].startswith('底盘0.1')])
print('CAD kg',parts[0]['质量 kg'],'hip_y',hip_y,'body points',len(body))
def terrain(pt,h):
    x,y=pt[...,0],pt[...,1]
    a,b=-x,y-h
    return np.minimum(y,np.hypot(np.maximum(a,0),np.maximum(b,0))+np.minimum(np.maximum(a,b),0))

def run(h,case,deg=35,gx=238,gd=56,gr=20,n=181,start=350,end=200):
    # Tilt the body while keeping wheels on lower ground until guide touches.
    # Then let the guide translate on the upper plane (prescribed, not driven).
    t=np.linspace(0,1,n)
    p=np.deg2rad(deg)
    z=h+gr+gx*sin(p)+gd*cos(p)
    a=np.arccos((z-R)/start)
    assert 0<a<1.4
    hold=case=='fixed'
    end=110 if case=='long' else end
    phases=[('lean',a*t,p*t,start+0*t),
            ('swing',a+(1.4-a)*t,p+0*t,start+0*t),
            ('pull',1.4+0*t,p+0*t,start+(end-start)*t)]
    if case=='roll':
        phases.append(('land',1.4+(np.arccos((z-h-R)/end)-1.4)*t,p+0*t,end+0*t))
    seeds=[(ct.c_double*22)(-.433166,-1.482224),(ct.c_double*22)(1.701571,-.453002)]
    rows=[]; frames=[]
    for name,angles,pitches,lengths in phases:
        for i,(theta,pitch,L) in enumerate(zip(angles,pitches,lengths)):
            if rows and i==0: continue
            hx=-R+(0 if hold else (start*sin(theta) if name in ('lean','swing') else start*sin(1.4)))
            if case=='pin' and name!='lean':
                hx=-R+start*sin(a)
            hz=R+start*cos(theta) if name=='lean' else z
            rot=np.array([[cos(pitch),-sin(pitch)],[sin(pitch),cos(pitch)]])
            guide=np.array([gx,-gd])@rot+[hx,hz]
            parts_gap=terrain(body@rot+[hx,hz],h).min()
            coords=[]; qs=[]; sv=[]; errs=[]
            for right,v in enumerate(seeds):
                sign=1 if right else -1
                phi=-np.pi/2+sign*(pitch-theta)
                rc=lib.sample(right,L,phi,v)
                if rc: raise ValueError((name,i,right,rc))
                qs.extend(v[:2])
                sv.append(np.linalg.svd(np.array(v[2:6]).reshape(2,2),compute_uv=False)[-1])
                xy=np.array(v[6:]).reshape(-1,2)*[sign,1]@rot+[hx,hz]
                coords.append(xy)
                errs.append(np.linalg.norm(xy[-1]-[hx-L*sin(theta),hz-L*cos(theta)]))
            nodes=np.array(coords)
            w=nodes[0,-1]
            q=np.array(qs)
            pol=(q-[-.433166,-1.482224,1.701571,-.453002])*[1,1,-1,-1]
            rows.append([name,i,np.rad2deg(theta),np.rad2deg(pitch),L,hx,hz,*w,
                         terrain(w,h)-R,terrain(guide,h)-gr,parts_gap,*q,*pol,min(sv),max(errs)])
            frames.append(nodes)
    nodes=np.array(frames)
    assert max(r[-1] for r in rows)<.01
    assert np.max(np.abs(np.diff(np.array([r[12:16] for r in rows]),axis=0)))<.1
    # Spatial sampling at <= 1 mm along every bar, same terrain both sides.
    gaps=np.full((len(rows),len(links)),np.inf)
    for j,(u,v) in enumerate(links):
        d=nodes[:,:,v]-nodes[:,:,u]
        samples=np.linspace(0,1,228)
        gaps[:,j]=terrain(nodes[:,:,u,None,:]+d[:,:,None,:]*samples[:,None],h).min(axis=(1,2))
    for row,g in zip(rows,gaps): row.extend(g)
    # Projected wheel-to-bar separation (exclude bars sharing the knee for KW).
    u=nodes[:,:,links[:-1,0]]
    vec=nodes[:,:,links[:-1,1]]-u
    rel=nodes[:,:,7:8]-u
    frac=np.clip((rel*vec).sum(-1)/(vec*vec).sum(-1),0,1)
    gap=np.linalg.norm(rel-vec*frac[...,None],axis=-1)-R
    if case=='long':
        print('wheel vs OK OB BA AE EC CD DK',gap.min(axis=(0,1)).round(2))
    for row,value in zip(rows,gap.min(axis=(1,2))): row.append(value)
    return rows,nodes

header='stage i theta_deg nose_down_deg L hip_x hip_z wheel_x wheel_z wheel_gap guide_gap body_point_gap raw004 raw003 raw002 raw001 policy004 policy003 policy002 policy001 sigma_min_m_rad fk_error_mm OK OB BA AE EC CD DK KW tire_bar_projected'.split()
def summary(rows):
    b=np.array([r[2:] for r in rows])
    print('end wheel',b[-1,5:7].round(2),'min gaps wheel/guide/body',b[:,7:10].min(0).round(2),
          'bars',b[:,20:].min(0).round(1),'sv',round(b[:,18].min(),4))
    print('q range',b[:,10:18].min(0).round(3),b[:,10:18].max(0).round(3))
    for k,r in enumerate(rows):
        if k==0 or k==len(rows)-1 or rows[k+1][0]!=r[0]:
            print(r[0],np.round(r[2:9],1))
if __name__=='__main__':
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    for j,h in enumerate([150,200]):
        for case in ('fixed','pin','roll','long'):
            rows,nodes=run(h,case)
            print(h,case)
            summary(rows)
            with (P/f'{h}_{case}.csv').open('w',newline='') as f:
                writer=csv.writer(f);writer.writerow(header);writer.writerows(rows)
            if case in ('long','pin'): continue
            ax=axes[j,int(case=='roll')]
            ax.fill_between([-500,0,0,550],[-1,-1,h,h],-40,color='#cbd5e1')
            ax.plot(*nodes[:,0,-1].T,color='#db5429',lw=2.8,label='Wheel centre')
            ax.plot(*nodes[:,0,0].T,color='#008575',ls='--',label='Hip')
            for k in range(0,len(rows),180):
                color=['#64748b','#8c86c1','#4077be','#008575','#163454'][k//180]
                for u,v in links: ax.plot(*nodes[k,0,[u,v]].T,color=color,lw=1.2)
                ax.add_patch(plt.Circle(nodes[k,0,-1],R,fill=False,color=color))
            ax.set(xlim=(-500,550),ylim=(-35,480),aspect='equal',xlabel='Forward (mm)',ylabel='Height (mm)',
                   title=f'{h} mm  |  '+('Fixed hip x' if case=='fixed' else 'Prescribed forward hip motion'))
            ax.grid(alpha=.17)
            if not j: ax.legend(loc='upper right',fontsize=8)
    fig.savefig(P/'paths.png',dpi=170)
    with (P/'legacy.csv').open('w',newline='') as f:
        out=csv.writer(f)
        out.writerow(['side','command','phi','L','raw_OE','raw_OB','forward_mm','up_mm'])
        for side,seed in enumerate([(-.433166,-1.482224),(1.701571,-.453002)]):
            v=(ct.c_double*22)(*seed)
            for name,phi,length in [('down',-np.pi/2,350),('FALL_DOWN',1.57,350),
                                     ('first_turn_if_reached',2.07,350),('turn_stop_pitch0',2.97,350),
                                     ('pull_pitch0',2.97,110)]:
                assert lib.sample(side,length,phi,v)==0
                out.writerow([side,name,phi,length,v[0],v[1],(2*side-1)*v[20],v[21]])
    with (P/'sensitivity.csv').open('w',newline='') as f:
        out=csv.writer(f)
        out.writerow(['step','pitch','gx','gd','gr','hip_above_top','swing_tire_above_top',
                      'clearance_at_edge_during_pull','body_point_gap','q_abs_max','result'])
        for h in (150,200):
            for deg in (15,20,25,30,35,40,45):
                for x,d,r in [(238,56,20),(220,45,15),(255,70,25)]:
                    z=r+x*sin(np.deg2rad(deg))+d*cos(np.deg2rad(deg))
                    if h+z>=415 or z>=265 or z<=65+350*cos(1.4):
                        out.writerow([h,deg,x,d,r,z,z-65-350*cos(1.4),'','','','outside_path'])
                        continue
                    rows,_=run(h,'roll',deg,x,d,r,n=61)
                    edge=z-65-(350*sin(1.4)-R)/np.tan(1.4)
                    bg=min(b[11] for b in rows)
                    q=max(abs(k) for b in rows for k in b[16:20])
                    out.writerow([h,deg,x,d,r,z,z-65-350*cos(1.4),edge,bg,q,
                                  'collision' if min(bg,min(b[9] for b in rows))<-.01 else 'sample_clear'])
    with (P/'radius.csv').open('w',newline='') as f:
        out=csv.writer(f)
        out.writerow(['R','step','case','hip_travel','final_x','final_z','tire_bar_min','q_abs_max'])
        for R in (65.,63.5):
            for h in (150,200):
                for case in ('roll','long'):
                    rows,_=run(h,case)
                    out.writerow([R,h,case,rows[-1][5]+R,*rows[-1][7:9],min(b[-1] for b in rows),
                                  max(abs(k) for b in rows for k in b[16:20])])
    FreeLibrary(lib._handle)
    tmp.cleanup()
