"""Run using Python 3.12 with numpy scipy matplotlib python-fcl, from this directory."""
from mesh_sw import *
import simulate as s
from scipy.spatial import ConvexHull
import fcl,csv
from itertools import combinations
from math import atan2,cos,sin
s.R=63.5
def anchor(i):
    return np.array(parts[i][1][9:12])[[2,1]]*1000-[0,2.933259094]
def rot(a):
    return np.array([[cos(a),-sin(a)],[sin(a),cos(a)]])
def angle(v):return atan2(v[1],v[0])
def frame(a,b,c,d):
    m=rot(angle(d-c)-angle(b-a))
    return m,c-m@a
def apply(f,pt):return f[0]@pt+f[1]
# Dynamic lookup. References to specific instances are resolved by pattern and side.
ids=[i for i,p in enumerate(parts) if not p[3]]
def side(i):return int('右侧' in parts[i][0])
def find(k,t):
    return next(i for i in ids if side(i)==k and tag(i)==t)
keys=['大腿-1','小连杆-1','连杆-2','大连杆-1','连杆上-1','小腿-2','轮子','气弹簧-1','气弹簧行程-1','气弹簧垫块-1']
labels=['OK','OB','BA','EA','CD','KW','wheel','gas','rod','pad']
ref=[]; gas=[]
for k in (0,1):
    # Coordinates from the assembly and two per-leg CAD export reports.
    K,E,C,D=([[-184.709221,-10.368393],[-84.866399,-4.763856],[-94.289591,44.34015],[-194.132413,38.735613]] if not k else
              [[-184.853935,-7.350005],[-84.932889,-3.377029],[-93.421763,45.897092],[-193.342809,41.924117]])
    B,A,W,U,V=[anchor(find(k,t)) for t in (keys[1],keys[3],keys[5],keys[7],keys[8])]
    ref.append(np.array([[0,0],E,K,B,A,C,D,W]))
    gas.append((U,V))
def poses(k,n):
    old=ref[k]
    ff={g:frame(old[a],old[b],n[a],n[b]) for g,(a,b) in zip(labels,s.links[[0,1,2,3,5,7]])}
    u,v=gas[k]
    U,V=apply(ff['OK'],u),apply(ff['KW'],v)
    ff['wheel']=ff['KW']
    ff['pad']=ff['KW']
    ff['gas']=frame(u,v,U,V)
    ff['rod']=frame(v,u,V,U)
    for j,t in enumerate('OEKBACDW'):
        ff[t]=(np.eye(2),n[j]-old[j])
    return ff,np.linalg.norm(V-U)

def group(i):
    t=tag(i)
    if '3D_内侧动_PCB' in parts[i][0]:return 'OK'
    if t in keys:return labels[keys.index(t)]
    if '减速箱_' in parts[i][0]:return 'KW'
    if t.startswith(('MF105','法兰轴承','F695','垫片5x9')):
        return 'OEKBACDW'[np.linalg.norm(ref[side(i)]-anchor(i),axis=1).argmin()]
    if t.startswith(('外侧链轮固定','MF84','12路滑环')):return 'OK'
    return 'body'
xyz={i:load(i) for i in ids}
groups={i:group(i) for i in ids}
def hull(v):
    q=v[:,:2]
    return q[ConvexHull(q).vertices]
hulls={i:hull(x) for i,x in xyz.items()}
fixed=[i for i in ids if groups[i]=='body']
def support(p):
    return max((float(-(hulls[i]@rot(p))[:,1].min()),i) for i in fixed)
def writer(name):
    return csv.writer(open(P/name,'w',encoding='utf-8-sig',newline=''))
if __name__=='__main__':
    inventory=writer('assembly.csv')
    inventory.writerow(['id','name','group','xmin','zmin','lateral_min','xmax','zmax','lateral_max','triangles','configuration'])
    for i,v in xyz.items():inventory.writerow([i,parts[i][0],groups[i],*v.min(0),*v.max(0),len(v)//3,parts[i][4]])
for deg in (20,25,30,35):
    h,i=support(np.deg2rad(deg))
    print('support',deg,h,tag(i))
def scan(h,deg,start=320,end=210):
    p=np.deg2rad(deg)
    drop,idx=support(p)
    rows,nodes=s.run(h,'roll',deg,0,0,drop,n=91,start=start,end=end)
    w=writer(f'solid_{h}_{start}.csv')
    w.writerow(s.header+['springL','springR','min_nonwheel_moving_gap','closest','body_gap','support_x'])
    best=(999,None)
    for r,nn in zip(rows,nodes):
        pitch=np.deg2rad(r[3])
        f=[poses(k,n) for k,n in enumerate(nn)]
        motion=(rot(-pitch),np.array(r[5:7]))
        gap=[];bg=1e6
        for i in ids:
            g=groups[i]
            if g=='wheel':continue
            m,t=motion if g=='body' else f[side(i)][0][g]
            v=hulls[i]@m.T+t
            # Exact minimum height of the projected convex envelope clipped to x>=0.
            x,y=v.T
            z=y.min()
            if x.max()>=0:
                z=min(z,y[x>=0].min()-h)
                if x.min()<0:
                    j=np.flatnonzero((x>=0)!=(np.roll(x,1)>=0))
                    z=min(z,(y[j]-x[j]*(y[j]-y[j-1])/(x[j]-x[j-1])).min()-h)
            if g=='body':bg=min(bg,z)
            else:gap.append((z,i))
        z,i=min(gap)
        q=hulls[idx]@motion[0].T+motion[1]
        w.writerow(r+[f[0][1],f[1][1],z,tag(i),bg,q[q[:,1].argmin(),0]])
        best=min(best,(z,i))
    b=np.array([r[2:] for r in rows])
    print('path',h,'moving min',best[0],tag(best[1]),'raw min/max',b[:,10:14].min(0),b[:,10:14].max(0),'policy',b[:,14:18].min(),b[:,14:18].max())
    return rows,nodes
if __name__=='__main__':
    for step in (150,200):
        scan(step,30,350,200)
        scan(step,23)
    s.FreeLibrary(s.lib._handle)
    s.tmp.cleanup()
