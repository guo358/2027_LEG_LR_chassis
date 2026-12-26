from solid import *
def mesh(i):
    v=xyz[i]
    model=fcl.BVHModel()
    model.beginModel(len(v)//3,len(v))
    model.addSubModel(v,np.arange(len(v),dtype=np.int32).reshape(-1,3))
    model.endModel()
    return fcl.CollisionObject(model)
def transform(f):
    m,t=f
    R=np.eye(3);R[:2,:2]=m
    return fcl.Transform(R,np.r_[t,0.])
def pose(L,k):
    v=(s.ct.c_double*22)()
    assert s.lib.sample(k,L,-np.pi/2,v)==0
    return poses(k,np.array(v[6:]).reshape(8,2)*[2*k-1,1])
def label(i):return str(i)+'_'+tag(i)
if __name__=='__main__':
    w=writer('contacts.csv')
    points=writer('local_contacts.csv')
    points.writerow(['side','L','pair','xmin','zmin','ymin','xmax','zmax','ymax'])
    w.writerow(['side','L','spring','hits','tire_EA_distance','tire_BA_distance','tire_OB_distance'])
    for k in (0,1):
        main=[find(k,t) for t in keys]
        ext=[i for i in ids if side(i)==k and '减速箱_' in parts[i][0] and i not in main]
        obj={i:mesh(i) for i in main+ext}
        pairs=[]
        for i,j in combinations(obj,2):
            if groups[i]==groups[j] or {groups[i],groups[j]} in [{'wheel','KW'},{'rod','gas'},{'pad','rod'},{'pad','KW'}]:continue
            if min(xyz[i][:,2].max(),xyz[j][:,2].max())-max(xyz[i][:,2].min(),xyz[j][:,2].min())<0:continue
            pairs.append((i,j))
        print('pairs',k,len(pairs),flush=True)
        logs={}
        for L in sorted(set(range(100,401,2))|set(range(180,191))|set(range(330,351))):
            ff,length=pose(L,k)
            tr={g:transform(p) for g,p in ff.items()}
            for i,o in obj.items():o.setTransform(tr[groups[i]])
            hits=[]
            for i,j in pairs:
                if fcl.collide(obj[i],obj[j],fcl.CollisionRequest(),fcl.CollisionResult()):
                    pair=label(i)+'/'+label(j)
                    hits.append(pair)
                    logs.setdefault(pair,[]).append(L)
                    if L in (110,184,200,210,260,320,338,350):
                        result=fcl.CollisionResult()
                        fcl.collide(obj[i],obj[j],fcl.CollisionRequest(num_max_contacts=250,enable_contact=True),result)
                        pts=np.array([c.pos for c in result.contacts])
                        if len(pts):points.writerow([k,L,pair,*pts.min(0),*pts.max(0)])
            dist=[fcl.distance(obj[main[6]],obj[main[j]],fcl.DistanceRequest(),fcl.DistanceResult()) for j in [3,2,1]] if L in (110,120,150,180,200,350) else ['']*3
            w.writerow([k,L,length,'|'.join(hits),*dist])
        for pair,ls in logs.items():print(pair,min(ls),max(ls),len(ls))
    s.FreeLibrary(s.lib._handle)
    s.tmp.cleanup()
