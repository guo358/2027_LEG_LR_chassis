from contacts import *
w=writer('bounds.csv')
w.writerow(['side','pair','clear_mm','collision_mm','clear_raw_OE','clear_raw_OB','clear_spring'])
for k in (0,1):
    main=[find(k,t) for t in keys]
    obj={i:mesh(i) for i in main}
    for a,b,lo,hi in [(0,3,112,110),(0,5,112,110),(0,3,336,338),(0,5,336,338),(0,4,348,350)]:
        i,j=main[a],main[b]
        def collision(l):
            f=pose(l,k)[0]
            for part in (i,j):obj[part].setTransform(transform(f[groups[part]]))
            return bool(fcl.collide(obj[i],obj[j],fcl.CollisionRequest(),fcl.CollisionResult()))
        assert not collision(lo) and collision(hi)
        for it in range(9):
            mid=(lo+hi)/2
            if collision(mid):hi=mid
            else:lo=mid
        v=(s.ct.c_double*22)()
        assert s.lib.sample(k,lo,-np.pi/2,v)==0
        w.writerow([k,label(i)+'/'+label(j),lo,hi,v[0],v[1],pose(lo,k)[1]])
        print(k,a,b,lo,hi)
    # Chassis vs major leg bodies. Skip intended coaxial hip hardware.
    frame_parts=[i for i in fixed if tag(i).startswith(('髋关节','dm8009','固定环下板','分离固定','PCB滑环','3D','纵铝','导轮','小装甲','链轮左侧','链轮右侧','碳管'))]
    for i in ids:
        if side(i)==k and '3D_内侧动_PCB' in parts[i][0]:
            pcb=mesh(i)
            print('PCB vs thigh reference',fcl.collide(pcb,obj[main[0]],fcl.CollisionRequest(),fcl.CollisionResult()))
    ext=[i for i in ids if side(i)==k and '减速箱_' in parts[i][0] and i not in main]
    pairs=[(i,j) for i in main+ext for j in frame_parts if min(xyz[i][:,2].max(),xyz[j][:,2].max())>max(xyz[i][:,2].min(),xyz[j][:,2].min())]
    for i in set(sum(([i,j] for i,j in pairs),[]))-set(obj):obj[i]=mesh(i)
    log=writer(f'body_check_{k}.csv')
    log.writerow(['step','frame','colliding_pairs'])
    for h in (150,200):
        rows,nodes=s.run(h,'roll',23,0,0,support(np.deg2rad(23))[0],n=91,start=320,end=210)
        seen=set()
        for idx,(r,n) in enumerate(zip(rows,nodes)):
            local=(n[k]-r[5:7])@rot(-np.deg2rad(r[3]))
            f=poses(k,local)[0]
            for i in main+ext:
                if i in obj:obj[i].setTransform(transform(f[groups[i]]))
            hits=[label(i)+'/'+label(j) for i,j in pairs if fcl.collide(obj[i],obj[j],fcl.CollisionRequest(),fcl.CollisionResult())]
            log.writerow([h,idx,'|'.join(hits)])
            seen.update(hits)
        print(k,h,len(pairs),seen)
s.FreeLibrary(s.lib._handle)
s.tmp.cleanup()
