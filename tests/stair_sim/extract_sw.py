import sys, json, array, pathlib, pythoncom, win32com.client as com
root=pathlib.Path('D:/soidworks_project/底盘装配短连杆')
sys.path.append(str(root/'solidworks-automation/examples/verified'))
import sldworks_gen as sw
out=pathlib.Path(__file__).parent/'mesh_local'
out.mkdir(exist_ok=True)
app=com.DispatchEx('SldWorks.Application')
if app.GetDocumentCount!=0: raise RuntimeError('Not isolated')
err,warn=[com.VARIANT(pythoncom.VT_BYREF|pythoncom.VT_I4,0) for _ in range(2)]
try:
    doc=app.OpenDoc6(str(root/'底盘装配短连杆.SLDASM'),2,3,'',err,warn)
    print('open',err.value,warn.value,flush=True)
    asm=sw.IAssemblyDoc(doc._oleobj_)
    model=sw.IModelDoc2(doc._oleobj_)
    print('config',model.ConfigurationManager.ActiveConfiguration.Name,flush=True)
    parts=[]
    for obj in asm.GetComponents(False):
        c=sw.IComponent2(obj._oleobj_)
        if not c.GetPathName().lower().endswith('sldprt') or c.IsSuppressed():continue
        tr=c.Transform2.ArrayData
        part=c.GetModelDoc2()
        if not part: raise RuntimeError(c.Name2)
        md=sw.IModelDoc2(part._oleobj_)
        previous=md.ConfigurationManager.ActiveConfiguration.Name
        target=c.ReferencedConfiguration
        if previous!=target:
            print('configuration',c.Name2,previous,target,flush=True)
            if not md.ShowConfiguration2(target): raise RuntimeError(target)
            assert md.ConfigurationManager.ActiveConfiguration.Name==target
        arr=sw.IPartDoc(part._oleobj_).GetTessTriangles(True) if part else None
        if not arr and part:
            arr=[]
            for b in sw.IPartDoc(part._oleobj_).GetBodies2(0,True) or []:
                for face in sw.IBody2(b._oleobj_).GetFaces() or []:
                    arr.extend(sw.IFace2(face._oleobj_).GetTessTriangles(True) or [])
        if previous!=target:assert md.ShowConfiguration2(previous)
        idx=len(parts)
        parts.append([c.Name2,list(tr),len(arr or ()),c.IsHidden(False),c.ReferencedConfiguration])
        if arr:
            with open(out/f'{idx}.bin','wb') as fp:array.array('f',arr).tofile(fp)
        if idx%50==0:print(idx,parts[-1][0],parts[-1][2],flush=True)
    (out/'parts.json').write_text(json.dumps(parts,ensure_ascii=False),encoding='utf8')
    print('parts',len(parts),'empty',sum(p[2]==0 for p in parts))
finally:
    app.ExitApp()
