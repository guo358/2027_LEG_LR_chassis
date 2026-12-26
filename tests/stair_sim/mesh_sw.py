import numpy as np, json
from pathlib import Path
P=Path(__file__).resolve().parent
root=P/'mesh_local'
parts=json.loads((root/'parts.json').read_text(encoding='utf8'))
def load(i):
    name,m,n,hidden,config=parts[i]
    xyz=np.fromfile(root/f'{i}.bin',dtype=np.float32).reshape(-1,3)
    assert xyz.size==n
    xyz=(xyz@np.array(m[:9]).reshape(3,3)*m[12]+m[9:12])*1000
    return np.ascontiguousarray(xyz[:,[2,1,0]]-[0,2.933259094,0])
def tag(i):return parts[i][0].split('/')[-1].split('_')[0]
if __name__=='__main__':
    for i,p in enumerate(parts):
        xyz=load(i)
        if not '减速箱_' in p[0] or tag(i)=='轮子':
            print(i,tag(i),*np.round(np.r_[xyz.min(0),xyz.max(0)],1),p[3])
