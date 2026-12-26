"""Windows offline free-base stair test. See dynamics.md for assumptions."""
from solid import *
import mujoco as mj
import ctypes as ct
import subprocess

def build_host():
    c=P.parents[1]/'application/chassis_control'
    lr='\n'.join(line for ext in ('h','c') for line in (c/('chassis_stair.'+ext)).read_text(encoding='utf-8-sig').splitlines() if not line.startswith('#include'))
    source=(P/'host_stair.c').read_text().replace('/* INSERT_LR */',lr)
    dll=Path(s.tmp.name)/'lr.dll'
    subprocess.run(['gcc','-shared','-O2','-I',str(s.A),'-x','c','-',*[str(s.A/(i+'.c')) for i in ('rm26_leg_model','rm26_leg_parameters','ClimbKNN')],'-o',str(dll)],input=source.encode(),check=True)
    lib=ct.CDLL(str(dll))
    ptr=np.ctypeslib.ndpointer(np.float64,flags='C_CONTIGUOUS')
    lib.begin.argtypes=[ct.c_int,ct.c_double,ptr]
    lib.tick.argtypes=[ct.c_int,ptr,ptr]
    lib.begin.restype=lib.tick.restype=None
    return lib

R=.0635
def moment(r):
    m,x,z,I=[float(r[key]) for key in ('质量 kg','质心Z mm','质心Y mm','Ixx kg·m²')]
    x,z=x*.001,(z-2.933259094)*.001
    return np.array([m,m*x,m*z,I+m*(x*x+z*z)])

def vec(v):
    return f'{v[0]} 0 {v[1]}'

def prepare():
    with (P.parents[2]/'仿真参数/各部分质心惯量张量_总装坐标.csv').open(encoding='utf-8-sig') as f:
        rows=list(csv.DictReader(f))
    leaf={r['对象']:moment(r) for r in rows if r['类型']=='零件实例'}
    totals={'body':moment(rows[0])}
    clouds={}
    raw=[];pre=[];nodes=[];sites=[]
    for k,seed in enumerate(([-.433166,-1.482224],[1.701571,-.453002])):
        v=(ct.c_double*22)(*seed)
        assert s.lib.sample(k,320,-np.pi/2,v)==0
        raw.extend(v[:2])
        pre.extend(-35*np.array(v[4:6]))
        n=np.array(v[6:]).reshape(8,2)*[2*k-1,1]
        nodes.append(n*.001)
        ff,_=poses(k,n)
        sites.append([apply(ff[g],p)*.001 for g,p in zip(('OK','KW'),gas[k])])
        for i in ids:
            if side(i)!=k:continue
            g=groups[i]
            b=dict(gas='OK',rod='KW',pad='KW',E='OK',K='OK',B='OB',A='EA',C='EA',D='KW',O='body',W='wheel').get(g,g)
            if tag(i)=='LL1.0':b='wheel'
            if b=='body':
                clouds.setdefault(b,[]).append(hulls[i]*.001)
                continue
            name=b+str(k)
            a,t=ff[g]
            clouds.setdefault(name,[]).append((hulls[i]@a.T+t)*.001)
            u=leaf[parts[i][0]]
            totals['body']-=u
            m=u[0]
            if not m:continue
            p=a@u[1:3]+m*t*.001
            totals[name]=totals.get(name,0)+np.array([m,*p,u[3]+(p@p-u[1:3]@u[1:3])/m])
    assert abs(sum(u[0] for u in totals.values())-float(rows[0]['质量 kg']))<1e-8
    return totals,clouds,np.array(raw),np.array(pre),nodes,sites

def model(h,sub=4,mu=.8,arm=.002,plate=.3,gas_n=0):
    assets=[];eq=[];tendons=[];motors=[]
    def body(name,org,parent,joint):
        m,x,z,I=totals[name]
        p=np.array([x,z])/m
        I-=m*(p@p)
        assert I>0
        xml=f'<body name="{name}" pos="{vec(org-parent)}">{joint}<inertial pos="{vec(p-org)}" mass="{m}" diaginertia="{I} {I} {I}"/>'
        if name.startswith('wheel'):
            return xml+f'<geom name="{name}" type="sphere" size="{R}" friction="{mu}"/>'
        # Per-part planar envelopes retain recesses between components.
        chunks=clouds[name]
        for j,q in enumerate(chunks):
            q=hull(q)-org
            # Decimate nearly circular CAD edges by directional support.
            a=np.arange(96)*np.pi/48
            ix=np.unique((q@np.array([np.cos(a),np.sin(a)])).argmax(0))
            if len(ix)<3:continue
            pts=' '.join(f'{x} {y} {z}' for x,z in q[ix] for y in (-.005,.005))
            key=f'{name}_{j}'
            assets.append(f'<mesh name="{key}" vertex="{pts}"/>')
            xml+=f'<geom name="{key}" type="mesh" mesh="{key}" friction="{plate}"/>'
        return xml
    xml=body('body',np.zeros(2),0,'<joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 0 1"/><joint/>')
    for k,(O,E,K,B,A,C,D,W) in enumerate(nodes):
        def link(g,o,p):
            opts=f'armature="{arm}" damping=".04"' if g in ('OK','OB') else 'damping=".001"'
            return body(g+str(k),o,p,f'<joint name="{g}{k}" {opts}/>')
        def site(j,o):
            return f'<site name="s{k}{j}" pos="{vec(sites[k][j]-o)}"/>'
        xml+=link('OK',O,O)+site(0,O)+link('EA',E,O)+link('CD',C,E)+'</body></body>'
        xml+=link('KW',K,O)+site(1,K)+link('wheel',W,K)+'</body></body></body>'
        xml+=link('OB',O,O)+link('BA',B,O)+'</body></body>'
        for g,b,p in [('EA','BA',A-E),('CD','KW',D-C)]:
            eq.append(f'<connect body1="{g}{k}" body2="{b}{k}" anchor="{vec(p)}" solref=".001 1" solimp=".999 .9999 .001"/>')
        tendons.append(f'<spatial name="t{k}"><site site="s{k}0"/><site site="s{k}1"/></spatial>')
        motors.append(f'<motor tendon="t{k}"/>')
    return mj.MjModel.from_xml_string(f"""<mujoco><option timestep="{.001/sub}" integrator="implicitfast" cone="elliptic" iterations="60"/>
    <default><joint axis="0 1 0"/><geom contype="2" conaffinity="1" priority="1" solref=".002 1" solimp=".95 .99 .001"/></default>
    <asset>{''.join(assets)}</asset><worldbody>
    <geom name="floor" type="plane" size="2 2 .1" contype="1" conaffinity="2" priority="0"/>
    <geom name="step" type="box" pos="1 0 {h/2000}" size="1 1 {h/2000}" contype="1" conaffinity="2" priority="0"/>
    {xml}</body></worldbody><equality>{''.join(eq)}</equality><tendon>{''.join(tendons)}</tendon><actuator>{''.join(motors)}</actuator></mujoco>""")

host=build_host()
totals,clouds,raw,pre,nodes,sites=prepare()
print(raw,pre,[(k,round(v[0],4)) for k,v in totals.items()])

def run(m,h,v,sub=4,gas_n=0,init=1,probe=False,**kw):
    d=mj.MjData(m)
    d.qpos[:3]=[-R,.32+R,0]
    d.qvel[0]=v
    d.ctrl[:]=gas_n
    idx=[m.joint(g+str(k)).id for k in (0,1) for g in ('OK','OB')]
    wheels=[m.body('wheel'+str(k)).id for k in (0,1)]
    for k in (0,1):d.qvel[m.joint('wheel'+str(k)).id]=v/R
    sign=np.array([1,1,-1,-1])
    tau=pre*init
    host.begin(h,v,tau)
    last=d.qvel[:2].copy()
    out=np.zeros(11)
    trace=[]
    start=None
    for ms in range(2501):
        mj.mj_forward(m,d)
        x,z,p=d.qpos[:3]
        acc=rot(p)@((d.qvel[:2]-last)*1000)
        last=d.qvel[:2].copy()
        obs=np.r_[raw+sign*d.qpos[idx],sign*d.qvel[idx],tau,p,d.qvel[2],acc]
        if start is None:
            host.tick(ms,obs,out)
            if probe and out[4]==4:
                start=ms
                lean=out[7]
        else:
            # Counterfactual after SWING only. No change to the firmware.
            dt=ms-start
            def ease(t):
                t=np.clip(t,0,1)
                return t**3*(10-15*t+6*t*t)
            land=np.arccos((.257741*sin(np.deg2rad(23))+.079178*cos(np.deg2rad(23))-R)/.210)
            a=lean+(1.4-lean)*ease(dt/360)+(land-1.4)*ease((dt-620)/220)
            length=320-110*ease((dt-360)/260)
            target=[]
            for k in range(2):
                buf=(ct.c_double*22)(*obs[2*k:2*k+2])
                if s.lib.sample(k,length,-np.pi/2+(2*k-1)*(p-a),buf):raise ValueError('IK')
                target.extend(buf[:2])
            e=(target-obs[:4]+np.pi)%(2*np.pi)-np.pi
            out[:4]=tau+np.clip(np.clip(40*e-1.4*obs[4:8],-12,12)-tau,-.4,.4)
            out[4:9]=[4+(dt>=360)+(dt>=620),0,np.nan,a,length*.001]
        tau=out[:4].copy()
        d.qfrc_applied[idx]=tau*sign
        w=d.xpos[wheels][:,[0,2]]
        if start is not None and ms>start:
            out[9:]=[atan2(x-w[0,0],z-w[0,1]),np.linalg.norm(w[0]-[x,z])]
        err=np.linalg.norm(w[0]-[x,z]+out[10]*np.array([sin(out[9]),cos(out[9])]))
        touch=top=other=0
        support_n=0.
        for ci,c in enumerate(d.contact):
            if m.geom('step').id in c.geom and c.dist<=0:
                name=m.geom(sum(c.geom)-m.geom('step').id).name
                if name.startswith('body'):
                    touch=1
                    force=np.zeros(6)
                    mj.mj_contactForce(m,d,ci,force)
                    support_n+=(force[:3]@c.frame.reshape(3,3))[2]*(1 if c.geom[0]==m.geom('step').id else -1)
                elif name.startswith('wheel'):
                    if c.pos[2]>h*.001-.002:top+=1
                else:other=1
        trace.append([ms,*out[4:6],(x+R)*1000,z*1000,np.degrees(p),*np.degrees(out[[7,9]]),out[10]*1000,
                      *(w.ravel()*1000),*tau,max(abs(obs[4:8])),touch,top,other,err*1000,
                      max(abs(d.efc_pos[:12]))*1000,out[6]*1000,d.qvel[2],*obs[:8],support_n])
        if out[4]>=7 or (start is not None and ms-start>=1040):break
        mj.mj_step(m,d,nstep=sub)
    return np.array(trace)

header='ms,stage,fault,dx_mm,z_mm,pitch_down_deg,ref_deg,back_deg,L_mm,Lx_mm,Lz_mm,Rx_mm,Rz_mm,t4,t3,t2,t1,max_speed,body_step,wheel_top_contacts,link_step,fk_err_mm,closure_mm,est_dx_mm,pitch_rate,q4,q3,q2,q1,dq4,dq3,dq2,dq1'
header+=',body_step_Fz_N'
def main():
    conf={'base':{},'probe':dict(probe=True),'fine':dict(sub=8),'fine16':dict(sub=16),'low_mu':dict(mu=.4),'high_mu':dict(mu=1.2),
          'gas40':dict(gas_n=40),'gas80':dict(gas_n=80),'light':dict(arm=.0002),'heavy':dict(arm=.01),'zero':dict(init=0)}
    fig,axes=s.plt.subplots(4,2,figsize=(10,10),sharex='col',layout='constrained')
    with (P/'dynamic_cases.csv').open('w',newline='') as f:
        wr=csv.writer(f)
        wr.writerow('h_mm,case,v,ms,max_active_stage,fault,peak_dx_mm,end_dx_mm,end_pitch,min_pitch,max_pitch,end_ref,end_angle,min_L,max_L,peak_tau,peak_speed,body_step,wheel_top,link_step,max_fk_err_mm,max_closure_mm,min_wheel_x_mm,peak_lower_wheel_z_mm'.split(','))
        for col,h in enumerate([150,200]):
            for name,opt in conf.items():
                m=model(h,**{k:v for k,v in opt.items() if k not in ('init','probe')})
                for v in ([.25,.4,.6,.8,1.,1.5,2.] if name=='base' else ([.25,.4,.6,.8,1.] if name=='probe' else [.6,1.])):
                    t=run(m,h,v,**opt)
                    if name=='probe':
                        if t[-1,2]:continue
                        np.savetxt(P/f'probe_{h}_{v}.csv',t,delimiter=',',header=header,comments='',fmt='%.8g')
                    e=t[-1];a=t.max(0);b=t.min(0)
                    row=[h,name,v,int(e[0]),int(max(t[t[:,1]<9,1])),int(e[2]),*np.round([a[3],e[3],e[5],b[5],a[5],e[6],e[7],b[8],a[8],abs(t[:,13:17]).max(),*a[17:23],min(b[9],b[11]),t[:,[10,12]].min(1).max()],5)]
                    wr.writerow(row)
                    if name=='base':
                        np.savetxt(P/f'dynamic_{h}_{v}.csv',t,delimiter=',',header=header,comments='',fmt='%.8g')
                        if v in (.4,.6,.8,1.):
                            for ax,y in zip(axes[:,col],[t[:,3],t[:,5],t[:,8],t[:,7]]):
                                line,=ax.plot(t[:,0],y,label=f'{v} m/s')
                                ax.plot(e[0],y[-1],'x',color=line.get_color())
                            axes[3,col].plot(t[:,0],t[:,6],'k:',lw=.8)
            axes[0,col].set_title(f'{h} mm step')
            axes[0,col].legend(fontsize=8)
            axes[3,col].set_xlabel('Time after impact (ms)')
            for ax,label in zip(axes[:,col],['Hip advance (mm)','Nose down (deg)','Left length (mm)','Back angle (deg), dotted ref']):
                ax.set_ylabel(label);ax.grid(alpha=.25)
    fig.savefig(P/'dynamic.png',dpi=155)

if __name__=='__main__':
    try:main()
    finally:
        s.FreeLibrary(host._handle)
        s.FreeLibrary(s.lib._handle)
        s.tmp.cleanup()

