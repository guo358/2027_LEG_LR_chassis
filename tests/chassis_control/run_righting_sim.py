"""From LR root, run with gcc, numpy, mujoco 3.3.7 and CPU torch.
Uses real controller C, simulated feedback, ideal 50 Hz TorchScript inference.
"""
import ctypes as ct
import subprocess
import tempfile
import os
import torch
from rl_host import prepare, root, ctrl, model
import mujoco as mj, numpy as np, sys

os.chdir(root)
delivery = root/'modol/wheel_leg_ai_delivery'
torch.set_num_threads(1)
actor = torch.jit.load(str(root/'modol/wheel_leg_ai_delivery_R14_3150/01_model/reference_actor.torchscript.pt'), map_location='cpu').eval()
if os.getenv('LR_TEST_MJB'):
    m = mj.MjModel.from_binary_path(os.environ['LR_TEST_MJB'])
else:
    sys.path.insert(0, str(delivery/'04_simulation/simulation_assets'))
    import sim2sim_core as core
    sim = core.Custom10kgSim2Sim(xml_path=core.FLAT_XML)
    m = sim.model
assert abs(m.opt.timestep-.001)<1e-8
d=mj.MjData(m)
names=[s+'_'+j for s in ['left','right'] for j in ['crank_sprocket','thigh_sprocket']]+['left_wheel','right_wheel']
mot=[m.actuator(n+'_motor').id for n in names]
idx=[int(m.joint(n+'_joint').qposadr[0]) for n in names]
vel=[int(m.joint(n+'_joint').dofadr[0]) for n in names]
def load(p,r,q0=-.32033):
 mj.mj_resetData(m,d)
 for k in range(4):
  for n in [names[k],names[k].replace('_sprocket','')]:
   d.joint(n+'_joint').qpos[0]=np.broadcast_to(q0,(4,))[k]
 pitch,roll=np.deg2rad([p/2,r/2])
 cp,sp,cr,sr=np.cos(pitch),np.sin(pitch),np.cos(roll),np.sin(roll)
 d.qpos[3:7]=cp*cr,cp*sr,sp*cr,-sp*sr
 d.qpos[2]=0
 mj.mj_forward(m,d)
 d.qpos[2]=-min(c.dist for c in d.contact if 0 in c.geom)+.001
 mj.mj_forward(m,d)
def gravity():
 return -d.body('base_link').xmat[6:]

def compile_host(path):
    source = prepare(path, mock_action=False)
    source += r"""
static chassis_rl_action_t a;
void chassis_rl_shadow_reset_history(void) { a=(chassis_rl_action_t){0}; }
uint8_t chassis_rl_shadow_get_action(chassis_rl_action_t *out) { *out=a; return a.valid; }
#include "chassis_rl_controller.c"
#include "chassis_zero_speed.h"
float trim(unsigned t, float *x, float height) {
    static zero_speed_t hold;
    if (!t) hold=(zero_speed_t){0};
    int enabled = t && phase==RL_PHASE_ACTIVE && x[2]<-.985f &&
                  fabsf(x[3])<.8f && fabsf(x[4])<.8f && fabsf(x[5])<.35f;
    return chassis_zero_speed_step(&hold,t,enabled,0.f,height,
                                    WheelRadius*x[14],WheelRadius*x[15]);
}
int step(unsigned t, float *x, float *act, float *out) {
    Measure m[6]={0};
    chassis_move_t c={{m},{m+1},{m+2},{m+3},{m+4},{m+5}};
    tick=t;
    if(!t) chassis_rl_request_righting();
    if(act){
        a=(chassis_rl_action_t){.init_ok=1,.reference_ok=1,.valid=1,.tick=t,.obs_tick=t};
        memcpy(a.raw_action,act,sizeof(a.raw_action));
    }
    memcpy(INS_projected_gravity,x,3*sizeof(float));
    sample=(INS_data_t){.wx=-x[3],.wy=-x[4],.wz=-x[5]};
    for(int i=0;i<4;i++){
        m[i].Position=(x[6+i]-g_rl_joint_offset[i])*g_rl_joint_sign[i];
        m[i].Speed=x[10+i]*g_rl_joint_sign[i];
    }
    for(int i=0;i<2;i++) m[4+i].speed_rads=x[14+i]*g_rl_wheel_sign[i];
    chassis_rl_controller_step(&c);
    out[0]=c.Joint_Left_Ahead.set_Tp; out[1]=c.Joint_Left_Back.set_Tp;
    out[2]=-c.Joint_Right_Back.set_Tp; out[3]=-c.Joint_Right_Ahead.set_Tp;
    out[4]=-c.Wheel_Left.set_current/LR_WHEEL_CURRENT_PER_NM;
    out[5]=c.Wheel_Right.set_current/LR_WHEEL_CURRENT_PER_NM;
    out[6]=a.valid;
    return phase==RL_PHASE_TRIP ? -(int)g_chassis_rl_ctrl.fault_code : (phase==RL_PHASE_ACTIVE);
}
"""
    (path/'host.c').write_text(source)
    dll=path/'ctrl.dll'
    subprocess.run(['gcc','-std=c11','-O2','-shared','-fPIC','-I',path,'-I',ctrl,'-I',model,
                    path/'host.c',ctrl/'chassis_righting.c',ctrl/'chassis_zero_speed.c',
                    '-lm','-o',dll],check=True)
    lib=ct.CDLL(str(dll))
    lib.step.argtypes=[ct.c_uint,ct.c_void_p,ct.c_void_p,ct.c_void_p]
    lib.trim.argtypes=[ct.c_uint,ct.c_void_p,ct.c_float]
    lib.trim.restype=ct.c_float
    return lib

@torch.no_grad()
def run(p,r,q0=-.32033):
    load(p,r,q0)
    out=np.zeros(7,np.float32)
    obs=np.zeros(35,np.float32)
    obs[3]=1.5
    obs[28]=1
    maxspeed=distance=0
    active=None
    for t in range(7100):
        q=(d.qpos[idx[:4]]+np.pi)%(2*np.pi)-np.pi
        x=np.concatenate((gravity(),d.qvel[3:6],q,d.qvel[vel])).astype(np.float32)
        act=None
        if t%20==0:
            obs[0]=lib.trim(t,x.ctypes.data,.3)
            if active is None: assert obs[0]==0
            obs[4:7]=.5*x[3:6]
            obs[7:10]=x[:3]
            obs[10:14]=q+.32033
            obs[16:22]=.1*x[10:]
            act=actor(torch.from_numpy(obs[None])).numpy().reshape(6).copy()
            obs[22:28]=act
        state=lib.step(t,x.ctypes.data,act.ctypes.data if act is not None else None,out.ctypes.data)
        if not out[6]: obs[22:28]=0
        maxspeed=max(maxspeed,np.max(abs(x[14:])))
        distance=max(distance,np.linalg.norm(d.qpos[:2]))
        if state<0:
            assert not out[:6].any()
            break
        if state and active is None: active=t
        if active is not None and (t-active>=1000 or x[2]>-.9): break
        d.ctrl[mot]=out[:6]
        mj.mj_step(m,d)
    ok=active is not None and t-active>=1000 and x[2]<-.98 and np.linalg.norm(x[3:6])<.5 and d.qpos[2]>.2
    print('PASS' if ok else 'FAIL',p,r,q0,'ms',t,'RL',active,'state',state,
          'g',x[:3].round(2),'z',round(d.qpos[2],3),'max wheel',round(maxspeed,1),'max xy',round(distance,2),flush=True)
    return ok

with tempfile.TemporaryDirectory() as tmp:
    from pathlib import Path
    lib=compile_host(Path(tmp))
    cases=[(0,0),(90,0),(-90,0),(0,90),(0,-90),(180,0),(45,30),(-45,-30),
           (0,180,[-.5,-.2,-.1,-.4]),(80,15,[-.1,-.4,-.5,-.2])]
    cases+=[(-120,25),(120,25),(0,135),(0,-135),(0,60),(0,-60),(30,65),(-30,-65),
           (-90,0,[.1,-.6,-.6,.1]),(90,0,[-.8,.1,.1,-.8]),(0,0,[-1.5,-1.7,1.5,1.7]),(0,0,[2.9,3.,-3.,-2.9])]
    results=[run(*args) for args in cases]
    if os.name=='nt':
        import _ctypes
        _ctypes.FreeLibrary(lib._handle)
    assert all(results),results
