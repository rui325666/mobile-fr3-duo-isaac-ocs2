"""Target the plate rim in its live kitchen pose. World coordinates, xyzw."""
import numpy as np
from scipy.spatial.transform import Rotation as R

def interpolate(u,a,b):
    ra=R.from_quat(a[3:])
    rb=R.from_quat(b[3:])
    return np.r_[a[:3]+u*(b[:3]-a[:3]),(ra*R.from_rotvec(u*(ra.inv()*rb).as_rotvec())).as_quat()]

def handle(p):
    n=R.from_quat(p[3:]).apply([0.,0.,1.])
    u=np.array([0.,0.,1.])-n*n[2]
    u/=np.linalg.norm(u)
    H=R.from_matrix(np.c_[np.cross(u,n),u,n])
    g=p[:3]+H.apply([0,.065,.0087])
    W=H*R.from_quat([.60150,-.60150,.37175,.37175])
    return np.r_[g+W.apply([0,.000375,.006]),W.as_quat()]

class Transfer:
    def __init__(self,ref,yaw):
        self.yaw=yaw
        self.ref=ref
        self.goal=None
    def adapt(self,t,pp,g,obs):
        if t<52.8:return
        if self.goal is None:
            self.plate=np.array(obs['plate'])
            self.goal=handle(self.plate)
            print('Measured plate',self.plate.round(4),'Rim',self.goal.round(4))
        j=min(round(t*60),len(self.ref)-1)
        if t<61.2:
            target=self.goal.copy()
            target[2]+=.005
            if t<=58.5:
                h=np.interp(t,[52.8,54,55,56.5,57],[.195,.139,.091,.012,0])
                target[:3]+=[0,.15*h,h]
            else:
                target[:3]+=self.ref[j]-self.ref[3510]
            pp[1]=interpolate(np.clip((t-52.8)/2.1,0,1), pp[1],target)
        elif t<100:
            pp[1]=self.carry(t,pp,obs)
        g[1]=np.interp(t,[52.8,54,56.95,57.85,58.25,101.65,102.2],[.794,.40,.40,.74,.80,.80,.37])
        if 100.0<=t<=105.0:
            # Seek the countertop only while the right pads still hold the plate.
            if not hasattr(self,'landing'):
                j2=min(t,101.65)
                goal=self.carry(j2,pp,obs)
                goal[2]-=np.clip(t-101.5,0,1.7)*.014
                pp[1]=goal
                g[1]=.80
                if obs['contact'][2] and any(obs['contact'][:2]):
                    self.landing=(t,goal.copy())
                    print('Counter contact',round(t,3),'s',obs['plate'][:3],obs['contact'])
                return
            t1,landing=self.landing
            dt=t-t1
            g[1]=np.interp(dt,[0,.16,.6],[.80,.80,.37])
            lift=landing.copy()
            lift[:3]+=[np.interp(dt,[.4,1.6],[0,.11]),0,np.interp(dt,[.4,1.6],[0,.07])]
            pp[1]=interpolate(np.clip((t-103.6)/1.4,0,1),lift,pp[1])
    def carry(self,t,pp,obs):
        # Learn how the workpiece sits between the pads, then change its
        # orientation smoothly about its measured centre.
        j=min(round(t*60),len(self.ref)-1)
        if not hasattr(self,'offset'):
            q=np.array(obs['tcp'][1])
            p=np.array(obs['plate'])
            self.offset=q[:3]-p[:3]
            self.w=R.from_quat(q[3:])
            self.p0=p[:3]
            self.initial=q
            N=R.from_quat(p[3:]).apply([0,0,1])
            self.n=N
            self.correction=align(N,[0.,0.,1.])
            print('Lift',np.round(p,4),'contact',obs['contact'],'world normal',N.round(4))
        c=np.clip((t-61.2)/4.6,0,1)
        c=c*c*(3.-2.*c)
        center=self.ref[j].copy()+(self.p0-self.ref[3672])*(1.-c)
        eff=R.from_rotvec(self.correction.as_rotvec()*c)
        if t>=63.5:
            actual=R.from_quat(obs['tcp'][1][3:])
            n=R.from_quat(obs['plate'][3:]).apply([0.,0.,1.])
            normal=(self.correction*self.w*actual.inv()).apply(n)
            drift=align(normal,[0,0,1]).as_rotvec()
            if np.linalg.norm(drift)<.65 and t<100 and any(obs['contact'][:2]):
                self.trim=.97*getattr(self,'trim',np.zeros(3))+.03*drift
            eff=R.from_rotvec(getattr(self,'trim',np.zeros(3)))*eff
        base=self.yaw[j]
        if t>=83:
            eff=R.from_euler("z",base)*eff
        if t>96:
            pitch=np.interp(t,[96,99.5,101.7,102.4],[0,-27,-27,-25])
            eff=R.from_euler("y",pitch,degrees=True)*eff
        start=center+eff.apply(self.offset)+[0,0,.005]
        return np.r_[start,(eff*self.w).as_quat()]

def align(a,b):
    axis=np.cross(a,b)
    norm=np.linalg.norm(axis)
    return R.from_rotvec(axis/max(norm,1.e-10)*np.arctan2(norm,np.dot(a,b)))
