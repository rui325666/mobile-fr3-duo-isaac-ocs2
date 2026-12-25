"""Retarget synchronized dish and fingertip references to the live WBC."""
import os, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
import rclpy
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Pose
from target import Kinematics,Client,targets
trial = Path(os.environ.get("TRIAL", "."))
# Each 30 Hz state corresponds to the end of two 60 Hz physics steps.
with np.load(Path(__file__).with_name("reference.npz"), allow_pickle=False) as ref:
    plate, base_pose = ref["plate"], ref["base"]
    centres, wrist, gripper = ref["centres"], ref["wrist"], ref["gripper"]
    i = np.clip(np.arange(len(plate)) // 2 - 1, 0, len(gripper) - 1)
    B = R.from_quat(base_pose[:, 3:])
    b = np.c_[base_pose[:, :2], B.as_euler("xyz")[:, 2], ref["height"][i], np.zeros((len(i),14))]
    G = np.clip(.4 + 1.07 * gripper[i], .35, .8)

# Rotate the old closing axis to the 2F-85 and offset its pad centre to the TCP.
T = []
for n in range(2):
    rot = B * R.from_quat(wrist[i, n]) * R.from_euler("z", -90, degrees=True)
    T.append(np.c_[centres[:, n] + rot.apply([0., .000375, .006]), rot.as_quat()])
tcp = np.stack(T, axis=1)

def deform(t):
    j=min(len(b)-1,round(60*t))
    pp,base,g=tcp[j].copy(), b[j].copy(),G[j].copy()
    pp[:,2]+=.005
    if t<12:
        g[0]=np.interp(t,[0,5.95,6.9,10.9,11.55],[.30,.30,.74,.74,.3])
        pp[0,2]+=np.interp(t,[3,4,5.6,6.5,8],[0,.009,.005,0,0])
        pp[0,0]+=np.interp(t,[4,5.5,7.5,10.3,12],[0,-.001,0,.01,0])
    if 12.5<=t<16.5:
        # Clear the top of the door completely before pushing from behind.
        xx=[12.5,13.25,13.9,14.6,15,15.45,16,16.5]
        pp[0,:3]=[np.interp(t,xx,col) for col in [[1.615,1.62,1.705,1.865,1.916,1.916,1.76,1.743],[.658,.68,.765,.766,.766,.765,.763,.762],[.478,.755,.78,.77,.72,.58,.487,.48]]]
        r0=R.from_quat(tcp[750,0,3:])
        r1=R.from_quat(tcp[990,0,3:])
        u=np.clip((t-13.1)/1.45,0,1)
        pp[0,3:]=(r0*R.from_rotvec((r0.inv()*r1).as_rotvec()*u)).as_quat()
    if 18<t<20.2:
        pp[0,2]-=np.interp(t,[18,19,19.5,20.2],[0,.023,.023,0])
    if 23<t<26:
        pp[1,2]-=np.interp(t,[23,24.6,25.5,26],[0,.017,.017,0])
    if 31<t<51:
        g[0]=np.interp(t,[31,33,38.3,39.2,46.9,47.8,51],[.4,.38,.32,.78,.78,.32,.4])
        pp[0,0]+=np.interp(t,[36,37.9,40,45,46.9,48],[0,.009,.008,-.002,-.016,0])
        pp[0,2]+=np.interp(t,[36,37.9,40,45,46.9,48],[0,0,.003,.003,.003,0])
    if 65<t<78:
        from pickup import interpolate
        key=[65,66.8,68,69,70,70.5,71.5,72.7,73.6,74.8,75.8,76.5,77.4,78]
        z=[.599,.36,.12,.096,.091,.112,.253,.353,.405,.419,.427,.423,.416,.401]
        x=[1.60,1.34,1.32,1.405,1.523,1.548,1.568,1.641,1.731,1.855,1.945,1.97,1.86,1.85]
        y=[.646,.701,.771,.78,.775,.779,.775,.775,.775,.775,.775,.775,.786,.805]
        target=tcp[4542,0].copy()
        target[:3]=[np.interp(t,key,col) for col in [x,y,z]]
        pp[0]=interpolate(np.interp(t,[65,66.8,77.4,78],[0,1,1,0]),pp[0],target)
        g[0]=np.interp(t,[65,67,77,78],[.4,.76,.76,.4])
    return pp,base,g
def timing(elapsed):
    return np.interp(elapsed,[0,6,8,10,11.5,18,19,21,23,27,29,31,34,40,45,56,65,75,82,85,91,100,124,130,140,150,154,160,163],
                     [0,4,4.3,5.7,7,10.5,11,12.5,13.25,14.6,15,15.5,17,23,28,38,43,49,55,57,61,66,78,84,90,98,100,103,108])

def live():
    with open(trial/'trace.jsonl','rb') as f:
        f.seek(max(0,f.seek(0,2)-7000))
        for row in reversed(f.readlines()):
            try:return json.loads(row)
            except ValueError: pass
def main():
    node=rclpy.create_node('kitchen_transfer')
    fk=Kinematics()
    c=Client(node,35.,wbc=True)
    pubs=[node.create_publisher(Pose,'/'+n+'_target',1) for n in ('left','right','body')]
    c.switch(False,tracking=True)
    c.ready(c.dual,c.grip,*pubs)
    events=(trial/'events.jsonl').open('x',buffering=1)
    print('initial FK',fk.poses(c.q).round(4),'target',tcp[0].round(4))
    from pickup import Transfer
    transfer=Transfer(plate, b[:, 2])
    t0=c.t
    before=-1
    retries=0; pending=None; last=c.t
    while timing(c.t-t0) < 107.6:
        t=timing(c.t-t0)
        if (trial/"stop").exists():break
        pp,base,g=deform(t)
        # The basket may slip between the straight rubber pads. Re-approach
        # the measured handle at most twice, without moving the basket directly.
        if 46.8 <= t < 47.2 and (retries < 2 or pending):
            state=live()
            remaining=state['rack'][0]-1.96162
            if remaining>.005 and (pending or remaining>.010):
                if not pending:
                    retries+=1
                    pending=(c.t,remaining)
                    print('Regrasp',retries,remaining,'m remaining')
                start,length=pending
                u=c.t-start
                duration=length/.028
                x0=1.724+length
                times=[0,.55,1.6,2.6+length/.055,3.25+length/.055,4.15+length/.055,4.75+length/.055,4.75+length/.055+duration,5.1+length/.055+duration]
                pp[0,0]=np.interp(u,times,[1.719,1.719,1.685,x0,x0,x0,x0,1.689,1.689])
                pp[0,2]=.534
                g[0]=np.interp(u,times,[.78,.25,.25,.25,.25,.78,.78,.78,.78])
                t0+=c.t-last
                if u>times[-1]:
                    pending=None
            else:
                pending=None
                retries=2
        last=c.t
        if t>=52.8:transfer.adapt(t,pp,g,live())
        path=targets(c.stamp,[*pp,fk.body_pose(base)],"world")
        for pub,pose in zip(pubs,path.poses):pub.publish(pose.pose)
        c.grip.publish(Float64MultiArray(data=list(map(float,g))))
        events.write(json.dumps(dict(t=c.t,ref=t,tcp=pp.tolist(),base=base[:4].tolist(),grip=g.tolist(),mpc=c.mpc_count))+'\n')
        if int(t)!=before:
            before=int(t)
            v=live()
            print(before, 's',round(c.t,2),'dXYZ',np.round((np.array(v['tcp'])[:,:3]-pp[:,:3]).ravel()*1000,1),'grip',np.round(c.q[18:],3),'N',np.round(v['force'],1),'mpc',c.mpc_count,flush=True)
            if c.fsm_state!=3 or c.mode.body_state!=2 or c.t-c.last_mpc_tick>.5:raise RuntimeError('Lost WBC')
        sent=c.t
        c.wait(lambda:c.t>sent,'servo')
    events.close()
    node.destroy_node()
if __name__=='__main__':
    rclpy.init(args=[])
    try:main()
    finally:rclpy.try_shutdown()
