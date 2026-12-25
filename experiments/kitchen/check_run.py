"""Check full transport against the WBC log and physical state trace."""
from pathlib import Path
import json,sys,math
import numpy as np
from audit import load, audit
d=Path(sys.argv[1])
v=load(d/'trace.jsonl')
ev=[json.loads(l) for l in (d/'events.jsonl').open()]
if len(ev) < 2: raise SystemExit('No usable controller events')
t=np.array([e['t'] for e in ev])
r=np.array([e['ref'] for e in ev])
counts=np.array([e['mpc'] for e in ev])
rep=audit(v)
if json.loads((d/'audit.json').read_text())!=rep:raise RuntimeError("Mismatched audit")
mode='HM_DUAL_BODY_TRACKING'
active=('Confirmed WBC mode '+mode in (d/'route.log').read_text() and
        mode in (d/'controller.log').read_text() and
        'FR3 link timeout' not in (d/'sim.log').read_text() and
        counts[-1]>counts[0] and (np.diff(counts)>=0).all() and np.diff(t).max()<.5)
zero=math.ceil(30*(t[0]-.85)-1e-7)/30
q=v['q']
summary=dict(controller=mode,active=bool(active),mpc_observations=int(counts[-1]-counts[0]),
  control_seconds=round(t[-1]-t[0],4),max_cmd_gap_ms=round(1e3*np.diff(t).max(),3),
  sim_duration_s=round(v['t'][-1],3),video_origin_s=round(zero,4),
  video_time_s={k:None if x is None else round(x-zero,3) for k,x in rep['first_s'].items()},
  first_reference_s=round(r[0],3),last_reference_s=round(r[-1],3),
  base_start_xyyaw_m_rad=q[0,:3].tolist(),base_end_xyyaw_m_rad=q[-1,:3].tolist(),
  yaw_change_deg=round(np.rad2deg(q[-1,2]-q[0,2]),3),
  peak_lift_column_mm=round(1e3*q[:,3].max(),3),
  end_lift_column_mm=round(1e3*q[-1,3],3),
  full_physics_check=rep['success'],has_whole_reference=bool(r[0]<.01 and r[-1]>107 and (np.diff(r)>-.05).all()))
summary['verified']=bool(rep['success'] and active and summary['has_whole_reference'])
text=json.dumps(summary,ensure_ascii=False,indent=2)
print(text)
(d/'run.json').write_text(text+'\n')
sys.exit(0 if summary['verified'] else 1)
