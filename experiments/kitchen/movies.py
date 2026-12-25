"""Add phase chapters, export a silent 4x overview and check both files."""
import json, math, os, subprocess, sys
from pathlib import Path
import av
from fractions import Fraction
trial=Path(sys.argv[1])
out=Path(sys.argv[2])
record=json.loads((trial/'run.json').read_text())
if not record['verified']:raise ValueError("Expected a verified task")
events=[json.loads(l) for l in (trial/'events.jsonl').read_text().splitlines()]
raw=trial/'kitchen.mp4'
ffmpeg=os.environ.get('FR3_FFMPEG','ffmpeg')
with av.open(str(raw)) as video:
    frames=video.streams.video[0].frames
    duration=frames/30
origin=record['video_origin_s']
phases=[(0,'门把手定位'),(6,'打开洗碗机'),(29,'拉出上篮'),(52.7,'右手取盘'),(61.7,'端平餐盘'),(65.2,'持盘关门'),(79.7,'抬升与转向'),(89.7,'驶向灶台'),(96.7,'下放餐盘'),(101.7,'松爪检查')]
starts=[0]+[round(1000*min(e['t']-origin for e in events if e['ref']>=r)) for r,_ in phases[1:]]+[round(duration*1000)]
meta=trial/'chapters.txt'
meta.write_text(';FFMETADATA1\ntitle=Mobile FR3 Duo · OCS2 WBC · 厨房取盘\n'+''.join(
    f'[CHAPTER]\nTIMEBASE=1/1000\nSTART={starts[i]}\nEND={starts[i+1]}\ntitle={name}\n'
    for i,(_,name) in enumerate(phases)))
def transcode(args):
    subprocess.run([ffmpeg,'-v','error','-n','-i',str(raw),*map(str,args)],check=True)
movie=out/'kitchen.mp4'
short=out/'kitchen-4x.mp4'
transcode(['-i',meta,'-map_metadata',1,'-map_chapters',1,'-map','0:v:0','-c:v','copy','-movflags','+faststart',movie])
transcode(['-vf','select=not(mod(n\\,4)),setpts=N/(30*TB)','-r','30','-an','-c:v','libx264','-pix_fmt','yuv420p','-crf','18','-threads','4','-preset','veryfast','-metadata','title=Mobile FR3 Duo · 厨房取盘 · 4×','-movflags','+faststart',short])
for path,num in [(movie,frames),(short,math.ceil(frames/4))]:
    with av.open(str(path)) as video:
        st=video.streams.video[0]
        assert len(video.streams.audio)==0 and st.average_rate==30
        assert st.frames==num and (st.width,st.height)==(1280,824)
        for i,frame in enumerate(video.decode(video=0)):
            assert abs(frame.time-i/30)<.0001
        assert i+1==num
        print(path.name,num,'frames',round(num/30,3),'seconds',path.stat().st_size,'bytes')
transcode(['-ss',str(round(record['video_time_s']['raised']+.1,2)),'-frames:v','1','-q:v','2',out/'preview.jpg'])
