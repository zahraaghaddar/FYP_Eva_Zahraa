import json,subprocess as sp
from pathlib import Path
out=Path('../../VisibleSim Demo - Zahraa and Eva')
scenes=json.loads(Path('catalog.json').read_text())
ff=next(Path('tools/imageio_ffmpeg/binaries').glob('ffmpeg*.exe'))
args=[str(ff),'-v','error','-y']
for r in scenes:args+=['-i',str(out/'Videos'/(r['name']+'.mp4'))]
parts=[(0,4.65,9.5),(1,5.3,8.8),(1,10.95,13),(2,2.35,6.75),(3,4.25,7.7),(4,1.5,5.45),(5,6,10.75),(6,1.3,5.6),(6,8.4,13),(7,6.1,9.85),(7,11.75,14)]
g=[]
for j,(i,a,b) in enumerate(parts):g.append(f'[{i}:v]trim=start={a}:end={b},setpts=PTS-STARTPTS,crop=1280:714:0:0,pad=1280:720:0:0:0x08131f[s{j}]')
g.append(''.join(f'[s{j}]' for j in range(len(parts)))+'concat=n='+str(len(parts))+':v=1:a=0[v]')
args+=['-filter_complex',';'.join(g),'-map','[v]','-c:v','libx264','-threads','4','-crf','17','-preset','veryfast','-pix_fmt','yuv420p','-movflags','+faststart',str(out/'Quick tour.mp4')]
sp.run(args,check=True)
print('Approximate duration',sum(b-a for _,a,b in parts))
