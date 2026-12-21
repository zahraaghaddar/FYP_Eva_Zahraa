from pathlib import Path
import shutil, json, html
out=Path('../../VisibleSim Demo - Zahraa and Eva')
base=Path('../../integration/river-bridge-ladder-fixed-2026-11-25/test-results')
out2=out/'VisibleSim recordings'
out2.mkdir(exist_ok=True)
shots=out/'Simulator screenshots'
r=base/'rerouting/screenshots'
s=base/'live-safety-2026-12-06/screenshots'
l=base/'ladder-replacement/screenshots'
catalog=json.loads(Path('catalog.json').read_text())
records=[
 ('River crossing','Four Catoms become a temporary bridge. The other 36 cross, then the bridge team follows.',
  'Watch the orange Catoms span the river, then rejoin the line on the other bank.',
  'We reuse the bridge modules. The coordinator checks that all 40 Catoms reached the far bank before starting the ladder.',
  '40 of 40 across',None,
  [('Starting line',Path('cityshots/initial-floor-line.png')),('Bridge span',Path('cityshots/verified-bridge.png')),('Far bank',Path('cityshots/city-far-bank.png'))]),
 ('Ladder formation','The same 40 Catoms form two blue rails and four gold rungs against the building.',
  'Count three gold Catoms in each rung. Look at the two rail tips touching the roof.',
  'The simulator checks the positions and connectors, then finds a 19-step path to the roof for a point-sized traveler. Physical load capacity remains untested.',
  '28 rail Catoms and 12 rung Catoms',None,
  [('Front view',Path('cityshots/verified-ladder-front.png')),('Building view',Path('cityshots/verified-ladder-building.png'))]),
 ('Safe detachment','C8 rotates around C7 while the remaining six Catoms stay connected. C7 acts as partner and pivot.',
  'Follow the first rotation. The attachment row stays on WAIT until the arrival and both connection confirmations are checked.',
  'We check the path and the remaining group before movement. C7 gives two separate approvals. After the rotation, the coordinator checks the position, orientation and connector replies.',
  'Five checks pass','safety',
  [('Pending checks',s/'safety-wait.png'),('Approved move',s/'safety-pass.png')]),
 ('Missing approval','This test withholds the support reply. The partner approves, but C8 still waits.',
  'Compare the green partner approval with the red pivot check. C8 stays in place.',
  'A clear path alone cannot authorize a move. If the support reply is missing when the timer expires, the coordinator stops the attempt.',
  '0 rotations started',None,[('Support timeout',s/'safety-blocked.png')]),
 ('Temporary barrier','A moving barrier occupies the next cell. The Catoms hold their positions until a fresh observation confirms clearance.',
  'Watch the orange barrier move away. In the guided simulator demo, Enter releases it. The controller still checks the cell again.',
  'When an obstacle is temporary, the team can wait and reuse its route. Fresh clearance and approvals are required before it moves.',
  '19 rotations and a verified bridge','wait',[('Waiting for clearance',Path('wait-visible.png'))]),
 ('Automatic detour','A barrier stays in place after the first four rotations. The coordinator cancels the blocked fifth move and requests another path.',
  'The teal path goes around the obstacle. The destination on the far bank stays the same.',
  'The new plan replaces 15 remaining moves with 16. Including the first four, the bridge took 20 rotations. Each new move still needed safety checks.',
  '16 detour rotations, 20 total','detour',
  [('Occupied cell',r/'detour-occupied.png'),('New route',r/'detour-route.png'),('Goal reached',r/'detour-goal.png')]),
 ('Catom replacement','This separate test starts with 38 Catoms installed, two assigned to finish the ladder and two in reserve. C26 reports a simulated motor fault before departure.',
  'Follow C41 from the floor to the upper rail. C26 stays red on the ground. C25 keeps its assignment.',
  'The coordinator checks which spare can partner with C25 and reach the missing position. Swapping the reserves made it select C42 instead. With no spare or a fault on an installed Catom, the team stopped.',
  '42 rotations to complete the ladder','repair',
  [('Motor fault',l/'repair-failed.png'),('Spare selected',l/'repair-assigned.png'),('Climb',l/'repair-climbing.png'),('Final attachment',l/'repair-complete.png')]),
 ('Safe return','After the roof route check, a test command requests a return. The team takes the ladder down, rebuilds the bridge and crosses back.',
  'The last four Catoms recover the bridge. At the end, all 40 are in their original line.',
  'We store each completed rotation and recheck its reverse before executing it. Fresh reports confirm the starting cells, orientations and connector links. A changed or blocked return route can stop the process.',
  '2,339 reverse rotations',None,
  [('Smaller bridge test during return',r/'detour-return.png'),('Smaller bridge test restored',r/'detour-restored.png')])]
guide=['VISIBLESim  |  ZAHRAA & EVA','Feature guide for the final-year project','','Open Start here.html to choose a clip. Quick tour.mp4 covers all eight topics in about 42 seconds.','The numbered videos are silent, captioned replays drawn from saved simulator events. The timing is compressed and the arcs between recorded cells are illustrative. The separate VisibleSim recordings show the actual simulator at increased playback speed.','','The city sequence is 01, 02 and 08. The other clips isolate individual tests.','A Catom is one spherical robot. A pivot is the supporting Catom that another module rotates around.','']
for j,(title,explain,watch,say,result,raw,photos) in enumerate(records):
    row=catalog[j]
    row.update(title=title,explain=explain,watch=watch,say=say,result=result,raw='',shots=[])
    row['file']='Videos/'+row['name']+'.mp4'
    row['poster']='Images/'+row['name']+'.png'
    if raw and Path(raw+'.mp4').exists():
        dst=out2/(row['name']+'.mp4')
        if raw!='repair' or not dst.exists():shutil.copyfile(raw+'.mp4',dst)
        row['raw']=dst.relative_to(out).as_posix()
    guide.extend([row['name'].upper()+'  |  '+str(row['dur'])+' seconds',explain,watch,'','What to say',say,'',result,'',''])
    for k,(label,start) in enumerate(photos):
        dst=shots/(f'{j+1:02d}'+chr(97+k)+' '+label+'.png')
        shutil.copyfile(start,dst)
        row['shots'].append([label,dst.relative_to(out).as_posix()])
guide.extend(['SCREENSHOT NOTES','The return screenshots show the smaller eight-Catom detour test. The illustrated return clip uses the full 40-Catom city run.','The safety recording continues into a small climbing frame after the first rotation. It is a separate test from the full city ladder.'])
(out/'Presentation notes.txt').write_text('\n'.join(guide).replace('VISIBLESim','VisibleSim'),encoding='utf-8-sig')
template=Path('gallery-template.html').read_text(encoding='utf-8')
page=template.replace('/*SCENES*/',json.dumps(catalog,ensure_ascii=False))
(out/'Start here.html').write_text(page,encoding='utf-8')
print('Videos',len(catalog),'recordings',len(list(out2.glob('*.mp4'))),'screenshots',len(list(shots.glob('*.png'))))

