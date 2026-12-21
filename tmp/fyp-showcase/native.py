from pathlib import Path
import os,sys,subprocess as sp, time, tempfile,xml.etree.ElementTree as ET,shutil, re
work=Path(__file__).resolve().parent
base=work.parents[1]/'integration/river-bridge-ladder-fixed-2026-11-25'
src=base/'applicationsSrc/catoms3DLadderPairs'
bin=base/'applicationsBin/catoms3DLadderPairs'
core=base/'simulatorCore'
ff=next((work/'tools/imageio_ffmpeg/binaries').glob('ffmpeg*.exe'))
directory=Path(tempfile.mkdtemp(prefix='vs-fyp-media-')) if not (work/'build-path').exists() else Path((work/'build-path').read_text())
(work/'build-path').write_text(str(directory))
exe=directory/'applicationsBin/catoms3DLadderPairs/catoms3DLadderPairs'
exe.parent.mkdir(exist_ok=True,parents=True)
if not (directory/'simulatorCore').exists():(directory/'simulatorCore').symlink_to(core,target_is_directory=True)
def build():
    code=(core/'src/gui/openglViewer.cpp').read_text()
    hook=r'''
    {
        // In this standalone viewer only, save native framebuffer images.
        static unsigned captured=0;
        static long long nextCapture=0;
        long long stamp=(long long)BaseSimulator::getScheduler()->now();
        if(stamp>=nextCapture && captured < 450){
            char filename[90];
            snprintf(filename,sizeof(filename),"native-%05u.ppm",captured++);
            saveScreen(filename);
            nextCapture=stamp+atoll(getenv("DEMO_INTERVAL"));
            // Forward Enter to this viewer after the operator cue.
            if(getenv("DEMO_ENTER") && std::ifstream("enter.now")){
                unsetenv("DEMO_ENTER");
                keyboardFunc('\r',0,0);
            }
        }
    }
    '''
    view=directory/'mediaViewer.cpp'
    view.write_text('#include <fstream>\n'+code.replace('    glutSwapBuffers();',hook+'\n    glutSwapBuffers();'))
    cmd=['g++','-O1','-std=c++17','-DTINYXML_USE_STL','-DTIXML_USE_STL','-I'+str(core/'src/gui'),'-I'+str(core/'src'),'-I'+str(src),str(view)]+[str(src/(x+'.o')) for x in ['catoms3DLadderPairs','AutonomousAssembly','liveSafetyRender']]+['-L'+str(core/'lib'),'-lsimCatoms3D','-lglut','-lGL','-lGLU','-lGLEW','-lpthread','-lm','-ldl','-lmuparser','-o',str(exe)]
    sp.run(cmd,check=True)
    print('Viewer ready',flush=True)
def encode(files,name,seconds):
    print(name,'frames',len(files),flush=True)
    assert len(files)>24
    cmd=[str(ff),'-y','-hide_banner','-loglevel','error','-f','image2pipe','-vcodec','ppm','-framerate',str(len(files)/seconds),'-i','pipe:0','-vf','fps=24','-c:v','libx264','-preset','veryfast','-threads','4','-pix_fmt','yuv420p','-crf','17','-movflags','+faststart',name+'.mp4']
    enc=sp.Popen(cmd,cwd=work,stdin=sp.PIPE)
    try:
        for path in files:enc.stdin.write(path.read_bytes())
    finally:
        enc.stdin.close()
        if enc.wait()!=0:raise RuntimeError('video encoding failed')
def scene(name):
    fixture,interval,seconds,ok={
      'wait':('guided-barrier.xor0b8',92000,10,'VERIFY strategy=BRIDGE'),
      'detour':('safety-display-run.ycqtK5',98000,11,'VERIFY strategy=BRIDGE'),
      'repair':('safety-display-run.Xl2NQf',137000,13,'MISSION all_task_sites_observed_and_externally_completed'),
      'safety':('safety-display-blocked-2026-12-06',120000,10,'VERIFY strategy=CLIMB_FRAME'),
    }[name]
    tree=ET.parse(base/'applicationsBin'/fixture/'scenario.xml')
    world=tree.getroot()
    if name=='detour':world.find('task').attrib.pop('traveler',None)
    if name=='safety':
        world.find('camera').set('directionSpherical','-70,33,157')
        world.find('camera').set('target','56,52,7')
    with tempfile.TemporaryDirectory(dir=exe.parent.parent) as d:
        folder=Path(d)
        tree.write(folder/'scenario.xml')
        env=dict(os.environ,DEMO_INTERVAL=str(interval),CATOMS_NATIVE_PLANNER=str(bin/'nativePairPlanner'))
        if name=='wait':env['DEMO_ENTER']='1'
        log=folder/'autonomous_trace.log'
        with (work/(name+'-record.log')).open('w') as stream:
            p=sp.Popen([str(exe),'-r','-a','12345','-c','scenario.xml'],cwd=folder,env=env,stdout=stream,stderr=sp.STDOUT)
            start=time.time();cue=None
            try:
                while time.time()-start<125:
                    time.sleep(.35)
                    if p.poll()!=None:break
                    if not log.exists():continue
                    text=log.read_text(errors='ignore')
                    if 'BLOCKED robot=' in text:break
                    if name=='wait' and 'OBSTACLE_WAIT' in text:
                        if not cue:cue=time.time()
                        if time.time()-cue>1.7:(folder/'enter.now').touch()
                    if ok in text:time.sleep(1.5);break
            finally:
                if p.poll()==None:p.terminate()
                p.wait(timeout=8)
        if not log.exists():raise RuntimeError((work/(name+'-record.log')).read_text()[-500:])
        shutil.copyfile(log,work/(name+'-native-trace.log'))
        text=log.read_text()
        if ok not in text:raise RuntimeError(text[-500:])
        files=sorted(folder.glob('native-*.ppm'))
        files=[f for f in files if f.stat().st_size>1200*850*3 and f.stat().st_size<1200*850*3+150]
        def when(f):
            with f.open('rb') as src:
                src.readline()
                a,b=src.readline().decode().strip().split()[-1].split(':')
                return int(a)*1000+int(b)
        if name=='repair':files=[f for f in files if when(f)>5500000]
        if name=='wait':
            mark=int(re.search('([0-9]+) OBSTACLE_WAIT',text)[1])+300000
            shutil.copyfile(min(files,key=lambda f:abs(when(f)-mark)),work/'wait-visible.ppm')
        files+=files[-1:]*int(len(files)*.14)
        encode(files,name,seconds)
        print(name,'finished',ok,flush=True)
if __name__=='__main__':
    for arg in sys.argv[1:]:
        if arg=='build':build()
        else:scene(arg)

