"""Collect real framebuffer captures and the final display validation results."""
from pathlib import Path
import hashlib
import json
import re
import struct
import zlib

root=Path('/mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master/integration/river-bridge-ladder-fixed-2026-11-25')
out=root/'test-results/live-safety-2026-12-06'
images=out/'screenshots'
images.mkdir(parents=True,exist_ok=True)

def chunk(kind,data):
    return struct.pack('!I',len(data))+kind+data+struct.pack('!I',zlib.crc32(kind+data)&0xffffffff)

def convert(source,destination):
    magic,comment,size,maximum,pixels=source.read_bytes().split(b'\n',4)
    assert magic==b'P6' and comment.startswith(b'# time:') and maximum==b'255'
    width,height=map(int,size.split())
    assert len(pixels)==width*height*3
    scanlines=b''.join(b'\0'+pixels[row*width*3:(row+1)*width*3] for row in range(height))
    png=b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('!IIBBBBB',width,height,8,2,0,0,0))
    png+=chunk(b'IDAT',zlib.compress(scanlines))+chunk(b'IEND',b'')
    destination.write_bytes(png)
    return {'file':str(destination.relative_to(root)),'width':width,'height':height,
            'frame_time':comment.decode(),'source':str(source.relative_to(root))}

log=(root/'live-safety-gui-final.log').read_text()
normal=Path(re.search(r'Run logs: (.+)',log)[1].strip())
blocked=root/'applicationsBin/safety-display-blocked-2026-12-06'
normal_trace=(normal/'autonomous_trace.log').read_text()
blocked_trace=(blocked/'autonomous_trace.log').read_text()
assert ' VERIFY strategy=CLIMB_FRAME ' in normal_trace
assert normal_trace.count(' PIVOT_START ')==23 and ' BLOCKED ' not in normal_trace
assert 'check=pivot state=BLOCKED' in blocked_trace and ' PIVOT_START ' not in blocked_trace
captures={}
for state,directory in [('wait',normal),('pass',normal),('blocked',blocked)]:
    source=directory/f'safety-{state}.ppm'
    assert source.exists(),source
    captures[state]=convert(source,images/f'safety-{state}.png')

display=json.loads((out/'live-safety-summary.json').read_text())
faults=json.loads((out/'safety-faults/summary.json').read_text())
mission=json.loads((out/'return/summary.json').read_text())['adaptive_mission']
assert all(case['passed'] for case in display+faults)
assert mission['outcome']=='RESTORED' and mission['exact_original_cells'] and mission['exact_original_orientations']
app=root/'applicationsSrc/catoms3DLadderPairs'
files=[app/name for name in ('AutonomousAssembly.cpp','liveSafety.h','liveSafetyRender.h','liveSafetyRender.cpp')]
files.append(root/'applicationsBin/catoms3DLadderPairs/catoms3DLadderPairs')
result={'date':'2026-12-06','runtime_cases_passed':len(display)+len(faults)+1,
        'display_cases':display,'dispatch_and_arrival_cases':faults,
        'mission_return':{'native_pivots':mission['native_pivots'],'reverse_pivots':mission['reverse_pivots'],
                          'exact_original_cells':True,'exact_original_orientations':True,'outcome':'RESTORED'},
        'gui_checks':{'normal_native_pivots':23,'normal_verified':True,'missing_support_blocked':True,'missing_support_native_starts':0},
        'captures':captures,'sha256':{str(path.relative_to(root)):hashlib.sha256(path.read_bytes()).hexdigest() for path in files}}
(out/'verification-summary.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({'runtime_cases_passed':result['runtime_cases_passed'],'screenshots':captures},indent=2))
