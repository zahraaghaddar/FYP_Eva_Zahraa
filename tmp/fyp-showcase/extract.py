from pathlib import Path
import xml.etree.ElementTree as ET
import json, re
BASE=Path('../../integration/river-bridge-ladder-fixed-2026-11-25')
F=BASE/'test-results'
OUT=Path('../../VisibleSim Demo - Zahraa and Eva')
for d in ['Videos','Images','Simulator screenshots']:(OUT/d).mkdir(exist_ok=True,parents=True)
def xyz(p):return list(map(int,p.strip('()').split(',')))
def fields(line):return dict(re.findall(r'(\w+)=([^\s]+)',line))
runs={}
for name,folder in dict(city='city-return/city_full_return',safety='display_normal',refused='display_missing_support',wait='obstacle_guided_bridge',detour='bridge_detour_return',repair='ladder_replacement',noreserve='no_reserve',swap='swapped_spares',stuck='bridge_target_occupied').items():
    src=F/folder if name=='city' else F/'ladder-replacement'/folder
    ev=json.loads((src/'evaluation.json').read_text())
    tree=ET.parse(src/'input.xml')
    start={i:xyz(b.get('position')) for i,b in enumerate(tree.findall('blockList/block'),1)}
    state=start.copy()
    events=[]
    moves=[]
    stages={}
    tags='CITY_BRIDGE_COMPLETED CITY_FAR_BANK_VERIFIED CITY_BRIDGE_RECOVERY_STARTED CITY_BUILDING_REACHED LADDER_COMPLETE TRAVELER_ROUTE_VERIFIED MISSION_RETURN_BEGIN MISSION_RESTORED SPARE_ASSIGNED MOTOR_FAILURE MOTOR_FAILURE_RECEIVED SPARE_ATTACHED OBSTACLE_ENTER OBSTACLE_WAIT OBSTACLE_CANCEL OBSTACLE_REPLAN OBSTACLE_DETOUR OBSTACLE_RESUME OBSTACLE_RETRACT BLOCKED VERIFY'.split()
    for line in (src/'autonomous_trace.log').open(encoding='utf8'):
        chunks=line.split(' ',2)
        if len(chunks)<2:continue
        tag=chunks[1].strip()
        if tag=='PIVOT_START':
            p=fields(line)
            mov,piv=int(p['moving']),int(p['pivot'])
            assert state[mov]==xyz(p['source'])
            assert xyz(p['dest']) not in state.values()
            step=[mov,piv,xyz(p['dest']),int(p['tx'])]
            moves.append(step)
            state[mov]=step[2]
        if tag=='PIVOT_VERIFIED':
            assert moves[-1][3]==int(fields(line)['tx'])
        if tag in tags:
            stages[tag]=len(moves)
            if name in ('city','repair','detour','wait'): print(name, len(moves),line.strip()[:128])
        if tag in ['APPROVAL','PIVOT_START','SAFETY_DISPLAY','SOURCE_REMAINDER','COMPLETE_ACK_RX','PIVOT_VERIFIED','ATTACH_CONFIRM','EXTERNAL_RELEASE','ASSIGN'] and (name in ('safety','refused','wait','repair','detour') or tag=='ASSIGN'):
            events.append([tag,fields(line)])
    assert len(moves)==ev['native_pivots']
    if ev['outcome']=='RESTORED':assert state==start
    print(name,len(moves),ev['outcome'],moves[:6] if name!='city' else '')
    if name=='safety': print('safety',start,events[:21])
    runs[name]=dict(start=start,moves=moves,stages=stages,events=events,report=ev)
Path('runs.json').write_text(json.dumps(runs))

