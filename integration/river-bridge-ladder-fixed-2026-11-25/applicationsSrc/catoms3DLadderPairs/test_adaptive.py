"""Run the SAME executable against physical environment/resource changes.

The evaluator reads configuration ground truth only AFTER execution, to check
cells/grounding/history. It never supplies targets or assignments to the robot.
"""
import collections
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import shutil
import signal
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
BIN=ROOT/'applicationsBin/catoms3DLadderPairs'
OUT=Path(os.environ.get('CATOMS_EVIDENCE_DIR',BIN/'adaptive-evidence')).resolve()
results={}
active_source=(Path(__file__).with_name('AutonomousAssembly.cpp')).read_text()
robot_methods=active_source[active_source.index('AutonomousAssembly::AutonomousAssembly'):]
robot_methods=robot_methods.replace('Catoms3DWorld::getWorld()->getCamera()', 'presentationCamera')
assert not re.search(r'getWorld\(|getMap\(|getBlockById\(',robot_methods),'planner global world dependency'
assert not re.search(r'self->position\s*=(?!=)|setPositionAndOrientation|Teleportation|TranslationStart',active_source),'forbidden relocation'
assert 'sendWirelessMessage(p,radioRange,1000,0)' in active_source
assert 'ObservationRadio::broadcast' not in active_source,'application radio substitute still active'

def position(text):return tuple(map(int,text.strip('()').split(',')))
def fields(line):return dict(re.findall(r'(\w+)=([^\s]+)',line))
def input_hashes(config):
    root=config.getroot()
    def digest(value):
        return hashlib.sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()
    task=dict(root.find('task').attrib)
    environment=root.find('environment')
    sites=[node.attrib for node in environment.findall('accessSite')]
    terrain=[(node.tag,node.attrib) for node in environment if node.tag!='accessSite']
    settings={key:task.pop(key,None) for key in ('sensorRange','wirelessRange')}
    settings.update(seed=12345, grid=root.get('gridSize'),
                    customization=ET.tostring(root.find('customization'),encoding='unicode'))
    blocks=root.find('blockList')
    return dict(settings=digest(settings),objective=digest([task,sites]),
                initial=digest([blocks.attrib,[node.attrib for node in blocks]]),
                terrain=digest(terrain))
def adjacent(a,b):
    dx,dy,dz=(y-x for x,y in zip(a,b))
    if dz==0:return abs(dx)+abs(dy)==1
    low=-1 if a[2]%2==0 else 0
    return abs(dz)==1 and low<=dx<=low+1 and low<=dy<=low+1

def city_ladder_envelope(block_list,cells,solids):
    scale=position(block_list.get('blockSize'))
    radius=scale[0]/2
    tolerance=radius*0.001
    def world(cell):
        x,y,z=cell
        offset=1 if z%2 else 0.5
        return ((x+offset)*scale[0],(y+offset)*scale[1],
                (z+0.5)*scale[2]/math.sqrt(2))
    top=max(cell[2] for cell in cells)
    tips=[world(cell) for cell in cells if cell[2]==top]
    assert len(tips)==2
    same_roof=False
    min_clearance=math.inf
    for low,high in solids:
        x0,y0,_=world(low)
        x1,y1,z1=world(high)
        lo=(x0-radius,y0,0)
        hi=(x1+radius,y1+radius,z1+scale[2]/(2*math.sqrt(2)))
        for cell in cells:
            center=world(cell)
            surface=tuple(min(b,max(a,v)) for a,v,b in zip(lo,center,hi))
            clearance=math.dist(center,surface)-radius
            assert clearance>=-tolerance, ('rendered solid penetration',cell,clearance)
            min_clearance=min(min_clearance,clearance)
        if all(abs(y0-y-radius)<=tolerance and lo[0]<=x<=hi[0]
               and 0<=hi[2]-z<=radius for x,y,z in tips):
            same_roof=True
    assert same_roof, ('tips do not meet the same roof face',tips)
    return min_clearance

def evaluate(config,text):
    block_list=config.getroot().find('blockList')
    blocks=block_list.findall('block')
    cells={i+1:tuple(map(int,b.get('position').split(','))) for i,b in enumerate(blocks)}
    original=dict(cells)
    orientations={i+1:int(b.get('orientation','0')) for i,b in enumerate(blocks)}
    original_orientations=dict(orientations)
    arrivals={}
    source_subsets={}
    source_checks=0
    stage_cells=dict(cells)
    stage_orientations=dict(orientations)
    stage_history_base=0
    gaps=[];solids=[]
    environment=config.getroot().find('environment')
    if environment is not None:
        for solid in environment.findall('solid'):
            solids.append((position(solid.get('min')),position(solid.get('max'))))
        for gap in environment.findall('gap'):
            gaps.append((tuple(map(int,gap.get('min').split(','))),tuple(map(int,gap.get('max').split(',')))))
    def grounded(p):return p[2]==0 and not any(lo[0]<=p[0]<=hi[0] and lo[1]<=p[1]<=hi[1] for lo,hi in gaps)
    starts={};acks=collections.Counter();confirms=collections.Counter();complete_acks=collections.Counter();native=set();completed=0;reverse=0
    team_of={};targets={};forward=[];verifies=[];selections=[];restorations=0;wireless_receives=0;external_detachments=0
    city=config.getroot().find('task').get('mission')=='cityRiver'
    city_milestones=[]
    crossing_rejections={}
    far_bank_modules=None
    bridge_modules=set()
    relay_fault=None
    roof_route_steps=None
    river_banks=None
    roof_gaps=None
    rendered_solid_clearance=None
    rail_feet=set()
    first_building_approach=None
    front_deviation=None
    routed_beyond_direct_range=0
    radio_range=int(config.getroot().find('task').get('wirelessRange','4'))
    def radio_distance_squared(a,b):
        return sum((x-y)**2 for x,y in zip(cells[a],cells[b]))
    if city:
        line=sorted(cells,key=lambda module:cells[module],reverse=True)
        assert len(line)==40 and all(grounded(cells[module]) for module in line)
        assert len({cells[module][1:] for module in line})==1
        assert all(adjacent(cells[a],cells[b]) for a,b in zip(line,line[1:]))
        for a,b in zip(line[::2],line[1::2]):
            assert adjacent(cells[a],cells[b])
            team_of[a]=b;team_of[b]=a

    def has_ground_paths(state):
        reached={i for i,p in state.items() if grounded(p)}
        while True:
            newer=reached|{i for i,p in state.items() if any(adjacent(p,state[j]) for j in reached)}
            if newer==reached:break
            reached=newer
        return len(reached)==len(state)
    def connected_subset(members):
        if not members:return True
        reached={members[0]}
        while True:
            newer=reached|{i for i in members if any(adjacent(cells[i],cells[j]) for j in reached)}
            if newer==reached:return len(reached)==len(members)
            reached=newer
    for line in text.splitlines():
        f=fields(line)
        if ' INITIAL_POSE ' in line:
            robot=int(f['robot'])
            assert cells[robot]==position(f['position'])
            assert orientations[robot]==int(f['orientation'])
        elif ' STAGE_BEGIN ' in line:
            stage_cells=dict(cells)
            stage_orientations=dict(orientations)
            stage_history_base=int(f['historyBase'])
            assert stage_history_base==len(forward), ('stage journal mismatch',line,len(forward))
        elif ' STAGE_POSE ' in line:
            robot=int(f['robot'])
            assert stage_cells[robot]==position(f['position'])
            assert stage_orientations[robot]==int(f['orientation'])
        elif ' WIRE_RX ' in line:
            assert int(f['faces'])==12,('radio polluted physical faces',line)
            wireless_receives+=1
        elif city and ' RADIO_REPORT_ROUTE ' in line and not starts and completed==0:
            path=list(map(int,f['path'].split('-')))
            assert path[0]==int(f['source']) and path[-1]==1
            assert len(path)==len(set(path))==1+int(f['hops'])
            assert all(radio_distance_squared(a,b)<=radio_range**2 for a,b in zip(path,path[1:]))
            if radio_distance_squared(path[0],path[-1])>radio_range**2:
                routed_beyond_direct_range+=1
        elif ' CITY_CROSSING_REJECTED ' in line:
            crossing_rejections[int(f['row'])]=f['reason']
        elif ' RIVER_DETECTED ' in line:
            river_banks=(position(f['near']),position(f['far']))
            near,far=river_banks
            assert grounded(near) and grounded(far) and near[1:]==far[1:]
            assert all(not grounded((x,near[1],0)) for x in range(near[0]+1,far[0]))
            city_milestones.append('river_detected')
        elif ' CITY_BRIDGE_COMPLETED' in line:
            near,far=river_banks
            span={(x,near[1],0) for x in range(near[0],far[0]+1)}
            bridge_modules={module for module,cell in cells.items() if cell in span}
            assert {cells[module] for module in bridge_modules}==span
            assert len(bridge_modules)==4 and all(team_of[module] in bridge_modules for module in bridge_modules)
            city_milestones.append('bridge_completed')
        elif ' CITY_FAR_BANK_VERIFIED ' in line:
            assert len(bridge_modules)==4
            assert len(cells)==int(f['modules'])==40
            assert all(grounded(cell) and cell[0]>=river_banks[1][0] for cell in cells.values())
            far_bank_modules=len(cells)
            city_milestones.append('far_bank')
        elif ' CITY_BUILDING_REACHED ' in line:
            assert grounded(position(f['approach'])) and position(f['approach']) in rail_feet
        elif city and ' ROOF_WORLD_CONTACT ' in line:
            roof_gaps=[float(f['leftGap']),float(f['rightGap'])]
        elif city and ' LADDER_FRONT_PROJECTION ' in line:
            front_deviation=max(float(f[key]) for key in
                ('leftRailDiameters','rightRailDiameters','rungDiameters'))
        elif ' LADDER_COMPLETE ' in line and city:
            assert [int(f[key]) for key in ('assembled','rails','yellow','rungs','landingContacts')]==[40,28,12,4,2]
            assert roof_gaps is not None and max(map(abs,roof_gaps))<=0.005
            assert front_deviation is not None and front_deviation<0.20
            layers=collections.Counter(cell[2] for cell in cells.values())
            assert set(layers)==set(range(14))
            assert sorted(layers.values())==[2]*10+[5]*4
            rung_levels=sorted(z for z,n in layers.items() if n==5)
            assert all(b-a>1 for a,b in zip(rung_levels,rung_levels[1:]))
            rendered_solid_clearance=city_ladder_envelope(block_list,cells.values(),solids)
            city_milestones.append('ladder_completed')
        elif ' TRAVELER_ROUTE_VERIFIED ' in line and city and f['strategy']=='LADDER':
            roof_route_steps=int(f['steps'])
            city_milestones.append('roof_route_verified')
        elif ' RELAY_FAULT_START ' in line:
            assert relay_fault is None and city_milestones==['river_detected','bridge_completed']
            start=int(line.split()[0])
            relay_fault=dict(tx=int(f['tx']), seq=int(f['seq']), start=start, end=int(f['end']),
                             receiver=int(f['receiver']), relay=int(f['relay']),
                             dropped=0, grant_retries=0, recovery=None, safe_stop=None)
            assert 0<int(f['lastBeacon'])<start<relay_fault['end']
        elif ' RELAY_FAULT_DROP ' in line:
            assert relay_fault is not None
            assert {int(f['receiver']),int(f['via'])}=={relay_fault['receiver'],relay_fault['relay']}
            assert relay_fault['start']<=int(line.split()[0])<relay_fault['end']
            relay_fault['dropped']+=1
        elif ' RADIO_RETRY ' in line and relay_fault and int(f['seq'])==relay_fault['seq'] and f['module']=='1':
            relay_fault['grant_retries']+=1
        elif ' RELAY_FAULT_GRANT_RESTORED ' in line:
            assert relay_fault and int(f['tx'])==relay_fault['tx']
            relay_fault['recovery']=int(line.split()[0])-relay_fault['start']
            relay_fault['recovered_via']=int(f['via'])
        elif ' BLOCKED robot=1 reason=communication_or_motion_timeout ' in line and relay_fault:
            if int(f['tx'])==relay_fault['tx']:
                relay_fault['safe_stop']=int(line.split()[0])-relay_fault['start']
        elif ' SELECT ' in line:selections.append(f['strategy'])
        elif ' ASSIGN ' in line:
            a,b=int(f['a']),int(f['b'])
            if city: assert team_of[a]==b and team_of[b]==a, ('city pair reassigned',a,b)
            team_of[a]=b;team_of[b]=a
            targets[a]=position(f['ga']);targets[b]=position(f['gb'])
            if city and f['role']=='LADDER_RAIL':
                rail_feet.update(cell for cell in (targets[a],targets[b]) if grounded(cell))
        elif ' SOURCE_REMAINDER ' in line:
            tx=int(f['tx'])
            members=tuple(sorted(map(int,f['members'].split(',')))) if f['members']!='-' else ()
            assert f['connected']=='1'
            assert len(members)==len(set(members)) and all(i in cells for i in members)
            assert connected_subset(members), ('disconnected declared source remainder',tx,members)
            assert tx not in source_subsets, ('duplicate source authorization',tx)
            source_subsets[tx]=members
            source_checks+=1
        elif ' APPROVAL ' in line:acks[(int(f['tx']),int(f['kind']))]+=1
        elif ' ATTACH_CONFIRM ' in line:
            assert int(f['physicalFace'])<12
            confirms[int(f['tx'])]+=1
        elif ' COMPLETE_ACK_RX ' in line:
            assert int(f['physicalFace'])<12
            complete_acks[int(f['tx'])]+=1
        elif ' NATIVE_ROTATION ' in line:
            assert 0<=int(f['from'])<12 and 0<=int(f['to'])<12,('invalid native connector metadata',line)
            native.add(int(f['tx']))
        elif ' PIVOT_START ' in line:
            tx=int(f['tx']);moving=int(f['moving']);pivot=int(f['pivot'])
            assert not starts, ('overlapping motion in serialized controller', tx, starts)
            if relay_fault and relay_fault['recovery'] is None:
                assert tx<relay_fault['tx'], ('pivot before faulted grant was delivered',tx)
            source,dest=position(f['source']),position(f['dest'])
            assert cells[moving]==source,(moving,source,cells[moving])
            assert dest not in cells.values(),('occupied',dest)
            if city:
                assert not any(all(a<=p<=b for a,p,b in zip(lo,dest,hi)) for lo,hi in solids), ('solid cell',tx,dest)
            assert adjacent(source,cells[pivot]),('missing anchor',tx)
            assert has_ground_paths({i:p for i,p in cells.items() if i!=moving}),('pivot depends on moving Catom for ground support',tx)
            assert acks[(tx,9)]==acks[(tx,11)]==1,('approvals',tx)
            source_orientation=int(f['sourceOrientation'])
            destination_orientation=int(f['destinationOrientation'])
            assert source_orientation==orientations[moving], ('stale source orientation',tx)
            assert 0<=destination_orientation<24, ('missing expected orientation',tx)
            assert tx not in starts, ('duplicate actual start',tx)
            assert tx in source_subsets, ('missing source-remainder check',tx)
            members=source_subsets.pop(tx)
            assert moving not in members and team_of[moving] not in members, ('departing pair included in source remainder',tx)
            assert connected_subset(members), ('source changed after authorization',tx)
            starts[tx]=(moving,pivot,source,dest,source_orientation,destination_orientation,members)
        elif ' ARRIVAL_POSE ' in line:
            tx=int(f['tx'])
            assert tx in starts, ('arrival without native start',tx)
            moving,pivot,source,dest,source_orientation,destination_orientation,members=starts[tx]
            assert int(f['moving'])==moving
            assert position(f['position'])==dest
            assert int(f['orientation'])==int(f['expectedOrientation'])==destination_orientation
            assert tx not in arrivals, ('duplicate arrival',tx)
            arrivals[tx]=destination_orientation
        elif ' EXTERNAL_DETACH ' in line:
            assert team_of[int(f['moving'])]!=int(f['neighbour']),('partner detached',line)
            external_detachments+=1
        elif ' PIVOT_VERIFIED ' in line:
            tx=int(f['tx']);assert tx in native
            assert confirms[tx]==complete_acks[tx]==1,('endpoint confirmation',tx)
            record=starts.pop(tx);moving,pivot,source,dest,source_orientation,destination_orientation,members=record
            assert arrivals.pop(tx)==destination_orientation, ('completion without actual pose check',tx)
            cells[moving]=dest;assert len(set(cells.values()))==len(cells)
            orientations[moving]=destination_orientation
            for a,b in team_of.items():assert adjacent(cells[a],cells[b]),('broken pair',tx,a,b)
            assert has_ground_paths(cells),('ungrounded component',tx)
            if f['reverse']=='1':
                assert forward,('reverse stack empty',tx)
                m,p,s,d,so,do,original_members=forward.pop()
                assert record==(m,p,d,s,do,so,original_members),('inverse pose/source mismatch',tx,record,(m,p,d,s,do,so,original_members))
                reverse+=1
            else:forward.append(record)
            completed+=1
            if city and first_building_approach is None and dest in rail_feet:
                assert 'far_bank' in city_milestones
                first_building_approach={'module':moving,'cell':dest,'pivot':tx}
                city_milestones.append('building_reached')
        elif ' VERIFY ' in line:
            assert f['targetMatched']=='1'
            assert set(cells.values())==set(targets.values()),('target cells do not match actual motions',cells,targets)
            for a,b in team_of.items():assert {cells[a],cells[b]}=={targets[a],targets[b]},('wrong team target',a,b)
            verifies.append(f['strategy'])
        elif ' RESTORATION ' in line:
            assert f.get('scope')=='STAGE' and f.get('exact')=='1'
            assert cells==stage_cells and orientations==stage_orientations
            assert len(forward)==stage_history_base
            restorations+=1
        elif ' MISSION_RESTORED ' in line:
            assert f.get('exact')==f.get('positions')==f.get('orientations')=='1'
            assert cells==original and orientations==original_orientations and not forward
            restorations+=1
    assert not starts and not arrivals,('unfinished native pivot',starts,arrivals)
    if city and ' MISSION ' in text:
        assert routed_beyond_direct_range>0
        assert city_milestones==['river_detected','bridge_completed','far_bank',
            'building_reached','ladder_completed','roof_route_verified'],city_milestones
    if relay_fault:
        assert relay_fault['dropped'] and relay_fault['grant_retries']
        assert relay_fault['recovery'] is not None or relay_fault['safe_stop'] is not None
    return dict(selections=selections,verified_structures=verifies,native_pivots=completed,
                city_milestones=city_milestones,first_building_approach=first_building_approach,
                crossing_row=river_banks[0][1] if river_banks else None,
                crossing_rejections=crossing_rejections,far_bank_modules=far_bank_modules,
                recovered_bridge_modules=sorted(bridge_modules) if far_bank_modules else [],
                relay_fault=relay_fault, unauthorized_pivots=0,
                roof_route_steps=roof_route_steps,
                roof_gaps=roof_gaps,rendered_solid_clearance=rendered_solid_clearance,
                front_deviation=front_deviation,routed_beyond_direct_range=routed_beyond_direct_range,
                reverse_pivots=reverse,restorations=restorations,
                exact_original_cells=(cells==original),exact_original_orientations=(orientations==original_orientations),physical_partner_breaks=0,
                source_connectivity_checks=source_checks,
                partner_approvals=sum(n for (tx,k),n in acks.items() if k==9),
                support_approvals=sum(n for (tx,k),n in acks.items() if k==11),
                completion_confirmations=sum(complete_acks.values()),wireless_receives=wireless_receives,
                external_detachments=external_detachments,
                release_rollbacks=text.count(' EXTERNAL_RELEASE_ROLLBACK '),
                operator_use_confirmations=text.count('source=USER_OR_TEST_DRIVER'),
                automatic_route_confirmations=text.count('source=TRAVELER_ROUTE_PROBE')-
                    text.count('purpose completion source=TRAVELER_ROUTE_PROBE'))

if len(sys.argv)==4 and sys.argv[1]=='--audit-run':
    config=ET.parse(sys.argv[2])
    print(json.dumps(evaluate(config,Path(sys.argv[3]).read_text()),indent=2))
    sys.exit(0)

def bounded_process(command,cwd,settings,log,timeout):
    """Bound one simulator and all its isolated native-planner descendants."""
    process=subprocess.Popen(command,cwd=cwd,env=settings,stdout=log,stderr=subprocess.STDOUT,
                             start_new_session=(os.name=='posix'))
    try:
        return process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        if os.name=='posix':
            try:os.killpg(process.pid,signal.SIGTERM)
            except ProcessLookupError:pass
        else:process.terminate()
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            if os.name=='posix':
                try:os.killpg(process.pid,signal.SIGKILL)
                except ProcessLookupError:pass
            else:process.kill()
            process.wait()
        raise


def run(name,base,change=None,env=None,expected=None,complete=False):
    folder=OUT/name;folder.mkdir(exist_ok=True)
    tree=ET.parse(BIN/base)
    if change:change(tree.getroot())
    config=folder/'input.xml';tree.write(config)
    settings=dict(os.environ)
    settings['CATOMS_NATIVE_PLANNER']=str(BIN/'nativePairPlanner')
    if complete:
        settings['CATOMS_TEST_COMPLETE_PURPOSE']='1'
        settings['CATOMS_TEST_RESTORE_AFTER_MISSION']='1' # explicit test-operator cleanup, not a task decision
    if env:settings.update(env)
    # Keep high-frequency trace/hypothesis I/O on Linux's local temporary
    # filesystem under WSL, then preserve the useful evidence in OUT.
    with tempfile.TemporaryDirectory(prefix='catoms-regression-') as temporary:
        (folder/'working-directory.txt').write_text(temporary+'\n')
        with (folder/'runtime.log').open('w') as log:
            try:
                returncode=bounded_process([str(BIN/'catoms3DLadderPairs'),'-t','-a','12345','-c',str(config)],
                                           temporary,settings,log,
                                           int(settings.get('CATOMS_TEST_TIMEOUT','900' if tree.getroot().find('task').get('mission')=='cityRiver' else '120')))
            finally:
                trace=Path(temporary)/'autonomous_trace.log'
                if trace.exists():shutil.copyfile(trace,folder/'autonomous_trace.log')
    text=(folder/'autonomous_trace.log').read_text()
    blocked=' BLOCKED robot=1 ' in text
    assert returncode==(2 if blocked else 0),(name,returncode,text[-2000:])
    report=evaluate(tree,text)
    runtime=re.sub(r'\x1b\[[0-9;]*m','',(folder/'runtime.log').read_text())
    native_stat=re.search(r'Number of motions processed:\s*(\d+)',runtime)
    assert native_stat and int(native_stat[1])==report['native_pivots'],(name,'native statistics do not match verified trace motions')
    report['native_motion_statistic']=int(native_stat[1])
    message_stat=re.search(r'Number of messages processed:\s*(\d+)',runtime)
    if message_stat:report['processed_messages']=int(message_stat[1])
    if expected:
        assert expected in text,(name,expected,text[-1000:])
    if complete:assert 'MISSION all_task_sites_observed_and_externally_completed' in text,name
    report['outcome']='BLOCKED' if blocked else 'RESTORED' if ' MISSION_RESTORED ' in text else 'COMPLETED' if complete else 'WAIT_PURPOSE'
    report['process_exit']=returncode
    report['expected_marker']=expected
    report['simulation_seed']=12345
    report['input_sha256']=input_hashes(tree)
    report['input_sha256']['controller']=hashlib.sha256(active_source.encode()).hexdigest()
    (folder/'evaluation.json').write_text(json.dumps(report,indent=2))
    results[name]=report
    print(name,json.dumps(report),flush=True)
    return text,report

def test_wireless_isolation():
    folder=OUT/'isolated_typed_wireless'
    folder.mkdir(exist_ok=True)
    tree=ET.parse(BIN/'adaptive_climb.xml')
    blocks=tree.getroot().find('blockList')
    for block in list(blocks):blocks.remove(block)
    # Grid edge exercises clipping; all three Catoms are nonadjacent in FCC.
    for cell in ('0,0,0','2,0,0','0,3,0'):
        ET.SubElement(blocks,'block',{'position':cell})
    config=folder/'input.xml'
    tree.write(config)
    log_path=folder/'runtime.log'
    with log_path.open('w') as log:
        result=subprocess.run([str(BIN/'wirelessIsolationProbe'),'-t','-a','12345','-c',str(config)],
                              cwd=folder,stdout=log,stderr=subprocess.STDOUT,timeout=20)
    lines=log_path.read_text().splitlines()
    assert result.returncode==0,log_path
    before=[fields(line) for line in lines if line.startswith('PROBE BEFORE ')]
    after=[fields(line) for line in lines if line.startswith('PROBE AFTER ')]
    sent=[fields(line) for line in lines if line.startswith('PROBE SEND ')]
    received=[fields(line) for line in lines if line.startswith('PROBE RECEIVE ')]
    assert sorted(row['id'] for row in before)==['1','2','3'],before
    assert all(row['faces']=='12' and row['physical']==row['pivots']=='0' for row in before),before
    assert after==[next(row for row in before if row['id']=='2')]*2,after
    assert [(row['id'],row['payload']) for row in sent]==[('1','7101'),('1','7102')],sent
    assert [(row['id'],row['sender'],row['payload'],row['sameInterface']) for row in received]==[
        ('2','1','7101','1'),('2','1','7102','1')],received
    assert [int(r['time'])-int(s['time']) for s,r in zip(sent,received)]==[1512,2024],received
    print('isolated_typed_wireless',json.dumps(received),flush=True)

def run_adaptive_suite():
    test_wireless_isolation()
    run('climb','adaptive_climb.xml',expected='VERIFY strategy=CLIMB_FRAME')
    def require_full_ladder(root):
        root.find('task').set('ladderProfile','full')
    short_trace,short_report=run('reject_short_full_ladder','adaptive_climb.xml',require_full_ladder,
                                expected='full_ladder_requires_even_landing_height_at_least_14')
    assert short_report['native_pivots']==0 and short_report['outcome']=='BLOCKED'
    assert ' LADDER_COMPLETE ' not in short_trace
    _,ground=run('ground','adaptive_ground.xml',expected='VERIFY strategy=NO_CONSTRUCTION')
    assert ground['native_pivots']==0 and ground['exact_original_cells']
    bridge_trace,bridge=run('bridge','adaptive_bridge.xml',expected='VERIFY strategy=BRIDGE')
    def remove_gap(root):
        environment=root.find('environment')
        for gap in list(environment.findall('gap')):environment.remove(gap)
    _,without_gap=run('same_goal_without_gap','adaptive_bridge.xml',remove_gap,expected='VERIFY strategy=NO_CONSTRUCTION')
    assert without_gap['native_pivots']==0 and without_gap['exact_original_cells']
    for section in ('settings','objective','initial','controller'):
        assert bridge['input_sha256'][section]==without_gap['input_sha256'][section],section
    assert bridge['input_sha256']['terrain']!=without_gap['input_sha256']['terrain']
    
    def hidden_solid(root):
        ET.SubElement(root.find('environment'),'solid',{'min':'23,19,0','max':'23,19,2'})
    hidden_trace,_=run('hidden_terrain','adaptive_bridge.xml',hidden_solid,expected='VERIFY strategy=BRIDGE')
    def decision_evidence(trace):
        markers=(' OBSERVATION ',' TASK_REQUIREMENT ',' CANDIDATE ',' SELECT ',' ASSIGN ')
        return [line for line in trace.splitlines() if any(marker in line for marker in markers)]
    assert decision_evidence(bridge_trace)==decision_evidence(hidden_trace),'hidden terrain affected knowledge or decisions'
    def default_observation_ranges(root):
        task=root.find('task')
        del task.attrib['sensorRange']
        del task.attrib['wirelessRange']
        # A site four cells beyond the last observer must remain undiscovered.
        root.find('environment').find('accessSite').set('position','13,5,0')
    text,_=run('default_observation_ranges','adaptive_ground.xml',default_observation_ranges,
               expected='incomplete_environmental_knowledge')
    assert ' SELECT ' not in text
    def reversed_ids(root):
        blocks=root.find('blockList');items=list(blocks)
        for b in items:blocks.remove(b)
        for b in reversed(items):blocks.append(b)
    run('id_permutation','adaptive_climb.xml',reversed_ids,expected='VERIFY strategy=CLIMB_FRAME')
    def nonzero_orientation(root):
        for block in root.find('blockList'):block.set('orientation','6')
    _,nonzero=run('nonzero_orientation_return','adaptive_climb.xml',nonzero_orientation,complete=True)
    assert nonzero['exact_original_cells'] and nonzero['exact_original_orientations']
    assert nonzero['reverse_pivots']>0 and nonzero['outcome']=='RESTORED'
    _,mission=run('mission','adaptive_mission.xml',complete=True)
    assert mission['selections']==['CLIMB_FRAME','BRIDGE'] and mission['restorations']==2
    text,retained=run('mission_retains_final','adaptive_mission.xml',complete=True,env={'CATOMS_TEST_RESTORE_AFTER_MISSION':'0'})
    assert retained['restorations']==1 and not retained['exact_original_cells']
    assert text.index('EXTERNAL_PURPOSE_COMPLETION')<text.index('REASSESS_DECISION')
    last_use=text.rindex('EXTERNAL_PURPOSE_COMPLETION')
    assert ' PIVOT_START ' not in text[last_use:],'final structure automatically dismantled'
    
    def ground_first(root):
        environment=root.find('environment')
        environment.findall('accessSite')[1].set('position','6,8,0')
        environment.remove(environment.find('gap'))
    _,changed=run('mission_changed_order','adaptive_mission.xml',ground_first,complete=True)
    assert changed['selections']==['NO_CONSTRUCTION','CLIMB_FRAME'],changed
    
    # A supported traveler detour must not cause pointless Catom wandering.
    def gap_detour(root):root.find('environment').findall('accessSite')[1].set('position','4,7,0')
    _,detour=run('detour_no_construction','adaptive_mission.xml',gap_detour,expected='VERIFY strategy=NO_CONSTRUCTION')
    assert detour['native_pivots']==0
    
    def insufficient(root):
        blocks=root.find('blockList')
        for b in list(blocks)[4:]:blocks.remove(b)
        root.find('task').set('availableModules','4')
    run('insufficient','adaptive_climb.xml',insufficient,expected='insufficient_modules')
    def higher_goal(root):root.find('environment').find('accessSite').set('position','6,8,4')
    run('measured_height_budget','adaptive_climb.xml',higher_goal,expected='insufficient_modules')
    run('wireless_range','adaptive_climb.xml',lambda r:r.find('task').set('wirelessRange','0'),expected='wireless_collection_timeout')
    run('unknown_space','adaptive_climb.xml',lambda r:r.find('task').set('sensorRange','1'),expected='incomplete_environmental_knowledge')
    run('missing_approval','adaptive_climb.xml',env={'CATOMS_TEST_DROP_SUPPORT_ACK':'1'},expected='communication_or_motion_timeout')
    run('duplicate_requests','adaptive_climb.xml',env={'CATOMS_TEST_DUPLICATE_PHYSICAL':'1'},expected='VERIFY strategy=CLIMB_FRAME')
    run('duplicate_mission','adaptive_mission.xml',env={'CATOMS_TEST_DUPLICATE_PHYSICAL':'1'},complete=True)
    text,_=run('stale_requests','adaptive_climb.xml',env={'CATOMS_TEST_STALE_PHYSICAL':'1'},expected='VERIFY strategy=CLIMB_FRAME')
    assert 'STALE_PHYSICAL_IGNORED' in text
    text,_=run('stale_offers','adaptive_climb.xml',env={'CATOMS_TEST_STALE_OFFERS':'1'},expected='VERIFY strategy=CLIMB_FRAME')
    assert 'STALE_OFFER_IGNORED' in text
    text,_=run('detach_while_in_use','adaptive_climb.xml',env={'CATOMS_TEST_DETACH_WHILE_IN_USE':'1'},expected='REVERSE_REJECTED reason=external_traveler_clearance_not_confirmed')
    assert 'reverse=1' not in text and 'EXTERNAL_PURPOSE_COMPLETION' not in text
    text,_=run('release_rollback','adaptive_climb.xml',env={'CATOMS_TEST_REJECT_AFTER_RELEASE':'1'},expected='injected_native_rejection_after_external_release')
    assert 'EXTERNAL_RELEASE_ROLLBACK' in text
    
    def blocked(root):ET.SubElement(root.find('environment'),'solid',{'min':'0,4,1','max':'18,6,1'})
    run('blocked_motion','adaptive_climb.xml',blocked,expected='no_native_pivot_offered')
    
    # A minimal range delivery test has no physical connector between its two nodes.
    def isolated(root):
        blocks=root.find('blockList')
        for b in list(blocks):blocks.remove(b)
        ET.SubElement(blocks,'block',{'position':'4,5,0'})
        ET.SubElement(blocks,'block',{'position':'8,5,0'})
        root.find('task').set('availableModules','2')
    text,_=run('wireless_non_neighbour','adaptive_climb.xml',isolated,expected='WIRE_RX receiver=1 source=2 via=2 faces=12')
    assert ' PIVOT_START ' not in text
    def radio_at(root,radius,delta=(4,0)):
        isolated(root)
        root.find('task').set('wirelessRange',str(radius))
        root.find('blockList').findall('block')[1].set('position',f'{4+delta[0]},{5+delta[1]},0')
    run('wireless_boundary','adaptive_climb.xml',lambda r:radio_at(r,4),expected='WIRE_RX receiver=1 source=2 via=2 faces=12')
    def default_radio_outside(root):
        radio_at(root,4,(5,0))
        del root.find('task').attrib['wirelessRange']
    text,_=run('default_radio_outside','adaptive_climb.xml',default_radio_outside,
               expected='wireless_collection_timeout')
    assert ' WIRE_RX ' not in text,'default radio reached beyond four cells'
    text,_=run('wireless_outside','adaptive_climb.xml',lambda r:radio_at(r,3),expected='wireless_collection_timeout')
    assert ' WIRE_RX ' not in text,'out-of-range delivery'
    text,_=run('wireless_sphere_outside','adaptive_climb.xml',lambda r:radio_at(r,4,(3,3)),expected='wireless_collection_timeout')
    assert ' WIRE_RX ' not in text,'radio radius incorrectly uses a cube'
    run('wireless_sphere_inside','adaptive_climb.xml',lambda r:radio_at(r,5,(3,3)),expected='WIRE_RX receiver=1 source=2 via=2 faces=12')
def write_report():
    print('Selected runtime cases passed independent execution-trace assertions.',flush=True)
    (OUT/'summary.json').write_text(json.dumps(results,indent=2))
    (OUT/'binary-sha256.txt').write_text(hashlib.sha256((BIN/'catoms3DLadderPairs').read_bytes()).hexdigest()+'\n')
    report=['# Runtime validation', '',
            'Generated from actual runs and independent primitive-trace assertions.', '',
            '| Case | Selected strategies | Native pivots | Reverse pivots | Exact restorations | Outcome |',
            '|---|---|---:|---:|---:|---|']
    for name,result in results.items():
        report.append('| '+name+' | '+', '.join(result['selections'])+' | '+str(result['native_pivots'])+
                      ' | '+str(result['reverse_pivots'])+' | '+str(result['restorations'])+' | '+result['outcome']+' |')
    report+=['', 'Checked independently: position/orientation reconstruction and actual arrival records, unique occupied cells, intact pair geometry,',
             'stationary grounding with the moving module removed, grounded paths after pivots,',
             'two separate physical approvals, both endpoint confirmations, native rotation records,',
             'target cell sets, exact inverse poses and exact per-ID initial restoration when return is requested.', '',
             'Limits: this trace evaluator is not a mechanical force solver or an independent native swept-volume simulator.']
    (OUT/'validation.md').write_text('\n'.join(report)+'\n')


def check_fixtures():
    expected = ('adaptive_climb.xml', 'adaptive_ground.xml', 'adaptive_bridge.xml',
                'adaptive_mission.xml', 'city_river.xml', 'city_river_shifted.xml',
                'city_river_blocked_landing.xml', 'ladder_replacement.xml')
    for name in expected:
        root = ET.parse(BIN/name).getroot()
        assert root.tag == 'world' and root.find('task') is not None, name
        assert root.find('environment') is not None and root.find('blockList') is not None, name
        blocks = root.find('blockList').findall('block')
        cells = [position(b.get('position')) for b in blocks]
        assert len(cells) == len(set(cells)), ('duplicate initial occupancy', name)
        assert int(root.find('task').get('availableModules')) == len(blocks), name
    print(f'PASS packaged fixtures: {len(expected)} parseable scenes, unique initial cells and correct module inventories.', flush=True)


def run_city_suite(restore=False):
    if restore:
        text, report = run('city_full_return', 'city_river.xml', complete=True,
                           env={'CATOMS_TEST_RETURN_DELAY':'3000000'},
                           expected='MISSION_RESTORED exact=1 positions=1 orientations=1')
        assert report['exact_original_cells'] and report['exact_original_orientations']
        assert report['reverse_pivots'] > 0 and report['outcome'] == 'RESTORED'
        return
    for name, fixture in [('city_baseline', 'city_river.xml'),
                          ('city_shifted', 'city_river_shifted.xml'),
                          ('city_blocked_landing', 'city_river_blocked_landing.xml')]:
        text, report = run(name, fixture, complete=True,
                           env={'CATOMS_TEST_RESTORE_AFTER_MISSION':'0'},
                           expected='LADDER_COMPLETE')
        assert report['far_bank_modules'] == 40 and report['roof_route_steps'] > 0, name
        assert report['native_pivots'] > 0 and report['outcome'] == 'COMPLETED', name
        if name == 'city_blocked_landing':
            assert 21 in report['crossing_rejections'] and report['crossing_row'] != 21


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite', choices=('adaptive','city','city-return','all'), default='adaptive')
    parser.add_argument('--check-fixtures', action='store_true')
    parser.add_argument('--fixture', help='Run one packaged XML through the same independent trace evaluator')
    parser.add_argument('--expect', help='Required success or rejection marker for --fixture')
    parser.add_argument('--complete', action='store_true', help='Request explicit test-operator purpose completion and final restoration')
    args = parser.parse_args()
    check_fixtures()
    if args.check_fixtures:
        return
    OUT.mkdir(parents=True,exist_ok=True)
    if args.fixture:
        assert Path(args.fixture).name == args.fixture, 'Select a packaged fixture filename'
        run(Path(args.fixture).stem, args.fixture, expected=args.expect, complete=args.complete)
    else:
        if args.suite in ('adaptive','all'):
            run_adaptive_suite()
        if args.suite in ('city','all'):
            run_city_suite()
        if args.suite in ('city-return','all'):
            run_city_suite(restore=True)
    write_report()


if __name__ == '__main__':
    main()
