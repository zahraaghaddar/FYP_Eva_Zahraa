"""Collect completed runtime evidence; refuse stale binaries or source results."""
from pathlib import Path
import hashlib
import json
import re

root=Path(__file__).resolve().parents[1]
code=root/'applicationsSrc/catoms3DLadderPairs/AutonomousAssembly.cpp'
binary=root/'applicationsBin/catoms3DLadderPairs/catoms3DLadderPairs'
source_hash=hashlib.sha256(code.read_text(encoding='utf-8').encode()).hexdigest()
binary_hash=hashlib.sha256(binary.read_bytes()).hexdigest()
cases=[]
for category in ('adaptive','city','city-return'):
    folder=root/'test-results'/category
    reports=json.loads((folder/'summary.json').read_text())
    assert (folder/'binary-sha256.txt').read_text().strip()==binary_hash,(category,'stale binary')
    for name,report in reports.items():
        assert report['input_sha256']['controller']==source_hash,(category,name,'stale controller')
        output=re.sub(r'\x1b\[[0-9;]*m','',(folder/name/'runtime.log').read_text())
        native=re.search(r'Number of motions processed:\s*(\d+)',output)
        assert native and int(native[1])==report['native_pivots'],(name,'native statistics mismatch')
        assert report['unauthorized_pivots']==report['physical_partner_breaks']==0,name
        assert report['process_exit']==(2 if report['outcome']=='BLOCKED' else 0),name
        if report['outcome']=='RESTORED':
            assert report['exact_original_cells'] and report['exact_original_orientations'],name
            trace=(folder/name/'autonomous_trace.log').read_text()
            assert re.search(r'MISSION_RESTORED exact=1 positions=1 orientations=1 connectors=1 freshReports=\d+',trace),name
        cases.append({'category':category,'case':name,'outcome':report['outcome'],
                      'native_pivots':report['native_pivots'],'reverse_pivots':report['reverse_pivots'],
                      'process_exit':report['process_exit'],'sdk_motion_statistic':int(native[1]),
                      'source_checks':report['source_connectivity_checks'],
                      'exact_original_cells':report['exact_original_cells'],
                      'exact_original_orientations':report['exact_original_orientations'],
                      'evidence':str((folder/name).relative_to(root)).replace('\\','/')})

fault_folder=root/'test-results/adaptive/safety-faults'
faults=json.loads((fault_folder/'summary.json').read_text())
assert len(faults)==4 and all(row['passed'] for row in faults)
for row in faults:
    output=re.sub(r'\x1b\[[0-9;]*m','',(fault_folder/row['case']/'runtime.log').read_text())
    native=re.search(r'Number of motions processed:\s*(\d+)',output)
    assert native and int(native[1])==row['native_starts'],row['case']
units=(root/'unit-tests.log').read_text()
for marker in ('PASS mission history','PASS source safety','testFullLadderGeometry','7 parseable scenes','Ran 11 tests','OK'):
    assert marker in units,('unit evidence missing',marker)
assert 'Error ' not in units and 'FAILED' not in units
probe=root/'test-results/adaptive/isolated_typed_wireless/runtime.log'
assert probe.exists() and len(re.findall(r'^PROBE RECEIVE ',probe.read_text(),re.M))==2

summary={'date':'2026-11-25','controller_sha256':source_hash,'binary_sha256':binary_hash,
         'runtime_cases':len(cases),'additional_safety_exit_cases':len(faults),
         'fixture_integrity_checks':7,'trace_auditor_unit_tests':11,
         'cpp_helper_suites':['source connectivity','mission history','ladder geometry'],
         'isolated_typed_wireless_probe':'PASS','cases':cases,'safety_exit_cases':faults,
         'scope':'Native Catoms/lattice and modeled terrain; no force or human-load proof.'}
destination=root/'test-results/verification-summary.json'
destination.write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
print(f'PASS verified evidence: {len(cases)} scenario runs + {len(faults)} safety/exit runs; current binary/source; SDK motion statistics match.')
