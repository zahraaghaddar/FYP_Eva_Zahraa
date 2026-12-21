"""Live fail-closed acceptance tests for dispatch and orientation faults.

The arrival fault deliberately leaves a physically executed but unaccepted
movement, so it is separate from the complete-motion trace evaluator.
"""
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET
from test_adaptive import BIN, OUT, bounded_process, fields


CASES={
    'stale_dispatch':('CATOMS_TEST_STALE_DISPATCH','stale_participant_at_dispatch',0),
    'stop_before_dispatch':('CATOMS_TEST_BLOCK_BEFORE_DISPATCH','injected_stop_before_dispatch',0),
    'arrival_orientation':('CATOMS_TEST_ARRIVAL_ORIENTATION','native_orientation_mismatch',1),
}


def run_case(name,hook,reason,expected_starts):
    destination=OUT/'safety-faults'/name
    destination.mkdir(parents=True,exist_ok=True)
    config=destination/'input.xml'
    ET.parse(BIN/'adaptive_climb.xml').write(config)
    settings={**os.environ,hook:'1','CATOMS_NATIVE_PLANNER':str(BIN/'nativePairPlanner')}
    with tempfile.TemporaryDirectory(prefix='catoms-safety-fault-') as temporary:
        with (destination/'runtime.log').open('w') as log:
            try:
                status=bounded_process([str(BIN/'catoms3DLadderPairs'),'-t','-a','12345','-c',str(config)],
                                       temporary,settings,log,int(settings.get('CATOMS_TEST_TIMEOUT','120')))
            finally:
                trace=Path(temporary)/'autonomous_trace.log'
                if trace.exists():shutil.copyfile(trace,destination/'autonomous_trace.log')
    trace=(destination/'autonomous_trace.log').read_text()
    output=re.sub(r'\x1b\[[0-9;]*m','',(destination/'runtime.log').read_text())
    assert status==2,(name,status,trace[-2000:])
    assert reason in trace,(name,trace[-2000:])
    starts=[line for line in trace.splitlines() if ' PIVOT_START ' in line]
    assert len(starts)==expected_starts,(name,starts)
    assert ' PIVOT_VERIFIED ' not in trace, (name,'failed movement accepted')
    assert ' MISSION_RESTORED ' not in trace and ' VERIFY ' not in trace
    first_stop=trace.index(' BLOCKED ')
    assert ' PIVOT_START ' not in trace[first_stop:], (name,'movement started after failure')
    approvals=[fields(line) for line in trace.splitlines() if ' APPROVAL ' in line]
    assert {int(row['kind']) for row in approvals}=={9,11}, (name,'fault did not reach the post-approval boundary')
    motions=re.search(r'Number of motions processed:\s*(\d+)',output)
    assert motions and int(motions[1])==expected_starts,(name,'native statistics mismatch')
    result={'case':name,'passed':True,'reason':reason,'process_exit':status,
            'native_starts':expected_starts,'verified_completions':0}
    (destination/'evaluation.json').write_text(json.dumps(result,indent=2))
    print('PASS safety fault '+name+': '+reason,flush=True)
    return result


def main():
    results=[run_case(name,*case) for name,case in CASES.items()]
    destination=OUT/'safety-faults'/'unfinished_exit'
    destination.mkdir(parents=True,exist_ok=True)
    config=destination/'input.xml';ET.parse(BIN/'adaptive_climb.xml').write(config)
    with tempfile.TemporaryDirectory(prefix='catoms-unfinished-') as temporary:
        with (destination/'runtime.log').open('w') as log:
            status=bounded_process([str(BIN/'catoms3DLadderPairs'),'-t','-a','12345','-c',str(config),'-s','1000'],
                                   temporary,dict(os.environ),log,30)
        trace=Path(temporary)/'autonomous_trace.log'
        text=trace.read_text() if trace.exists() else ''
        if trace.exists():shutil.copyfile(trace,destination/'autonomous_trace.log')
    assert status==3,('unfinished_exit',status)
    assert ' PIVOT_START ' not in text and ' VERIFY ' not in text and ' MISSION_RESTORED ' not in text
    results.append({'case':'unfinished_exit','passed':True,'process_exit':3,'native_starts':0})
    print('PASS unfinished execution: exit3, zero native starts',flush=True)
    (OUT/'safety-faults'/'summary.json').write_text(json.dumps(results,indent=2))
    print('PASS safety/exit acceptance: 4/4 live cases',flush=True)


if __name__=='__main__':
    main()
