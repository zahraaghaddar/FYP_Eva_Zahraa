"""Real departure messages, visible checks, and no-motion communication failures."""
from pathlib import Path
import json
import os
import re
import subprocess
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[3]
app = root / 'applicationsBin' / 'safeDetach'
showcase = app / 'showcase'
logs = showcase / 'logs'
logs.mkdir(parents=True, exist_ok=True)
baseline = json.loads((app / 'safety-cases/logs/results.json').read_text())
results = []

def run(binary, config, fault=None):
    p = subprocess.run([str(app / binary), '-t', '-R', '-c', str(config)], cwd=app,
                       env={**os.environ, **({'SAFE_DETACH_CASE': fault} if fault else {})},
                       capture_output=True, text=True, timeout=30)
    output = re.sub(r'\x1b\[[0-9;]*m', '', p.stdout + p.stderr)
    return p.returncode, output

for case in baseline:
    if case['kind'] != 'XML':
        continue
    name = case['case']
    world = ET.parse(app / 'safety-cases' / (name + '.xml'))
    settings = world.getroot().find('safeDetach')
    settings.set('communication', 'true')
    settings.set('showChecks', 'true')
    camera = world.getroot().find('camera')
    camera.attrib.update(target='55,55,24', thetaPhiDist='0,25,150' if name == '09_blocked_route' else '0,25,125', near='1')
    config = showcase / (name + '.xml')
    ET.indent(world)
    world.write(config, encoding='utf-8', xml_declaration=True)
    code, output = run('safeDetach', config)
    (logs / (name + '.log')).write_text(output)
    positive = case['expected'] == 'PASS DETACHMENT_COMPLETE'
    passed = (code == 0) == positive and case['expected'] in output
    passed &= 'ATTACH_REQUEST' not in output and 'RETURN_START' not in output
    if positive:
        sequence = ['COMM_SEND DETACH_PREPARE', 'COMM_RECEIVE DETACH_PREPARE',
                    'COMM_SEND PIVOT_READY', 'COMM_RECEIVE PIVOT_READY',
                    'DETACH_APPROVED', 'PASS DETACHMENT_COMPLETE']
        indices = [output.find(marker) for marker in sequence]
        passed &= min(indices) >= 0 and indices == sorted(indices)
        passed &= output.count('DETACH_APPROVED') == 1
        passed &= 'Number of messages processed: 2' in output
        passed &= 'PASS Remainder connected (Tarjan + BFS)' in output
        passed &= 'PASS Supported rotation + native collision clearance' in output
    else:
        passed &= 'DETACH_APPROVED' not in output and 'COMM_SEND' not in output
    results.append(dict(case=name, passed=bool(passed), expected=case['expected']))
    print(('PASS ' if passed else 'FAIL ') + 'communicated_' + name, flush=True)

faults = {
    'prepare_timeout': 'PIVOT_READY_TIMEOUT',
    'ready_timeout': 'PIVOT_READY_TIMEOUT',
    'late_ready': 'PIVOT_READY_TIMEOUT',
    'stale_prepare': 'STALE_SCENE_DURING_PREPARE',
    'pivot_not_ready': 'PIVOT_NOT_READY',
    'stale_after_ready': 'STALE_SCENE_AT_DISPATCH',
    'busy_preparing': None,
    'forged_ready': None,
    'duplicate_ready': None,
}
for name, failure in faults.items():
    code, output = run('detachment_fault_test', showcase / '01_safe_endpoint.xml', name)
    (logs / ('fault_' + name + '.log')).write_text(output)
    passed = code == 0 and 'PASS FAULT ' + name in output
    if failure:
        passed &= failure in output and 'DETACH_APPROVED' not in output
        passed &= 'Number of motions processed: 0' in output
    else:
        passed &= output.count('DETACH_APPROVED') == 1 and 'motions=1' in output
    passed &= 'ATTACH_REQUEST' not in output and 'RETURN_START' not in output
    results.append(dict(case=name, passed=bool(passed), expected=failure or 'Exactly one departure'))
    print(('PASS ' if passed else 'FAIL ') + name, flush=True)

(logs / 'results.json').write_text(json.dumps(results, indent=2))
lines = ['# Detachment communication and visible-check tests', '',
         f'Result: {sum(r["passed"] for r in results)}/{len(results)} passed.', '',
         '45 XML cases repeat the existing safety scenarios with real departure communication enabled.',
         '27 positive cases each deliver two messages before executing exactly one departure.',
         '18 negative cases reject before sending a prepare request or starting motion.',
         'Nine fault cases test missing, late, duplicate, incorrect or stale readiness and busy/pivot states.',
         'The six failing-protocol cases require zero native motions. The other three require exactly one.', '',
         '| Case | Expected | Result |', '| --- | --- | --- |']
lines += [f'| {r["case"]} | {r["expected"]} | {"PASS" if r["passed"] else "FAIL"} |' for r in results]
(root / 'doc/safeDetach/COMMUNICATION_TESTS.md').write_text('\n'.join(lines) + '\n')
print(f'Result: {sum(r["passed"] for r in results)}/{len(results)} passed', flush=True)
raise SystemExit(0 if all(r['passed'] for r in results) else 1)
