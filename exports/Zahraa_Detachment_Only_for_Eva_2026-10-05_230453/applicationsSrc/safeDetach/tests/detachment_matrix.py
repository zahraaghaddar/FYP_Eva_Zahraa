"""Persistent, viewable fixtures and an evidence report for detachment ONLY."""
from pathlib import Path
import copy
import json
import os
import re
import subprocess
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[3]
app = root / 'applicationsBin' / 'safeDetach'
fixtures = app / 'safety-cases'
logs = fixtures / 'logs'
fixtures.mkdir(exist_ok=True)
logs.mkdir(exist_ok=True)
template = ET.parse(app / 'config-example.xml').getroot()
cases = []


def add(name, constraint, expected, change=None, destination=None):
    world = copy.deepcopy(template)
    if change:
        change(world)
    cases.append((name, constraint, expected, world, destination))


def target(x, y, z):
    def change(w):
        w.find('safeDetach/move').attrib.update(x=str(x), y=str(y), z=str(z))
    return change


add('01_safe_endpoint', 'Valid endpoint departure to the specified target', 'PASS DETACHMENT_COMPLETE',
    destination='(3,5,5)')


def right_endpoint(w):
    blocks = w.find('blockList')
    blocks[0].set('fixed', 'true'); blocks[0].set('color', '90,170,230')
    blocks[1].set('color', '90,170,230')
    blocks[3].set('color', '245,190,40')
    blocks[4].attrib.pop('fixed'); blocks[4].set('color', '240,70,60')
    w.find('safeDetach/move').set('module', '5')
    target(6,5,5)(w)


add('02_safe_other_endpoint', 'Departure from the opposite end of the structure',
    'PASS DETACHMENT_COMPLETE', right_endpoint, '(6,5,5)')


def two_modules(w):
    blocks = w.find('blockList')
    for b in list(blocks)[2:]: blocks.remove(b)


add('03_two_modules', 'Smallest supported configuration retains a pivot',
    'PASS DETACHMENT_COMPLETE', two_modules, '(3,5,5)')


def cut(w):
    w.find('blockList')[2].attrib.pop('fixed')
    w.find('blockList')[2].set('color', '240,70,60')
    w.find('blockList')[0].set('color', '90,170,230')
    w.find('safeDetach/move').set('module', '3')
    target(5,5,5)(w)


add('04_middle_cut_vertex', 'Leaving would split the stationary remainder', 'DISCONNECTS_REMAINDER', cut)
add('05_occupied_destination', 'Destination occupied by another Catom', 'TARGET_OCCUPIED', target(4,5,4))
add('06_same_cell', 'No-op target is already occupied by the mover', 'TARGET_OCCUPIED', target(3,5,4))
for axis in range(3):
    for label, value in (('negative', -1), ('upper', 12)):
        xyz = [3,5,5]; xyz[axis] = value
        add(f'07_bounds_{"xyz"[axis]}_{label}', 'Destination outside the grid',
            'TARGET_OUT_OF_BOUNDS', target(*xyz))
add('08_unreachable_empty_cell', 'Empty target has no supported one-rotation route',
    'NO_LEGAL_REVERSIBLE_ROTATION', target(10,10,10))


def blocked(w):
    blocks = w.find('blockList')
    occupied = {b.get('position') for b in blocks}
    for x in range(2,6):
        for y in range(4,7):
            for z in range(3,6):
                pos = f'{x},{y},{z}'
                if pos not in occupied and pos != '3,5,5':
                    ET.SubElement(blocks, 'block', position=pos, orientation='0', fixed='true')


add('09_blocked_route', 'Connected structure and empty target, but motion clearance blocked',
    'NO_LEGAL_REVERSIBLE_ROTATION', blocked)
add('10_fixed_module', 'Protected module cannot depart', 'FIXED_MODULE',
    lambda w: w.find('blockList')[0].set('fixed', 'true'))
add('11_unknown_module', 'Requested module does not exist', 'UNKNOWN_MODULE',
    lambda w: w.find('safeDetach/move').set('module', '99'))
add('12_disconnected_initial', 'Initial structure is disconnected', 'INITIAL_DISCONNECTED',
    lambda w: w.find('blockList')[-1].set('position', '10,10,10'))


def singleton(w):
    blocks = w.find('blockList')
    for b in list(blocks)[1:]: blocks.remove(b)


add('13_no_support', 'Single module has no pivot', 'INITIAL_REQUIRES_AT_LEAST_TWO_MODULES', singleton)
add('14_group_unsupported', 'Coordinated group detachment is not implemented',
    'Group detachment is unsupported', lambda w: w.find('safeDetach').set('group', '1,2'))
add('15_invalid_coordinates', 'Malformed move must not execute', 'Each move requires',
    lambda w: w.find('safeDetach/move').set('x', 'oops'))
add('16_multiple_requests', 'Single-departure demo must reject a multi-move script',
    'Detachment example accepts exactly one explicit move',
    lambda w: w.find('safeDetach').append(copy.deepcopy(w.find('safeDetach/move'))))
for orientation in range(24):
    def orient(w, orientation=orientation):
        for b in w.find('blockList'): b.set('orientation', str(orientation))
    add(f'17_orientation_{orientation:02d}', 'Valid departure with starting orientation ' + str(orientation),
        'PASS DETACHMENT_COMPLETE', orient, '(3,5,5)')

faults = {
    'pivot_moving': 'Pivot already rotating',
    'pivot_actuating': 'Pivot already actuating',
    'module_stopped': 'Moving module unavailable',
    'invalid_orientation': 'Corrupted live orientation',
    'occupancy_mismatch': 'Module pose disagrees with lattice occupancy',
    'asymmetric_interface': 'Nonreciprocal connection',
    'disconnected_interfaces': 'Communication graph disconnected',
    'false_neighbor': 'Connected interfaces disagree with geometric neighbors',
    'stale_evaluation': 'Scene changed since initialization',
    'stale_dispatch': 'Scene changed between approval and execution',
    'busy_scheduled': 'Second move requested while first is queued',
    'busy_moving': 'Second move requested while first is moving',
    'wrong_completion': 'Completion signal names the wrong module',
    'arrival_mismatch': 'Actual arrival does not match the approved pose',
    'motion_timeout': 'Native motion completion notification is lost',
    'stopped_controller': 'Controller already stopped after a safety failure',
}
results = []


def execute(binary, config, extra_env=None):
    result = subprocess.run([str(app / binary), '-t', '-R', '-c', str(config)], cwd=app,
                            capture_output=True, text=True, timeout=30,
                            env={**os.environ, **(extra_env or {})})
    output = re.sub(r'\x1b\[[0-9;]*m', '', result.stdout + result.stderr)
    return result.returncode, output


for name, constraint, expected, world, destination in cases:
    config = fixtures / (name + '.xml')
    ET.indent(world)
    ET.ElementTree(world).write(config, encoding='utf-8', xml_declaration=True)
    code, output = execute('safeDetach', config)
    (logs / (name + '.log')).write_text(output)
    positive = expected == 'PASS DETACHMENT_COMPLETE'
    passed = (code == 0) == positive and expected in output
    passed &= 'ATTACH_REQUEST' not in output and 'RETURN_START' not in output
    if positive:
        passed &= output.count('DETACH_APPROVED') == 1 and 'motions=1' in output
        passed &= ('to=' + destination) in output
    else:
        passed &= 'DETACH_APPROVED' not in output
        motions = re.search(r'Number of motions processed:\s*(\d+)', output)
        passed &= not motions or int(motions.group(1)) == 0
    results.append(dict(case=name, constraint=constraint, expected=expected, passed=bool(passed), kind='XML'))
    print(('PASS ' if passed else 'FAIL ') + name, flush=True)

for name, constraint in faults.items():
    code, output = execute('detachment_fault_test', fixtures / '01_safe_endpoint.xml',
                           {'SAFE_DETACH_CASE': name})
    (logs / ('fault_' + name + '.log')).write_text(output)
    passed = code == 0 and 'PASS FAULT ' + name in output
    passed &= 'ATTACH_REQUEST' not in output and 'RETURN_START' not in output
    results.append(dict(case=name, constraint=constraint, expected='Fault rejected or ignored; invariants checked',
                        passed=bool(passed), kind='Fault injection'))
    print(('PASS ' if passed else 'FAIL ') + name, flush=True)

report = root / 'doc' / 'safeDetach' / 'SAFETY_TESTS.md'
lines = ['# Detachment safety tests', '',
         f'Automated result: **{sum(r["passed"] for r in results)}/{len(results)} cases passed**.', '',
         'Run `make -C applicationsSrc/safeDetach test-detachment` from the project root in WSL.', '',
         'These tests execute detachment only. No ladder formation, application attachment messages,',
         'or return sequence runs. Each positive XML case completes one movement to its specified',
         'destination. Each negative XML case must execute zero movements.', '',
         '## Open a clear example', '',
         'From `applicationsBin/safeDetach`, run:', '', '```sh',
         './safeDetach -c safety-cases/01_safe_endpoint.xml',
         '# Or reject a middle Catom because it would split the structure:',
         './safeDetach -c safety-cases/04_middle_cut_vertex.xml',
         '# Or reject an empty destination with a blocked route:',
         './safeDetach -c safety-cases/09_blocked_route.xml', '```', '',
         'Press lowercase `r` to start. Red is the requested mover and the green outline is',
         'the requested destination. Rejected examples remain stationary. Other XML files',
         'are in the same folder. Fault injection cases run only in the separate test executable.', '',
         '## Results', '', '| Case | Constraint | Expected | Result |', '| --- | --- | --- | --- |']
for r in results:
    lines.append(f'| {r["case"]} | {r["constraint"]} | {r["expected"]} | {"PASS" if r["passed"] else "FAIL"} |')
lines += ['', '## What this covers and does not prove', '',
          'The matrix covers the implemented detachment constraint categories: initial validity,',
          'remaining connectivity, pivot availability, occupancy, grid bounds, modeled motion',
          'clearance, explicit destination selection, serialization, stale-state detection,',
          'arrival validation and timeout handling. Unsupported groups fail closed.', '',
          'Fault tests temporarily corrupt live state or completion notifications in a test-only',
          'executable. Precondition fault tests restore the fixture and then require a valid',
          'departure to succeed. Dispatch and arrival failures stop further commands.',
          'A timeout stops progression; it cannot undo an already executed native motion.', '',
          'These are constraint-category and scenario tests, not exhaustive branch coverage or a',
          'proof for every possible geometry. No continuous mesh collision, gravity, stress,',
          'load capacity or coordinated group-motion guarantee is tested. Collision checks follow',
          'VisibleSim. The inverse-endpoint gate remains part of the implementation, but this',
          'detachment-only suite does not execute returns. Existing optional kinematics tests',
          'are documented separately.', '',
          'Detailed logs and machine-readable results are in',
          '`applicationsBin/safeDetach/safety-cases/logs`.', '']
report.write_text('\n'.join(lines))
(logs / 'results.json').write_text(json.dumps(results, indent=2))
print(f'Result: {sum(r["passed"] for r in results)}/{len(results)} passed', flush=True)
raise SystemExit(0 if all(r['passed'] for r in results) else 1)
