"""Run the actual simulator, including rotation events and network messages."""
from pathlib import Path
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[3]
app = root / 'applicationsBin' / 'safeDetach'
template = (app / 'config.xml').read_text()
passed = 0


def run(name, change=None, expected='PASS RETURN_COMPLETE', success=True):
    global passed
    world = ET.fromstring(template)
    # Existing scenarios exercise the previous optional round trip.
    world.find('safeDetach').set('mode', 'demo')
    if change:
        change(world)
    with tempfile.TemporaryDirectory(prefix='case-', dir=app) as folder:
        config = Path(folder) / 'config.xml'
        ET.ElementTree(world).write(config, encoding='unicode')
        result = subprocess.run([str(app / 'safeDetach'), '-t', '-R', '-c', str(config)],
                                cwd=app, capture_output=True, text=True, timeout=30)
    output = result.stdout + result.stderr
    (app / (name + '.log')).write_text(output)
    assert (result.returncode == 0) == success, (name, result.returncode, output[-2500:])
    assert expected in output, (name, expected, output[-2500:])
    if success:
        events = [s for s in output.splitlines() if '[SAFE_DETACH]' in s]
        starts = [i for i, s in enumerate(events) if 'DETACH_APPROVED' in s or 'RETURN_START' in s]
        for i in starts:
            assert 'TARGET_REACHED' in events[i + 1], (name, events)
            assert 'ATTACH_REQUEST' in events[i + 2], (name, events)
            assert 'ATTACH_CONFIRMED' in events[i + 3], (name, events)
    else:
        assert 'DETACH_APPROVED' not in output and 'RETURN_START' not in output, name
    passed += 1
    print('PASS', name)
    return output


def move(id, xyz):
    def change(world):
        settings = world.find('safeDetach')
        settings.set('mode', 'script')
        ET.SubElement(settings, 'move', module=str(id), **dict(zip('xyz', map(str, xyz))))
    return change


for mode in ('detach', None):
    world = ET.fromstring(template)
    if mode is None:
        world.remove(world.find('safeDetach'))
    with tempfile.TemporaryDirectory(prefix='detach-', dir=app) as folder:
        config = Path(folder) / 'config.xml'
        ET.ElementTree(world).write(config, encoding='unicode')
        result = subprocess.run([str(app / 'safeDetach'), '-t', '-R', '-c', str(config)],
                                cwd=app, capture_output=True, text=True, timeout=30)
    output = result.stdout + result.stderr
    assert result.returncode == 0 and 'PASS DETACHMENT_COMPLETE' in output, output[-2500:]
    assert 'motions=1' in output
    assert 'ATTACH_REQUEST' not in output and 'ATTACH_CONFIRMED' not in output
    assert 'RETURN_START' not in output and 'RETURN_COMPLETE' not in output
    (app / ('detach_' + str(mode) + '.log')).write_text(output)
    print('PASS detachment only', mode)

demo = run('demo')
assert 'module=3 reason=DISCONNECTS_REMAINDER' in demo
assert 'motions=4' in demo
run('cut_vertex', move(3, (5, 4, 4)), 'DISCONNECTS_REMAINDER', False)
run('occupied', move(1, (4, 5, 4)), 'TARGET_OCCUPIED', False)
run('out_of_bounds', move(1, (-1, 4, 4)), 'TARGET_OUT_OF_BOUNDS', False)
run('unreachable', move(1, (10, 10, 10)), 'NO_LEGAL_REVERSIBLE_ROTATION', False)
run('unknown', move(99, (3, 4, 4)), 'UNKNOWN_MODULE', False)
run('scripted_round_trip', move(1, (3, 5, 5)))


def blocked(world):
    move(1, (3, 5, 5))(world)
    blocks = world.find('blockList')
    occupied = {b.get('position') for b in blocks}
    # Fill the local volume but leave the intended target empty. The remainder
    # stays connected, so rejection tests clearance rather than a cut vertex.
    for x in range(2, 9):
        for y in range(3, 8):
            for z in range(2, 7):
                position = f'{x},{y},{z}'
                if position not in occupied and position != '3,5,5':
                    ET.SubElement(blocks, 'block', position=position, orientation='0', fixed='true')


run('blocked_path', blocked, 'NO_LEGAL_REVERSIBLE_ROTATION', False)


def disconnected(world):
    world.find('blockList')[-1].set('position', '10,10,10')


run('disconnected', disconnected, 'INITIAL_DISCONNECTED', False)


def singleton(world):
    blocks = world.find('blockList')
    for b in list(blocks)[1:]:
        blocks.remove(b)


run('singleton', singleton, 'INITIAL_REQUIRES_AT_LEAST_TWO_MODULES', False)


def fixed(world):
    move(1, (3, 4, 4))(world)
    world.find('blockList')[0].set('fixed', 'true')


run('fixed', fixed, 'FIXED_MODULE', False)
run('group', lambda w: w.find('safeDetach').set('group', '1,2'), 'Group detachment is unsupported', False)
run('bad_mode', lambda w: w.find('safeDetach').set('mode', 'oops'), 'Invalid safeDetach mode', False)
run('empty_script', lambda w: w.find('safeDetach').set('mode', 'script'), 'Empty safeDetach script', False)

# Exercise the inverse against the simulator's own native interpolation, and
# execute a round trip for every orientation supported by Catoms3D.
for orientation in range(24):
    def orient(world, orientation=orientation):
        for b in world.find('blockList'):
            b.set('orientation', str(orientation))
        world.find('safeDetach').set('auditKinematics', 'true')
    output = run('orientation_%02d' % orientation, orient)
    assert 'PASS KINEMATICS_RETRACE' in output

print('PASS integration:', passed, 'scenarios')

for case in ('busy', 'stale', 'timeout', 'early_ack', 'not_idle'):
    world = ET.fromstring(template)
    world.find('safeDetach').set('mode', 'external')
    with tempfile.TemporaryDirectory(prefix='controller-', dir=app) as folder:
        config = Path(folder) / 'config.xml'
        ET.ElementTree(world).write(config, encoding='unicode')
        result = subprocess.run([str(app / 'controller_test'), '-t', '-R', '-c', str(config)],
                                cwd=app, capture_output=True, text=True, timeout=30,
                                env={**os.environ, 'SAFE_DETACH_CASE': case})
    output = result.stdout + result.stderr
    (app / ('controller_' + case + '.log')).write_text(output)
    assert result.returncode == 0 and 'PASS controller ' + case in output, (case, output[-2500:])
    print('PASS controller', case)
