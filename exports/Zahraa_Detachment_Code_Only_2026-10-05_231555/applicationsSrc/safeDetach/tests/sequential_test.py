from pathlib import Path
import copy
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[3]
app = root / 'applicationsBin/safeDetach'
template = ET.parse(app / 'config-sequential.xml')
cases = ['ordered', 'reversed', 'second_rejected', 'first_rejected', 'empty', 'single']
for name in cases:
    tree = copy.deepcopy(template)
    settings = tree.getroot().find('safeDetach')
    expected = [1, 5]
    success = True
    if name == 'reversed':
        settings[:] = list(reversed(list(settings)))
        expected = [5, 1]
    elif name == 'second_rejected':
        settings[1].set('x', '4'); settings[1].set('y', '5'); settings[1].set('z', '4')
        settings.append(ET.Element('move', module='5', x='6', y='5', z='5'))
        expected, success = [1], False
    elif name == 'first_rejected':
        settings[0].set('module', '99')
        expected, success = [], False
    elif name == 'empty':
        settings[:] = []
        expected, success = [], False
    elif name == 'single':
        settings.remove(settings[1])
        expected = [1]
    with tempfile.TemporaryDirectory(dir=app) as folder:
        config = Path(folder) / 'config.xml'
        tree.write(config, encoding='unicode')
        p = subprocess.run([str(app / 'safeDetach'), '-t', '-R', '-c', str(config)], cwd=app,
                           text=True, capture_output=True, timeout=30)
    output = re.sub(r'\x1b\[[0-9;]*m', '', p.stdout + p.stderr)
    (app / f'sequential-{name}.log').write_text(output)
    assert (p.returncode == 0) == success, output[-2500:]
    movers = [int(n) for n in re.findall(r'DETACH_APPROVED module=(\d+)', output)]
    assert movers == expected, (name, movers)
    assert output.count('SEQUENCE_STEP_COMPLETE') == len(expected), name
    assert ('PASS SEQUENCE_COMPLETE' in output) == success, name
    if name != 'empty':
        assert f'Number of messages processed: {2 * len(expected)}' in output
        assert f'Number of motions processed: {len(expected)}' in output
    events = [line for line in output.splitlines() if '[SAFE_DETACH]' in line and
              ('DETACH_APPROVED' in line or 'PASS DETACHMENT_COMPLETE' in line)]
    for i in range(0, len(events), 2):
        assert 'DETACH_APPROVED' in events[i] and 'PASS DETACHMENT_COMPLETE' in events[i+1]
    if name == 'second_rejected':
        assert 'TARGET_OCCUPIED' in output and 'SEQUENCE_STEP index=3' not in output
    assert 'RETURN_START' not in output and 'ATTACH_REQUEST' not in output
    print(f'PASS sequential {name}: {len(expected)} verified departures', flush=True)
print('PASS sequential interface: 6/6 cases')
