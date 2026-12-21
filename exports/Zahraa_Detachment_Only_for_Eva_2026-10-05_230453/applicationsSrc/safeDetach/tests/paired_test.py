"""Standalone paired departure: actual native motions and fail-closed cases."""
from pathlib import Path
import copy
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[3]
app = root / 'applicationsBin/safeDetach'
template = ET.parse(app / 'config-paired.xml')
cases = {
    'departure': '',
    'occupied': 'TARGET_OCCUPIED',
    'bounds': 'TARGET_OUT_OF_BOUNDS',
    'pair_split': 'PAIR_SEPARATED',
    'ungrounded': 'UNGROUNDED_COMPONENT',
    'duplicate_member': 'INVALID_PAIR_MEMBERSHIP',
    'unassigned': 'UNASSIGNED_MODULE',
    'unrequested': 'PAIR_NOT_REQUESTED',
    'incomplete_release': 'PAIR_STILL_ATTACHED_TO_SOURCE',
    'split_source': 'SOURCE_REMAINDER_DISCONNECTED',
    'repeat_turn': 'PAIR_TURN_REPEAT',
}
for case, error in cases.items():
    tree = copy.deepcopy(template)
    settings = tree.getroot().find('safeDetach')
    pairs = settings.findall('pair')
    moves = settings.findall('move')
    if case == 'occupied': moves[0].set('x', '6'); moves[0].set('y', '5')
    if case == 'bounds': moves[0].set('x', '-1')
    if case == 'pair_split': moves[0].set('x', '15')
    if case == 'ungrounded':
        for block in tree.getroot().find('blockList'):
            x, y, z = block.get('position').split(',')
            block.set('position', f'{x},{y},4')
    if case == 'duplicate_member': pairs[1].set('a', '2')
    if case == 'unassigned': settings.remove(pairs[-1])
    if case == 'unrequested': moves[0].set('module', '3')
    if case == 'incomplete_release':
        for move in moves[1:]: settings.remove(move)
    if case == 'repeat_turn': moves[1].set('module', '1')
    if case == 'split_source':
        pairs[0].set('release', 'false'); pairs[1].set('release', 'true')
        tree.getroot().find('blockList')[2].set('fixed', 'false')
        moves[0].set('module', '3'); moves[0].set('x', '7')
    with tempfile.TemporaryDirectory(dir=app) as folder:
        config = Path(folder) / 'config.xml'
        tree.write(config, encoding='unicode')
        result = subprocess.run([str(app / 'safeDetach'), '-t', '-R', '-c', str(config)],
                                cwd=folder, capture_output=True, text=True, timeout=30)
    output = re.sub(r'\x1b\[[0-9;]*m', '', result.stdout + result.stderr)
    (app / f'paired-{case}.log').write_text(output)
    assert (result.returncode == 0) == (not error), (case, output[-2000:])
    if error:
        assert error in output, (case, output[-2000:])
        assert 'PASS PAIRS_RELEASED' not in output
        assert output.count('DETACH_APPROVED module=') == (1 if case in ('incomplete_release', 'repeat_turn') else 0)
    else:
        assert re.findall(r'DETACH_APPROVED module=(\d+)', output) == ['1','2','1','2','1','2']
        assert 'PASS PAIRS_RELEASED members=2' in output
        assert 'source_remainder_connected=1 grounded_components=1 ladder_formation=0' in output
        assert 'Number of motions processed: 6' in output
        assert 'Number of messages processed: 12' in output
        assert output.count('COMM_RECEIVE PIVOT_READY') == 6
        assert output.count('PASS DETACHMENT_COMPLETE') == 6
        destinations = re.findall(r'DETACH_APPROVED .* to=\((\d+),(\d+),(\d+)\)', output)
        assert destinations == [('5','6','0'), ('4','6','0'), ('4','7','0'),
                                ('5','7','0'), ('5','8','0'), ('4','8','0')]
    assert 'RETURN_START' not in output and 'ATTACH_REQUEST' not in output
    print(f'PASS paired {case}', flush=True)
print('PASS standalone paired detachment: 11/11 cases')
