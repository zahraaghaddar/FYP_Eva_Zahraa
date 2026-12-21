from pathlib import Path
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

app = Path(__file__).resolve().parents[3] / 'applicationsBin' / 'safeDetach'
world = ET.parse(app / 'config-continuous.xml')
world.getroot().find('safeDetach').set('maxMoves', '40')
with tempfile.TemporaryDirectory(prefix='continuous-', dir=app) as folder:
    config = Path(folder) / 'config.xml'
    world.write(config, encoding='unicode')
    result = subprocess.run([str(app / 'safeDetach'), '-t', '-R', '-c', str(config)],
                            cwd=app, capture_output=True, text=True, timeout=60)
output = result.stdout + result.stderr
(app / 'continuous-test.log').write_text(output)
assert result.returncode == 0, output[-2500:]
events = [line for line in output.splitlines() if '[SAFE_DETACH]' in line]
starts = [line for line in events if 'DETACH_APPROVED' in line]
ends = [line for line in events if 'PASS DETACHMENT_COMPLETE' in line]
assert len(starts) == len(ends) == 40, (len(starts), len(ends))
ids = {int(re.search(r'module=(\d+)', line).group(1)) for line in starts}
assert len(ids) >= 10, ids
assert 'ATTACH_REQUEST' not in output and 'RETURN_START' not in output
assert not any('FAIL ' in line for line in events)
motion_events = [line for line in events if 'DETACH_APPROVED' in line or 'DETACHMENT_COMPLETE' in line]
for i in range(0, len(motion_events), 2):
    assert 'DETACH_APPROVED' in motion_events[i]
    assert 'DETACHMENT_COMPLETE' in motion_events[i + 1]
print(f'PASS continuous: 40 sequential departures across {len(ids)} different Catoms, no attachment or return')
