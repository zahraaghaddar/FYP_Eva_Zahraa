from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

app = Path(__file__).resolve().parents[3] / 'applicationsBin' / 'safeDetach'
for invalid in (False, True):
    tree = ET.parse(app / 'config-example.xml')
    if invalid:
        tree.getroot().find('safeDetach/move').set('x', '11')
    with tempfile.TemporaryDirectory(prefix='explicit-', dir=app) as folder:
        config = Path(folder) / 'config.xml'
        tree.write(config, encoding='unicode')
        result = subprocess.run([str(app / 'safeDetach'), '-t', '-R', '-c', str(config)],
                                cwd=app, capture_output=True, text=True, timeout=30)
    output = result.stdout + result.stderr
    (app / ('explicit-invalid.log' if invalid else 'explicit-target.log')).write_text(output)
    if invalid:
        assert result.returncode != 0
        assert 'REQUESTED_DEPARTURE_REJECTED' in output
        assert 'DETACH_APPROVED' not in output
    else:
        assert result.returncode == 0
        assert 'from=(3,5,4) to=(3,5,5)' in output
        assert 'PASS DETACHMENT_COMPLETE' in output and 'motions=1' in output
    assert 'RETURN_START' not in output and 'ATTACH_REQUEST' not in output
print('PASS explicit target: specified destination reached; unreachable request rejected without fallback')
