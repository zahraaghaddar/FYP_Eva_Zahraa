from pathlib import Path
from html.parser import HTMLParser
from PIL import Image
import re
import json

here = Path(__file__).resolve().parent
root = here.parents[2]
s = (here / 'Detachment_Notebook.html').read_text(encoding='utf-8')
HTMLParser().feed(s)
ids = set(re.findall(r'id="([^"]+)"', s))
anchors = re.findall(r'href="#([^"]+)"', s)
assert all(a in ids for a in anchors)
assert 'TEST_RESULTS' not in s and 'SOURCE_LOCATIONS' not in s
assert s.count('data:image/png;base64,') == 2
for path in (here / 'assets').glob('*.png'):
    Image.open(path).verify()
results = json.loads((root / 'applicationsBin/safeDetach/safety-cases/logs/results.json').read_text())
assert len(results) == 61 and all(r['passed'] for r in results)
assert sum(r['kind'] == 'XML' for r in results) == 45
assert sum(r['expected'] == 'PASS DETACHMENT_COMPLETE' for r in results) == 27
assert all(r['case'] in s for r in results)
log = (root / 'applicationsBin/safeDetach/continuous-test.log').read_text()
movers = len(set(re.findall(r'DETACH_APPROVED module=(\d+)', log)))
assert movers == 27
capture = (root / 'applicationsBin/safeDetach/notebook-capture.log').read_text()
capture = re.sub(r'\x1b\[[0-9;]*m', '', capture)
assert 'PASS DETACHMENT_COMPLETE' in capture
assert 'Number of motions processed: 1' in capture
assert 'Number of messages processed: 0' in capture
script = re.search(r'<script>(.*?)</script>', s, re.S)[1]
(here / 'notebook-script-check.js').write_text(script, encoding='utf-8')
print(f'PASS: {len(anchors)} navigation links, 2 valid embedded PNGs, 61 result rows, 27 continuous movers, actual screenshot-run completion.')
print('Rendered HTML layout was not visually reviewed: local-file browser preview was blocked by URL policy.')
