"""Export the validated source project and a separate self-contained notebook."""
from pathlib import Path
import hashlib
import json
import re
import shutil
import zipfile

workspace=Path(__file__).resolve().parents[1]
project=workspace/'integration/river-bridge-ladder-fixed-2026-11-25'
verification=json.loads((project/'test-results/verification-summary.json').read_text())
source_hash=hashlib.sha256((project/'applicationsSrc/catoms3DLadderPairs/AutonomousAssembly.cpp').read_text(encoding='utf-8').encode()).hexdigest()
assert verification['controller_sha256']==source_hash
assert verification['runtime_cases']>=35 and verification['additional_safety_exit_cases']==4
notebook=(project/'doc/Fixes_Notebook.md').read_text(encoding='utf-8')
assert not re.search(r'\bPENDING\b',notebook),'Finish the notebook evidence table before export'

def include(path):
    relative=path.relative_to(project)
    parts=relative.parts
    if '__pycache__' in parts or path.suffix in {'.o','.depends','.Td','.pyc'}:return False
    if parts[:2] in (('simulatorCore','src'),('simulatorCore','resources')):return True
    if parts[:2]==('applicationsSrc','catoms3DLadderPairs'):
        return path.suffix in {'.cpp','.h','.py'} or path.name=='Makefile'
    if parts[:2]==('applicationsBin','catoms3DLadderPairs'):
        return len(parts)==3 and path.suffix=='.xml'
    return len(parts)==1 and path.name in {'LICENSE.txt','run-city.sh','Open River Bridge and Ladder.command'}

files=sorted(path for path in project.rglob('*') if path.is_file() and include(path))
assert len(files)>=600
assert len([p for p in files if p.parent==project/'applicationsBin/catoms3DLadderPairs'])==7
hashes={p.relative_to(project).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
# Refresh the working copy's inherited manifest. The code ZIP itself has no
# notes, evidence directories or manifest, matching the requested handoff style.
(project/'SHA256SUMS.txt').write_text(''.join(value+'  '+name+'\n' for name,value in hashes.items()),encoding='utf-8')

exports=workspace/'exports';exports.mkdir(exist_ok=True)
for version in range(100):
    suffix='' if version==0 else f'_{version+1}'
    archive=exports/f'VisibleSim_River_Bridge_Ladder_Fixed_2026-11-25{suffix}.zip'
    html=exports/f'Attachment_Detachment_Fixes_Notebook_2026-11-25{suffix}.html'
    markdown=exports/f'Attachment_Detachment_Fixes_Notebook_2026-11-25{suffix}.md'
    if not any(path.exists() for path in (archive,html,markdown)):break
else:raise RuntimeError('No unused export name')
assert archive.resolve().is_relative_to(workspace.resolve())
prefix='VisibleSim-River-Bridge-Ladder-Fixed/'
with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=8) as result:
    for path in files:result.write(path,prefix+path.relative_to(project).as_posix())
with zipfile.ZipFile(archive) as result:
    assert result.testzip() is None
    for name,digest in hashes.items():
        assert hashlib.sha256(result.read(prefix+name)).hexdigest()==digest,name
    assert all(not name.startswith(prefix+'doc/') and not name.startswith(prefix+'test-results/') for name in result.namelist())
shutil.copy2(project/'doc/Fixes_Notebook.html',html)
shutil.copy2(project/'doc/Fixes_Notebook.md',markdown)
print(json.dumps({'source_zip':str(archive),'notebook_html':str(html),'notebook_markdown':str(markdown),
                  'source_files':len(files),'zip_bytes':archive.stat().st_size,
                  'verified':'Every archived file matches the source SHA-256; CRC check passed.'},indent=2))
