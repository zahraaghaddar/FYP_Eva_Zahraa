from pathlib import Path
import base64
import html
import json
import re

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
source = (HERE / 'Detachment_Notebook.md').read_text(encoding='utf-8')
results = json.loads((ROOT / 'applicationsBin/safeDetach/safety-cases/logs/results.json').read_text())
assert len(results) == 61 and all(r['passed'] for r in results)
rows = ['| Case | Type | Constraint / expected behavior | Expected signal | Result |', '| --- | --- | --- | --- | --- |']
for r in results:
    rows.append(f"| {r['case']} | {r['kind']} | {r['constraint']} | {r['expected']} | {'PASS' if r['passed'] else 'FAIL'} |")
source = source.replace('<!-- TEST_RESULTS -->', '\n'.join(rows))
locations = ['| File | Line | Function / entry | What to read here |', '| --- | --- | --- | --- |']
entries = {
 'connectivity.h': [('inline bool validGraph', 'Graph structure validation'), ('inline bool connectedWithout', 'BFS with excluded vertices'), ('inline std::set<unsigned> articulationPoints', 'Tarjan lowpoint DFS')],
 'safeDetach.h': [('struct Pose', 'Position and orientation'), ('class ReversibleRotation', 'Native inverse transform'), ('struct Certificate', 'Approved before/after states'), ('struct Decision', 'Approval or rejection'), ('class Controller', 'Public interface and phases')],
 'safeDetach.cpp': [('void drive()', 'Mode selection and next candidate'), ('Scene Controller::snapshot', 'Live world pose snapshot'), ('Graph Controller::graph', 'Actual interface graph'), ('void Controller::fail', 'Stop progression'), ('bool Controller::initialize', 'Initial validation'), ('std::string Controller::commonChecks', 'Shared safety gates'), ('Decision Controller::evaluate', 'Target and rotation eligibility'), ('void Controller::queue', 'Dispatch and watchdog scheduling'), ('bool Controller::requestMove', 'Public request entry'), ('bool Controller::requestReturn', 'Return rejected in detachment mode'), ('void Controller::dispatch', 'Revalidation and native start'), ('void Controller::arrived', 'Arrival validation and completion'), ('void SafeDetachCode::onMotionEnd', 'Native completion callback'), ('void SafeDetachCode::onGlDraw', 'Destination marker'), ('std::string SafeDetachCode::onInterfaceDraw', 'On-screen explanation'), ('void SafeDetachCode::parseUserElements', 'Modes and explicit move parsing')],
}
for file, patterns in entries.items():
    lines = (ROOT / 'applicationsSrc/safeDetach' / file).read_text().splitlines()
    for pattern, purpose in patterns:
        line = next(i for i, text in enumerate(lines, 1) if text.startswith(pattern))
        locations.append(f'| applicationsSrc/safeDetach/{file} | {line} | `{pattern}` | {purpose} |')
source = source.replace('<!-- SOURCE_LOCATIONS -->', '\n'.join(locations))
(HERE / 'Detachment_Notebook_Complete.md').write_text(source, encoding='utf-8')

def inline(text):
    tokens = []
    def keep(value):
        tokens.append(value)
        return f'\x00{len(tokens)-1}\x00'
    text = re.sub(r'`([^`]+)`', lambda m: keep('<code>' + html.escape(m[1]) + '</code>'), text)
    text = re.sub(r'\[([^\]]+)\]\((https?://[^)]+)\)', lambda m: keep('<a href="' + html.escape(m[2], quote=True) + '">' + html.escape(m[1]) + '</a>'), text)
    text = html.escape(text)
    text = re.sub(r'\*\*(.+?)\*\*', r'<strong>\1</strong>', text)
    return re.sub(r'\x00(\d+)\x00', lambda m: tokens[int(m[1])], text)

lines = source.splitlines()
body, toc = [], []
i = 0
while i < len(lines):
    line = lines[i]
    if not line.strip():
        i += 1
        continue
    if line.startswith('```'):
        lang = line[3:]
        code = []
        i += 1
        while i < len(lines) and not lines[i].startswith('```'):
            code.append(lines[i]); i += 1
        body.append('<pre><code>' + html.escape('\n'.join(code)) + '</code></pre>')
    elif line.startswith('#'):
        match = re.match(r'(#+) (.*)', line)
        level, title = len(match[1]), match[2]
        anchor = re.sub(r'[^a-z0-9]+', '-', title.lower()).strip('-')
        body.append(f'<h{level} id="{anchor}">{inline(title)}</h{level}>')
        if level == 2:
            toc.append(f'<a href="#{anchor}">{html.escape(title)}</a>')
    elif line.startswith('!['):
        match = re.match(r'!\[(.*?)\]\((.*?)\)', line)
        data = base64.b64encode((HERE / match[2]).read_bytes()).decode()
        body.append(f'<figure><img src="data:image/png;base64,{data}" alt="{html.escape(match[1], quote=True)}" loading="lazy"></figure>')
    elif line.startswith('|'):
        table = []
        while i < len(lines) and lines[i].startswith('|'):
            table.append(lines[i]); i += 1
        i -= 1
        matrix = 'Case | Type' in table[0]
        if matrix:
            body.append('<label class="filter">Find a safety case <input id="case-search" type="search" placeholder="e.g. pivot, orientation, occupied"></label><p id="case-count">61 cases shown</p>')
        body.append('<div class="table-scroll"><table' + (' id="case-table"' if matrix else '') + '><thead>')
        for j, row in enumerate(table):
            if j == 1:
                continue
            tag = 'th' if j == 0 else 'td'
            if j == 2:
                body.append('<tbody>')
            body.append('<tr>' + ''.join(f'<{tag}>' + inline(cell.strip()) + f'</{tag}>' for cell in row.strip('|').split('|')) + '</tr>')
            if j == 0:
                body.append('</thead>')
        body.append('</tbody></table></div>')
    elif re.match(r'^\d+\. ', line):
        body.append('<ol>')
        while i < len(lines) and re.match(r'^\d+\. ', lines[i]):
            body.append('<li>' + inline(re.sub(r'^\d+\. ', '', lines[i])) + '</li>'); i += 1
        i -= 1
        body.append('</ol>')
    else:
        paragraph = [line]
        while i+1 < len(lines) and lines[i+1].strip() and not re.match(r'^(#|\||```|!\[|\d+\. )', lines[i+1]):
            i += 1; paragraph.append(lines[i])
        body.append('<p>' + inline(' '.join(paragraph)) + '</p>')
    i += 1

style = '''
:root{color-scheme:light;--ink:#202a35;--muted:#536170;--accent:#215b80}
*{box-sizing:border-box}body{margin:0;background:#f3f5f7;color:var(--ink);font:17px/1.7 system-ui,Segoe UI,sans-serif}
nav{position:fixed;inset:0 auto 0 0;width:270px;overflow:auto;padding:30px 22px;background:#e9eef2;border-right:1px solid #d6dfe6;font-size:13px}
nav strong{font-size:18px;display:block;margin-bottom:22px}nav a{display:block;color:#344b5a;text-decoration:none;padding:7px 0;line-height:1.45}nav a:hover{color:#006da3}
main{max-width:1130px;margin:0 auto 0 270px;background:white;padding:48px 64px 80px}h1,h2,h3{color:#131d26;line-height:1.2;scroll-margin-top:24px}h1{font-size:40px;letter-spacing:-1.2px;max-width:760px}h2{font-size:28px;margin-top:64px}h3{font-size:21px;margin-top:32px}p{margin:16px 0}a{color:#185b84}strong{font-weight:650}
figure{margin:26px 0 10px}img{display:block;width:100%;height:auto;border:1px solid #d9dfe5}p:has(+figure){margin-bottom:12px}
code{font:13px/1.5 Consolas,monospace;background:#f1f4f6;padding:2px 4px;overflow-wrap:anywhere}pre{background:#f1f4f6;padding:20px;overflow:auto;border-left:3px solid #63899e;white-space:pre-wrap;word-break:break-word}pre code{padding:0}
.table-scroll{overflow-x:auto;margin:24px 0}table{border-collapse:collapse;width:100%;font-size:13px;line-height:1.5;table-layout:auto}th,td{border:1px solid #d9e0e5;padding:12px;text-align:left;vertical-align:top;overflow-wrap:anywhere}th{background:#edf2f5;font-weight:650}td code{font-size:12px}tr:nth-child(even) td{background:#fafbfc}li{padding:5px 0}ol{padding-left:25px}
.filter{font-weight:600;display:block;margin-top:20px}.filter input{display:block;width:100%;padding:12px;border:1px solid #aebec9;border-radius:4px;font:inherit;margin-top:8px}#case-count{font-size:13px;color:var(--muted)}
.topline{font-size:12px;letter-spacing:2px;text-transform:uppercase;color:#506c80}.tools{display:flex;gap:14px;align-items:center;margin-bottom:24px}.tools button{background:#215b80;color:white;border:0;padding:10px 17px;border-radius:4px;font:inherit;cursor:pointer}
@media(min-width:1500px){main{margin-left:calc(270px + (100vw - 1400px)/2)}}
@media(max-width:950px){nav{position:static;width:auto;max-height:280px;border:0}main{margin:0;padding:30px 22px}h1{font-size:33px}h2{font-size:25px}}
@media print{nav,.tools,.filter,#case-count{display:none}body{background:white;font-size:10.5pt}main{margin:0;padding:0;max-width:none}h1{font-size:26pt}h2{font-size:18pt;break-after:avoid;margin-top:24pt}h3{break-after:avoid;font-size:13pt}table{font-size:8pt}tr,img,pre{break-inside:avoid}th,td{padding:6pt}a{color:inherit}thead{display:table-header-group}img{max-height:160mm;object-fit:contain}.table-scroll{overflow:visible} @page{margin:18mm}}
'''
script = '''
document.querySelector('#print').onclick=()=>window.print();
const search=document.querySelector('#case-search');
search.addEventListener('input',()=>{let count=0;document.querySelectorAll('#case-table tbody tr').forEach(row=>{row.hidden=!row.textContent.toLowerCase().includes(search.value.toLowerCase());if(!row.hidden)count++;});document.querySelector('#case-count').textContent=count+' of 61 cases shown';});
'''
page = '<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Zahraa — Detachment notebook</title><style>'+style+'</style></head><body><nav aria-label="Contents"><strong>Detachment notebook</strong>'+''.join(toc)+'</nav><main><div class="topline">VisibleSim / FYP / Zahraa</div><div class="tools"><button id="print">Print / Save as PDF</button><span>Offline notebook · actual simulator screenshots</span></div>'+''.join(body)+'</main><script>'+script+'</script></body></html>'
(HERE / 'Detachment_Notebook.html').write_text(page, encoding='utf-8')
print(f'Created HTML and complete Markdown: {len(source.split())} words; {len(results)} test results; 2 embedded screenshots.')
