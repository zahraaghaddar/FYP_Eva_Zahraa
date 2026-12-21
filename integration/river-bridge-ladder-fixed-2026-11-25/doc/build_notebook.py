"""Render the repository notebook offline, preserving its CSS and concept SVGs."""
from pathlib import Path
import html
import re

folder=Path(__file__).resolve().parent
source=(folder/'Fixes_Notebook.md').read_text(encoding='utf-8')
target=folder/'Fixes_Notebook.html'
previous=target.read_text(encoding='utf-8') if target.exists() else ''
style=re.search(r'<style>(.*?)</style>',previous,re.S)
css=style.group(1) if style else 'body{font:16px/1.6 system-ui;max-width:1000px;margin:40px auto}table{border-collapse:collapse}td,th{border:1px solid #ccc;padding:10px}pre{white-space:pre-wrap}'
figures=re.findall(r'<figure class="diagram">.*?</figure>',previous,re.S)

def inline(text):
    escaped=html.escape(text)
    codes=[]
    def code(match):
        codes.append('<code>'+match[1]+'</code>')
        return f'CODETOKEN{len(codes)-1}TOKEN'
    escaped=re.sub(r'`([^`]+)`',code,escaped)
    escaped=re.sub(r'\*\*(.+?)\*\*',r'<strong>\1</strong>',escaped)
    escaped=re.sub(r'\[([^\]]+)\]\(([^)]+)\)',r'<a href="\2">\1</a>',escaped)
    for index,value in enumerate(codes):escaped=escaped.replace(f'CODETOKEN{index}TOKEN',value)
    return escaped

lines=source.splitlines();blocks=[];nav=[];index=0;section=0
title=lines[0].removeprefix('# ')
while index<len(lines):
    line=lines[index]
    if not line.strip():index+=1;continue
    if line.startswith('# '):index+=1;continue
    if line.startswith('```'):
        code=[];index+=1
        while index<len(lines) and not lines[index].startswith('```'):
            code.append(lines[index]);index+=1
        blocks.append('<pre><code>'+html.escape('\n'.join(code))+'</code></pre>');index+=1;continue
    heading=re.match(r'(#{2,6}) (.+)',line)
    if heading:
        level=len(heading[1]);label=heading[2]
        if level==2:
            section+=1;anchor='s'+str(section);nav.append((anchor,label))
            blocks.append(f'<h2 id="{anchor}">{inline(label)}</h2>')
            if label.startswith('4.') and figures:blocks.append(figures[0])
            if label.startswith('6.') and len(figures)>1:blocks.append(figures[1])
        else:blocks.append(f'<h{level}>{inline(label)}</h{level}>')
        index+=1;continue
    if line.startswith('|'):
        rows=[]
        while index<len(lines) and lines[index].startswith('|'):
            cells=[cell.strip() for cell in lines[index].strip().strip('|').split('|')]
            if not all(re.fullmatch(r':?-+:?',cell) for cell in cells):rows.append(cells)
            index+=1
        header='<tr>'+''.join('<th>'+inline(cell)+'</th>' for cell in rows[0])+'</tr>'
        body=''.join('<tr>'+''.join('<td>'+inline(cell)+'</td>' for cell in row)+'</tr>' for row in rows[1:])
        blocks.append('<div class="table-wrap"><table><thead>'+header+'</thead><tbody>'+body+'</tbody></table></div>');continue
    if line.startswith('- '):
        items=[]
        while index<len(lines) and lines[index].startswith('- '):
            items.append('<li>'+inline(lines[index][2:])+'</li>');index+=1
        blocks.append('<ul>'+''.join(items)+'</ul>');continue
    if line.startswith('> '):
        quote=[]
        while index<len(lines) and lines[index].startswith('> '):quote.append(lines[index][2:]);index+=1
        blocks.append('<blockquote>'+inline(' '.join(quote))+'</blockquote>');continue
    paragraph=[line];index+=1
    while index<len(lines) and lines[index].strip() and not re.match(r'^(#|\||```|- |> )',lines[index]):
        paragraph.append(lines[index]);index+=1
    blocks.append('<p>'+inline(' '.join(paragraph))+'</p>')

navigation=''.join(f'<a href="#{anchor}">{html.escape(label)}</a>' for anchor,label in nav)
page='<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>'+html.escape(title)+'</title><style>'+css+'</style></head><body>'
page+='<header class="hero"><div class="eyebrow">Zahraa and Eva · Project notebook</div><h1>'+html.escape(title)+'</h1><p>What changed, how the safety checks work, and what the actual tests establish.</p></header>'
page+='<div class="layout"><aside><strong>Notebook contents</strong>'+navigation+'</aside><main>'+'\n'.join(blocks)+'</main></div>'
page+='<footer class="footer">Separate fixed project copy. Concept diagrams explain algorithms; recorded test results are identified in the evidence table.</footer></body></html>'
target.write_text(page,encoding='utf-8')
assert len(nav)>=10 and len(figures)==2
print(f'Built {target.name}: {len(nav)} sections, {len(figures)} labeled concept diagrams, no external dependencies.')
