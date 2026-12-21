"""Check native counts and authorization/completion correspondence, not just a PASS label."""
from pathlib import Path
import re
import sys

trace = Path(sys.argv[1]).read_text()
output = re.sub(r'\x1b\[[0-9;]*m', '', Path(sys.argv[2]).read_text())
assert 'ABORT ' not in trace
summary = next(line for line in reversed(trace.splitlines()) if line.startswith('SUMMARY '))
assert 'finalTargetMatched=1' in summary and 'finalComponents=1' in summary
assert 'permanentPairsIntact=18' in summary
assert 'physicalBalance=NOT_MODELED' in summary
starts = re.findall(r'^DETACH_GUARD_START pair=P(\d+) moving=(\d+) authorization=(\d+)', trace, re.M)
ends = re.findall(r'^DETACH_GUARD_COMPLETE pair=P(\d+) moving=(\d+)', trace, re.M)
assert starts and len(starts) == len(ends)
assert len({token for _, _, token in starts}) == len(starts)
assert len(starts) == len(re.findall(r'^PIVOT_START ', trace, re.M))
assert len(starts) == len(re.findall(r'^PARTNER_APPROVAL_RX ', trace, re.M))
assert len(starts) == len(re.findall(r'^SUPPORT_APPROVAL_RX ', trace, re.M))
assert len(starts) == int(re.search(r'Number of motions processed:\s*(\d+)', output)[1])
active = {}
for line in trace.splitlines():
    start = re.match(r'DETACH_GUARD_START pair=P(\d+) moving=(\d+)', line)
    end = re.match(r'DETACH_GUARD_COMPLETE pair=P(\d+) moving=(\d+)', line)
    if start:
        pair, mobile = start.groups()
        assert pair not in active
        active[pair] = mobile
    if end:
        pair, mobile = end.groups()
        assert active.pop(pair) == mobile
assert not active
print(f'PASS integration: {len(starts)} guarded native motions; every start has approvals and exact-pose completion; ladder target matched.')
print(f'Conflict wait checks: {trace.count("DETACH_GUARD_WAIT")}; topology: ' + re.search(r'maxCheckpointComponents=\d+', summary)[0])
