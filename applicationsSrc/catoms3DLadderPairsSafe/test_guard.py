from pathlib import Path
import os
import re
import subprocess
import json

root = Path(__file__).resolve().parents[2]
app = root / 'applicationsBin/catoms3DLadderPairsSafe'
binary = app / 'catoms3DLadderPairs'
results = []
faults = dict(stale_scene='STALE_PARTICIPANT', occupied_target='TARGET_OCCUPIED',
              out_of_bounds='TARGET_OUT_OF_BOUNDS', pair_separated='PAIR_SEPARATED',
              pivot_busy='DETACH_GUARD_TIMEOUT', drop_ready='DETACH_GUARD_TIMEOUT',
              arrival_mismatch='DETACH_GUARD_ARRIVAL_MISMATCH', duplicate_dispatch='')
for fault, reason in faults.items():
    folder = app / 'guard-tests' / fault
    folder.mkdir(parents=True, exist_ok=True)
    limit = '3300000' if fault == 'duplicate_dispatch' else '10000000'
    p = subprocess.run([str(binary), '-t', '-R', '-c', str(app/'config.xml'), '-s', limit],
                       cwd=folder, env={**os.environ, 'ZAHRAA_GUARD_FAULT': fault},
                       capture_output=True, text=True, timeout=60)
    output = re.sub(r'\x1b\[[0-9;]*m', '', p.stdout+p.stderr)
    (folder/'output.log').write_text(output)
    trace = (folder/'ladder_pairs_trace.log').read_text()
    passed = reason in trace and p.returncode == 2
    if fault == 'pivot_busy':
        # Another independent pair may move during the busy pair's bounded wait.
        passed &= 'DETACH_GUARD_START pair=P1 ' not in trace
    elif fault == 'arrival_mismatch':
        passed &= 'DETACH_GUARD_START' in trace and 'DETACH_GUARD_COMPLETE pair=P1 ' not in trace
    elif fault == 'duplicate_dispatch':
        tokens = re.findall(r'DETACH_GUARD_START .* authorization=(\d+)', trace)
        passed &= bool(tokens) and len(tokens) == len(set(tokens))
        passed &= 'ABORT ' not in trace and 'DETACH_GUARD_COMPLETE' in trace
    else:
        passed &= 'DETACH_GUARD_START' not in trace and 'Number of motions processed: 0' in output
    results.append(dict(case=fault, passed=bool(passed), expected=reason))
    print(('PASS ' if passed else 'FAIL ') + fault, flush=True)
(app/'guard-tests/results.json').write_text(json.dumps(results, indent=2))
raise SystemExit(0 if all(r['passed'] for r in results) else 1)
