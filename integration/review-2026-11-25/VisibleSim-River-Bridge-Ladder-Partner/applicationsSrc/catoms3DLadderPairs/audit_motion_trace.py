"""Independently reconstruct occupancy and inverse order from primitive records.

Does not accept SUMMARY PASS strings as evidence of movement correctness.
"""
import collections
import json
import pathlib
import re
import sys

trace_path = pathlib.Path(sys.argv[1])
lines = trace_path.read_text().splitlines()

def cell(value):
    return tuple(map(int, value.strip('()').split(',')))

def field(line, name):
    match = re.search(r'(?:^|\s)' + re.escape(name) + r'=([^\s]+)', line)
    assert match, (name, line)
    return match.group(1)

positions = {}
for line in lines:
    if line.startswith('PAIR id='):
        pair = int(field(line, 'id')[1:])
        a, b = field(line, 'initial').split('--')
        positions[2 * pair - 1] = cell(a)
        positions[2 * pair] = cell(b)
initial = dict(positions)
assert len(initial) == 36 and len(set(initial.values())) == 36
partner_acks = collections.Counter()
support_acks = collections.Counter()
starts = {}
forward = []
reverse = []
reversing = False
completes = 0
for line in lines:
    if line.startswith('SUMMARY '):
        reversing = True
    elif line.startswith('PARTNER_APPROVAL_RX '):
        partner_acks[field(line, 'requestId')] += 1
    elif line.startswith('SUPPORT_APPROVAL_RX '):
        support_acks[field(line, 'requestId')] += 1
    elif line.startswith('PIVOT_START '):
        auth = field(line, 'authorizedBy')
        assert auth not in starts
        moving = int(field(line, 'moving'))
        pivot = int(field(line, 'pivot'))
        source = cell(field(line, 'source'))
        destination = cell(field(line, 'destination'))
        assert positions[moving] == source
        assert pivot != moving and pivot in positions
        assert destination not in positions.values()
        assert partner_acks[field(line, 'partnerApproval')] == 1
        assert support_acks[field(line, 'supportApproval')] == 1
        assert field(line, 'nativeEvent') == 'Catoms3DRotationStartEvent'
        record = (moving, pivot, source, destination)
        starts[auth] = record
        (reverse if reversing else forward).append(record)
    elif line.startswith('PIVOT_COMPLETE '):
        auth = field(line, 'authorizedBy')
        moving, pivot, source, destination = starts.pop(auth)
        assert int(field(line, 'moving')) == moving
        assert cell(field(line, 'source')) == source
        assert cell(field(line, 'destination')) == destination
        assert destination not in positions.values()
        positions[moving] = destination
        assert len(set(positions.values())) == 36
        completes += 1
assert not starts
assert forward and reverse
assert reverse == [(m, p, d, s) for m, p, s, d in reversed(forward)]
assert initial == positions
report = dict(forward_pivots=len(forward), reverse_pivots=len(reverse),
              completed_pivots=completes, partner_approvals=sum(partner_acks.values()),
              support_approvals=sum(support_acks.values()),
              exact_primitive_inverse=True, unique_occupancy_at_completions=True,
              exact_initial_restoration=True,
              limitation='trace audit does not independently simulate swept geometry or mechanical stability')
print(json.dumps(report, indent=2))
