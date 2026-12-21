"""Check live display evidence against actual controller events.

These are executable integration tests, not a simulated set of display values.
The existing independent trace evaluator also checks every accepted native
movement, support graph, approval and attachment handshake in each run.
"""
import collections
import json

from test_adaptive import OUT, check_fixtures, fields, run


def audit_display(text, *, require_completion):
    events = collections.defaultdict(list)
    checks = collections.defaultdict(list)
    for index, line in enumerate(text.splitlines()):
        row = fields(line)
        if 'tx' not in row:
            continue
        tx = int(row['tx'])
        events[tx].append((index, line, row))
        if ' SAFETY_DISPLAY ' in line:
            assert row['check'] in {'collision', 'source', 'pivot', 'partner', 'attachment'}, line
            assert row['state'] in {'PASS', 'WAIT', 'BLOCKED'}, line
            checks[tx].append((index, row['check'], row['state']))

    assert checks, 'No live safety evidence was published by the executable'
    starts = set()
    verified = set()
    passed_attachment = set()
    for tx, rows in events.items():
        transaction_checks = checks.get(tx, ())
        approvals = {9: [], 11: []}
        arrival, attachment_ack, start, accepted = [], [], [], []
        for index, line, row in rows:
            if ' APPROVAL ' in line:
                approvals[int(row['kind'])].append(index)
            if ' ARRIVAL_POSE ' in line:
                arrival.append(index)
            if ' COMPLETE_ACK_RX ' in line:
                attachment_ack.append(index)
            if ' PIVOT_START ' in line:
                start.append(index)
            if ' PIVOT_VERIFIED ' in line:
                accepted.append(index)
        for index, check, state in transaction_checks:
            if state != 'PASS':
                continue
            if check == 'partner':
                assert approvals[9] and min(approvals[9]) < index, (
                    tx, 'Partner display passed before an accepted partner reply')
            if check == 'pivot':
                assert approvals[11] and min(approvals[11]) < index, (
                    tx, 'Pivot display passed before an accepted support reply')
            if check == 'attachment':
                assert arrival and min(arrival) < index, (
                    tx, 'Attachment display passed before a measured arrival')
                assert attachment_ack and min(attachment_ack) < index, (
                    tx, 'Attachment display passed before the second endpoint reply')
                assert accepted and index < min(accepted), (
                    tx, 'Attachment display has no matching accepted coordinator completion')
                passed_attachment.add(tx)
        if start:
            assert len(start) == 1, (tx, 'Duplicate native start')
            starts.add(tx)
            for check in ('collision', 'source', 'pivot', 'partner'):
                assert any(i < start[0] and c == check and state == 'PASS'
                           for i, c, state in transaction_checks), (
                    tx, check, 'Native motion started without displayed safety evidence')
            assert any(i < start[0] and c == 'attachment' and state == 'WAIT'
                       for i, c, state in transaction_checks), (
                tx, 'Attachment was not shown as pending when native motion started')
        if accepted:
            verified.add(tx)

    if require_completion:
        assert starts and starts == verified == passed_attachment, (
            'Display/physical completion transaction mismatch', starts, verified, passed_attachment)
    return {
        'transactions_with_display_evidence': len(checks),
        'native_starts': len(starts),
        'verified_transactions': len(verified),
        'attachment_pass_transactions': len(passed_attachment),
    }


def main():
    check_fixtures()
    OUT.mkdir(parents=True, exist_ok=True)
    results = []

    text, report = run('display_normal', 'adaptive_climb.xml',
                       expected='VERIFY strategy=CLIMB_FRAME')
    result = audit_display(text, require_completion=True)
    assert report['native_pivots'] == 23, report
    results.append(dict(case='normal_climb', passed=True, **result))
    print('PASS display: all 23 native pivots show approvals and confirmed attachment in event order', flush=True)

    text, report = run('display_missing_support', 'adaptive_climb.xml',
                       env={'CATOMS_TEST_DROP_SUPPORT_ACK': '1'},
                       expected='communication_or_motion_timeout')
    result = audit_display(text, require_completion=False)
    lines = [fields(line) for line in text.splitlines() if ' SAFETY_DISPLAY ' in line]
    assert report['native_pivots'] == result['native_starts'] == 0, report
    assert any(row['check'] == 'pivot' and row['state'] == 'WAIT' for row in lines)
    assert any(row['check'] == 'pivot' and row['state'] == 'BLOCKED' for row in lines)
    assert not any(row['check'] == 'pivot' and row['state'] == 'PASS' for row in lines)
    assert not any(row['check'] == 'attachment' and row['state'] == 'PASS' for row in lines)
    # Other genuine evidence remains valid; a lost reply is not a collision.
    assert any(row['check'] == 'collision' and row['state'] == 'PASS' for row in lines)
    assert any(row['check'] == 'partner' and row['state'] == 'PASS' for row in lines)
    assert not any(row['check'] == 'collision' and row['state'] == 'BLOCKED' for row in lines)
    results.append(dict(case='missing_support_approval', passed=True, **result))
    print('PASS display: missing support stays pending, then blocks without a false PASS or native start', flush=True)

    text, report = run('display_stale_duplicates', 'adaptive_climb.xml',
                       env={'CATOMS_TEST_DUPLICATE_PHYSICAL': '1',
                            'CATOMS_TEST_STALE_PHYSICAL': '1'},
                       expected='VERIFY strategy=CLIMB_FRAME')
    result = audit_display(text, require_completion=True)
    assert ' STALE_PHYSICAL_IGNORED ' in text
    assert ' DUPLICATE_CONSENT_IGNORED ' in text
    assert report['native_pivots'] > 0, report
    results.append(dict(case='stale_and_duplicate_messages', passed=True, **result))
    print('PASS display: stale and duplicate traffic cannot create premature approval or attachment PASS', flush=True)

    (OUT / 'live-safety-summary.json').write_text(json.dumps(results, indent=2) + '\n')
    print('PASS live safety integration: 3/3 cases, including independent physical trace assertions', flush=True)


if __name__ == '__main__':
    main()
