"""Run the last-rail motor fault and check actual rotations and communication."""
from test_adaptive import OUT, fields, run
from test_live_safety import audit_display


SCENE = 'ladder_replacement.xml'


def without_reserve(root):
    root.find('task').set('availableModules', '40')
    del root.find('blockList')[-2:]


def healthy_motors(root):
    environment = root.find('environment')
    environment.remove(environment.find('motorFailure'))


def swap_spares(root):
    blocks = root.find('blockList')
    blocks[-1], blocks[-2] = blocks[-2], blocks[-1]


def check_team_selection():
    # Keep the same ladder geometry. Change only the fault or the reserve IDs.
    for name, change, team in [('healthy_motors', healthy_motors, {'25', '26'}),
                               ('swapped_spares', swap_spares, {'25', '42'})]:
        trace, report = run(name, SCENE, change=change, expected='LADDER_COMPLETE',
                            complete=True, env={'CATOMS_TEST_RESTORE_AFTER_MISSION': '0'})
        assert report['verified_structures'] == ['LADDER']
        assert {fields(line)['moving'] for line in trace.splitlines() if ' PIVOT_START ' in line} == team
        if change is healthy_motors:
            assert ' MOTOR_FAILURE ' not in trace and ' SPARE_ASSIGNED ' not in trace
        else:
            assert ' SPARE_ASSIGNED failed=26 spare=42 partner=25' in trace
            assert ' SPARE_ATTACHED spare=42 dest=(59,26,13)' in trace


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    check_team_selection()
    trace, report = run('no_reserve', SCENE, change=without_reserve,
                        expected='no_safe_replacement_available')
    assert 'MOTOR_FAILURE_RECEIVED robot=26' in trace
    assert ' SPARE_ASSIGNED ' not in trace and ' PIVOT_START ' not in trace
    assert report['outcome'] == 'BLOCKED' and report['native_pivots'] == 0

    trace, report = run('installed_fault', SCENE,
                        change=lambda root: root.find('environment/motorFailure').set('module', '7'),
                        expected='unsupported_motor_fault_location')
    assert 'MOTOR_FAILURE_RECEIVED robot=7' in trace
    assert report['outcome'] == 'BLOCKED' and report['native_pivots'] == 0

    trace, report = run('ladder_replacement', SCENE, complete=True,
                        expected='MISSION_RESTORED exact=1 positions=1 orientations=1 connectors=1')
    markers = [
        'a=25 b=26 role=LADDER_RAIL', ' MOTOR_FAILURE robot=26 ',
        ' MOTOR_FAILURE_RECEIVED robot=26', ' SPARE_ASSIGNED failed=26 spare=41 partner=25',
        'a=25 b=41 role=LADDER_RAIL', ' PIVOT_START ', ' SPARE_ATTACHED spare=41 dest=(59,26,13)',
        ' LADDER_COMPLETE assembled=40 rails=28 yellow=12 rungs=4 landingContacts=2',
        ' FINAL_CONNECTOR_CHECK freshReports=42 bothEndpoints=VERIFIED',
        ' TRAVELER_ROUTE_VERIFIED ', ' MISSION_RETURN_BEGIN ', ' MISSION_RESTORED ',
    ]
    indices = [trace.index(marker) for marker in markers]
    assert indices == sorted(indices)
    assert trace.count(' SPARE_ASSIGNED ') == 1
    moves = [fields(line) for line in trace.splitlines() if ' PIVOT_START ' in line]
    assert {m['moving'] for m in moves} == {'25', '41'}
    assert all(m['pivot'] != '26' for m in moves)
    assert moves[41]['moving'] == '41' and moves[41]['dest'] == '(59,26,13)'
    assert report['verified_structures'] == ['LADDER'] and report['outcome'] == 'RESTORED'
    assert report['native_pivots'] == 84 and report['reverse_pivots'] == 42
    assert report['exact_original_cells'] and report['exact_original_orientations']
    assert audit_display(trace, require_completion=True)['verified_transactions'] == 84
    print('PASS  C41 replaced C26, the ladder and return were verified, and both unsafe cases stopped.')


if __name__ == '__main__':
    main()
