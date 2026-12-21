"""Exercise the barrier in the short and city scenarios.

The existing trace auditor checks every pivot. These checks also require the
barrier to block the intended destination, remain clear of stationary Catoms,
and leave the movement pending until both the path and approvals are fresh.
"""
import argparse
import xml.etree.ElementTree as ET

from test_adaptive import OUT, fields, position, run


def add_barrier(root, parked, blocking='8,6,0', guided=False):
    ET.SubElement(
        root.find('environment'),
        'movingObstacle',
        parked=parked,
        blocking=blocking,
        afterPivots='0',
        travelMs='300',
        holdMs='500',
        guided='true' if guided else 'false',
    )


def event(lines, name):
    records = [(index, fields(line)) for index, line in enumerate(lines)
               if f' {name} ' in line]
    assert len(records) == 1, (name, records)
    return records[0]


def check_delayed_pivot(trace, destination):
    lines = trace.splitlines()
    entered, enter_record = event(lines, 'OBSTACLE_ENTER')
    held, wait_record = event(lines, 'OBSTACLE_WAIT')
    retracted, retract_record = event(lines, 'OBSTACLE_RETRACT')
    cleared, clear_record = event(lines, 'OBSTACLE_RESUME')
    tx = enter_record['tx']
    assert all(row['tx'] == tx for row in (wait_record, retract_record, clear_record))
    assert wait_record['revision'] == '1' and clear_record['revision'] == '2'
    assert wait_record['occupied'] == '1' and clear_record['occupied'] == '0'
    assert entered < held < retracted < cleared
    assert not any(' PIVOT_START ' in line for line in lines[:cleared])
    assert any(' SAFETY_DISPLAY ' in line and fields(line).get('tx') == tx
               and 'check=collision state=WAIT' in line
               for line in lines[entered:cleared]), 'missing live wait indication'

    starts = [(index, fields(line)) for index, line in enumerate(lines)
              if ' PIVOT_START ' in line]
    first_start, first_move = starts[0]
    assert first_move['tx'] == tx and position(first_move['dest']) == destination
    approvals = [(index, fields(line)) for index, line in enumerate(lines)
                 if ' APPROVAL ' in line and fields(line).get('tx') == tx]
    assert sorted(row['kind'] for _, row in approvals) == ['11', '9']
    assert all(cleared < index < first_start for index, _ in approvals)


def test_wait_then_continue():
    trace, report = run(
        'obstacle_wait_then_continue',
        'adaptive_climb.xml',
        change=lambda root: add_barrier(root, '8,12,0'),
        expected='VERIFY strategy=CLIMB_FRAME',
    )
    check_delayed_pivot(trace, (8, 6, 0))
    assert report['outcome'] == 'WAIT_PURPOSE' and report['native_pivots'] == 23
    print('PASS moving obstacle: fresh clearance and both approvals precede the delayed pivot',
          flush=True)


def test_unsafe_barrier_path():
    # The gate would have to pass through Catom 7 at (8, 5, 0).
    trace, report = run(
        'obstacle_unsafe_path',
        'adaptive_climb.xml',
        change=lambda root: add_barrier(root, '8,0,0'),
        expected='moving_obstacle_sweep_unsafe',
    )
    assert report['outcome'] == 'BLOCKED' and report['native_pivots'] == 0
    assert ' OBSTACLE_RESUME ' not in trace and ' PIVOT_START ' not in trace
    print('PASS moving obstacle: a sweep through a Catom is refused before any pivot', flush=True)


def test_guided_bridge():
    trace, report = run(
        'obstacle_guided_bridge',
        'adaptive_bridge.xml',
        change=lambda root: add_barrier(root, '8,0,0', '8,4,0', guided=True),
        expected='VERIFY strategy=BRIDGE',
    )
    check_delayed_pivot(trace, (8, 4, 0))
    assert report['outcome'] == 'WAIT_PURPOSE' and report['native_pivots'] == 19
    print('PASS guided bridge: timed headless run completes all 19 safe movements', flush=True)


def test_incomplete_observation():
    # The moving Catom can see the destination, but the parking cell is
    # beyond its sensor range. This must not authorize the held movement.
    trace, report = run(
        'obstacle_incomplete_observation',
        'adaptive_climb.xml',
        change=lambda root: add_barrier(root, '8,15,0'),
        expected='moving_obstacle_observation_timeout',
    )
    assert report['outcome'] == 'BLOCKED' and report['native_pivots'] == 0
    assert ' OBSTACLE_ENTER ' in trace and ' OBSTACLE_RESUME ' not in trace
    assert ' PIVOT_START ' not in trace
    print('PASS moving obstacle: incomplete observations leave the movement blocked', flush=True)


def test_city():
    trace, report = run(
        'city_moving_obstacle',
        'city_river.xml',
        change=lambda root: add_barrier(root, '42,15,0', '42,21,0'),
        env={'CATOMS_TEST_RESTORE_AFTER_MISSION': '0'},
        expected='LADDER_COMPLETE',
        complete=True,
    )
    check_delayed_pivot(trace, (42, 21, 0))
    assert report['far_bank_modules'] == 40 and report['roof_route_steps'] > 0
    assert report['outcome'] == 'COMPLETED' and report['unauthorized_pivots'] == 0
    print('PASS city with moving obstacle: bridge crossing, Catom recovery, ladder and roof route verified', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--city', action='store_true', help='Run the full city acceptance case')
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if args.city:
        test_city()
    else:
        test_wait_then_continue()
        test_guided_bridge()
        test_unsafe_barrier_path()
        test_incomplete_observation()
