"""Check real VisibleSim rotations when the moving barrier stays on the route."""
import argparse
import xml.etree.ElementTree as ET

from test_adaptive import OUT, fields, position, run
from test_live_safety import audit_display
from test_moving_obstacle import event


def barrier(response, parked='6,0,0', blocking='6,4,0', after=4):
    def configure(root):
        ET.SubElement(root.find('environment'), 'movingObstacle', parked=parked,
                      blocking=blocking, afterPivots=str(after), response=response,
                      travelMs='300', holdMs='500', guided='true')
    return configure


def verify_cancel(trace, checkpoint, destination):
    lines = trace.splitlines()
    entered, original = event(lines, 'OBSTACLE_ENTER')
    waiting, reading = event(lines, 'OBSTACLE_WAIT')
    cancelled, record = event(lines, 'OBSTACLE_CANCEL')
    assert entered < waiting < cancelled
    assert sum(' PIVOT_VERIFIED ' in line for line in lines[:entered]) == checkpoint
    assert int(record['pivots']) == checkpoint
    assert position(original['dest']) == position(reading['dest']) == destination
    assert reading['revision'] == '1' and reading['occupied'] == '1'
    assert original['tx'] == reading['tx'] == record['tx']
    assert ' OBSTACLE_RETRACT ' not in trace and ' OBSTACLE_RESUME ' not in trace
    for line in lines[entered:]:
        if ' APPROVAL ' in line or ' PIVOT_START ' in line:
            assert fields(line)['tx'] != original['tx'], line
        if ' PIVOT_START ' in line:
            assert position(fields(line)['dest']) != destination, line
    assert not any(' PIVOT_START ' in line for line in lines[entered:cancelled])
    return lines, cancelled, record


def verify_detour(trace, report, checkpoint, destination, count):
    lines, cancelled, record = verify_cancel(trace, checkpoint, destination)
    search, goal = event(lines, 'OBSTACLE_REPLAN')
    planned, plan = event(lines, 'OBSTACLE_DETOUR')
    assert cancelled < search < planned
    assert record['tx'] == goal['tx'] == plan['cancelledTx']
    assert record['pair'] == goal['pair'] == plan['pair']
    assert {goal['ga'], goal['gb']} == {plan['ga'], plan['gb']}
    assert any(' NATIVE_PLAN_SEARCH ' in line for line in lines[search:planned])
    assert not any(' PIVOT_START ' in line or ' APPROVAL ' in line
                   for line in lines[cancelled:planned])
    first = next(fields(line) for line in lines[planned:] if ' PIVOT_START ' in line)
    assert first['dest'] == plan['firstDest'] and int(first['tx']) > int(record['tx'])
    assert report['native_pivots'] == 2 * report['reverse_pivots']
    assert report['outcome'] == 'RESTORED'
    assert report['exact_original_cells'] and report['exact_original_orientations']
    assert report['physical_partner_breaks'] == report['unauthorized_pivots'] == 0
    audit_display(trace, require_completion=True)
    for key in ('source_connectivity_checks', 'partner_approvals',
                'support_approvals', 'completion_confirmations'):
        assert report[key] == report['native_pivots']
    _, restored = event(lines, 'MISSION_RESTORED')
    assert restored['connectors'] == '1' and int(restored['freshReports']) == count
    print(f"PASS {count} Catoms, {plan['steps']} replacement pivots, "
          f"{report['reverse_pivots']} forward and reverse, exact return", flush=True)


def test_bridge():
    trace, report = run('bridge_detour_return', 'adaptive_bridge.xml',
                        change=barrier('reroute'), complete=True)
    verify_detour(trace, report, 4, (6, 4, 0), 8)
    assert report['verified_structures'] == ['BRIDGE']

    trace, report = run('bridge_stop_only', 'adaptive_bridge.xml',
                        change=barrier('stop'), expected='persistent_obstacle_stop_only')
    verify_cancel(trace, 4, (6, 4, 0))
    assert report['native_pivots'] == 4 and report['outcome'] == 'BLOCKED'
    assert ' OBSTACLE_REPLAN ' not in trace

    trace, report = run('bridge_target_occupied', 'adaptive_bridge.xml',
                        change=barrier('reroute', '12,0,0', '12,5,0', 18),
                        expected='persistent_obstacle_occupies_required_target')
    verify_cancel(trace, 18, (12, 5, 0))
    assert report['native_pivots'] == 18 and report['outcome'] == 'BLOCKED'
    assert ' OBSTACLE_DETOUR ' not in trace

    trace, report = run('detour_missing_observation', 'adaptive_climb.xml',
                        change=barrier('reroute', '8,15,0', '8,6,0', 0),
                        expected='moving_obstacle_observation_timeout')
    assert report['native_pivots'] == 0 and report['outcome'] == 'BLOCKED'
    assert ' OBSTACLE_REPLAN ' not in trace

    trace, report = run('detour_missing_support', 'adaptive_bridge.xml',
                        change=barrier('reroute', '8,0,0', '8,4,0', 0),
                        env={'CATOMS_TEST_DROP_SUPPORT_ACK': '1'},
                        expected='communication_or_motion_timeout')
    verify_cancel(trace, 0, (8, 4, 0))
    assert ' OBSTACLE_DETOUR ' in trace and ' PIVOT_START ' not in trace
    assert report['native_pivots'] == 0 and report['outcome'] == 'BLOCKED'

    # The second pair's obstacle now covers the first pair's earlier route.
    # The inverse trajectory has to be refused even with a saved certificate.
    trace, report = run('bridge_blocked_inverse', 'adaptive_bridge.xml',
                        change=barrier('reroute', '8,0,0', '8,4,0', 7),
                        complete=True, expected='native_grant_revalidation_failed')
    verify_cancel(trace, 7, (8, 4, 0))
    assert report['outcome'] == 'BLOCKED' and report['reverse_pivots'] > 0
    assert report['unauthorized_pivots'] == 0 and report['restorations'] == 0
    assert trace.index(' MISSION_RETURN_BEGIN ') < trace.index('native_grant_revalidation_failed')
    assert ' MISSION_RESTORED ' not in trace


def test_city():
    trace, report = run('city_detour_return', 'city_river.xml',
                        change=barrier('reroute', '54,17,0', '51,20,0', 1452),
                        complete=True, env={'CATOMS_TEST_TIMEOUT': '2400'})
    verify_detour(trace, report, 1452, (51, 20, 0), 40)
    assert report['far_bank_modules'] == 40 and report['roof_route_steps'] > 0
    assert trace.index(' CITY_FAR_BANK_VERIFIED ') < trace.index(' OBSTACLE_ENTER ')
    assert trace.index(' OBSTACLE_DETOUR ') < trace.index(' CITY_BUILDING_REACHED ')


def test_city_late():
    trace, report = run('city_late_detour_return', 'city_river.xml',
                        change=barrier('reroute', '54,36,0', '50,36,0', 2147),
                        complete=True, env={'CATOMS_TEST_TIMEOUT': '2400'})
    verify_detour(trace, report, 2147, (50, 36, 0), 40)
    assert report['far_bank_modules'] == 40 and report['roof_route_steps'] > 0
    assert trace.index(' CITY_BUILDING_REACHED ') < trace.index(' OBSTACLE_ENTER ')
    assert trace.index(' OBSTACLE_DETOUR ') < trace.index(' LADDER_COMPLETE ')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--city', action='store_true')
    parser.add_argument('--city-late', action='store_true')
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if args.city_late:
        test_city_late()
    elif args.city:
        test_city()
    else:
        test_bridge()
