#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
scenario=adaptive_climb.xml
ladder_failure=false
fault=""
headless=false
capture=false
barrier=none
return_home=false
build=true
for arg in "$@"; do
    case "$arg" in
        --city) scenario=city_river.xml ;;
        --ladder-failure) ladder_failure=true ;;
        --missing-support) fault=CATOMS_TEST_DROP_SUPPORT_ACK ;;
        --arrival-fault) fault=CATOMS_TEST_ARRIVAL_ORIENTATION ;;
        --headless) headless=true ;;
        --capture) capture=true ;;
        --moving-obstacle) barrier=wait ;;
        --reroute) barrier=reroute ;;
        --reroute-late) barrier=late; scenario=city_river.xml ;;
        --stop-only) barrier=stop ;;
        --blocked-goal) barrier=goal ;;
        --return) return_home=true ;;
        --no-build) build=false ;;
        *) echo "Usage: bash run-safety-display.sh [--city | --ladder-failure] [--moving-obstacle | --reroute | --reroute-late | --stop-only | --blocked-goal] [--return] [--missing-support | --arrival-fault] [--capture] [--headless] [--no-build]" >&2; exit 1 ;;
    esac
done
if $ladder_failure; then
    if [[ "$scenario" != adaptive_climb.xml || "$barrier" != none ]]; then
        echo "--ladder-failure starts at the final rail. Omit city and barrier options." >&2
        exit 1
    fi
    scenario=ladder_replacement.xml
fi
if [[ "$barrier" != none && "$scenario" == adaptive_climb.xml ]]; then
    scenario=adaptive_bridge.xml
fi
if [[ "$barrier" == goal && "$scenario" == city_river.xml ]]; then
    echo "--blocked-goal uses the eight-Catom bridge scene. Omit --city." >&2
    exit 1
fi
if $build; then bash "$root/run-city.sh" --build-only; fi
export CATOMS_NATIVE_PLANNER="$root/applicationsBin/catoms3DLadderPairs/nativePairPlanner"
if $return_home; then
    export CATOMS_TEST_RESTORE_AFTER_MISSION=1 CATOMS_TEST_RETURN_DELAY=3000000
fi
if [[ -n "$fault" ]]; then export "$fault=1"; fi
if $capture; then export CATOMS_SAFETY_CAPTURE=1; fi
run_dir="$(mktemp -d "$root/applicationsBin/safety-display-run.XXXXXX")"
python3 - "$root/applicationsBin/catoms3DLadderPairs/$scenario" "$run_dir/scenario.xml" "$barrier" "$return_home" <<'PY'
import sys
import xml.etree.ElementTree as ET
tree = ET.parse(sys.argv[1])
world = tree.getroot()
city = world.find('task').get('mission') == 'cityRiver'
barrier = sys.argv[3]
if sys.argv[4] == 'true':
    world.find('task').set('traveler', 'routeProbe')
if not city and world.find('task').get('mission') != 'ladderRepair':
    world.find('customization/motionDelay').set('multiplier', '0.6')
    camera = world.find('camera')
    camera.set('directionSpherical', '-60,35,200')
    camera.set('angle', '40')
if barrier != 'none':
    if barrier == 'wait':
        parked, blocking, after = ('42,15,0', '42,21,0', 0) if city else ('8,0,0', '8,4,0', 0)
    elif barrier == 'late':
        parked, blocking, after = '54,36,0', '50,36,0', 2147
    elif city:
        parked, blocking, after = '54,17,0', '51,20,0', 1452
    elif barrier == 'goal':
        parked, blocking, after = '12,0,0', '12,5,0', 18
    else:
        parked, blocking, after = '6,0,0', '6,4,0', 4
    ET.SubElement(world.find('environment'), 'movingObstacle', {
        'parked': parked,
        'blocking': blocking,
        'afterPivots': str(after),
        'response': 'reroute' if barrier in ('goal', 'late') else barrier,
        'travelMs': '1400',
        'holdMs': '2600',
        'guided': 'false' if city else 'true',
    })
    if not city:
        camera.set('target', '85,45,7' if barrier == 'wait' else '75,38,6')
        camera.set('directionSpherical', '-55,42,175' if barrier == 'wait' else '-8,60,145')
        camera.set('angle', '43')
tree.write(sys.argv[2])
PY
cd "$run_dir"
echo "Live safety display: K show/hide, Space pause/resume, i communication sidebar"
if $ladder_failure; then
    echo "Final rail demo. Red marks the failed motor. A teal ring follows the replacement."
fi
if [[ "$barrier" == wait ]]; then
    if [[ "$scenario" == adaptive_bridge.xml ]] && ! $headless; then
        echo "Watch the orange barrier reach the marked cell. Press Enter when the panel says Waiting to see the clearance and bridge build."
    else
        echo "Watch the Catoms wait while the barrier crosses their route and check the cleared path before continuing."
    fi
elif [[ "$barrier" == reroute || "$barrier" == late ]]; then
    echo "Watch the orange barrier stay in place. Teal arrows show the alternate route for the pair."
elif [[ "$barrier" == stop ]]; then
    echo "Rerouting is off. The Catoms stop at the occupied destination."
elif [[ "$barrier" == goal ]]; then
    echo "A required bridge cell is blocked. The Catoms must stop."
fi
if $return_home; then
    echo "Return begins after the simulated traveler route is verified."
elif [[ "$barrier" == reroute && "$scenario" == adaptive_bridge.xml ]]; then
    echo "Once the bridge is clear, press U to confirm, then D to request return."
fi
echo "Run logs: $run_dir"
if $headless; then
    exec "$root/applicationsBin/catoms3DLadderPairs/catoms3DLadderPairs" -a 12345 -c scenario.xml -t -s 4000000000
fi
exec "$root/applicationsBin/catoms3DLadderPairs/catoms3DLadderPairs" -a 12345 -c scenario.xml -r
