# Zahraa's standalone paired detachment

This is the current detachment-only deliverable in `applicationsSrc/safeDetach`. It uses Eva's paired movement convention as a reference, without invoking her ladder planner, ladder targets, construction waves or attachment protocol. The earlier `catoms3DLadderPairsSafe` experiment is separate and is not the application to run for this work.

## What the demonstration does

Eight Catoms begin in a connected ground-level line. Catoms 1 and 2 form the requested departure pair. The other six remain stationary. The pair alternates native rotations and stops in a nearby staging position:

| Step | Moving Catom | Stationary partner/pivot | Destination |
|---|---|---|---|
| 1 | 1 | 2 | (5,6,0) |
| 2 | 2 | 1 | (4,6,0) |
| 3 | 1 | 2 | (4,7,0) |
| 4 | 2 | 1 | (5,7,0) |
| 5 | 1 | 2 | (5,8,0) |
| 6 | 2 | 1 | (4,8,0) |

The final pair has no adjacency to the source, its two members remain adjacent, and the six-Catom source is connected. Every predicted stable component must have a path to a ground contact. The application then stops; it forms no ladder. The route uses Eva's alternating partner-supported movement convention, with sideways destinations chosen for this standalone example. Both partners stay at z=0 at every endpoint and finish beside each other, rather than vertically stacked.

## How it works

The XML declares disjoint pairs covering all modules and identifies the pair requested for release. Each move is a proposed single native rotation. The controller checks the scene, pair membership, alternating turns, fixed modules, reciprocal neighbor connections, bounds and destination occupancy. Breadth-first search checks pair adjacency and grounded components in the predicted endpoint scene, and checks that removing the requested departure members leaves a connected source.

For this detachment stage the stationary pair member must also be the native pivot. A real `DETACH_PREPARE` message travels from mover to partner/pivot, and `PIVOT_READY` returns before motion. The receiver therefore authorizes both partner and support roles; this is a two-message departure handshake, not a copy of Eva's separate four-message exchange for cases with a different external pivot.

The controller matches a legal VisibleSim rotation, including native blocking-cell clearance, and verifies its reversible endpoint. Immediately before dispatch it checks the scene again and re-evaluates the move. Only one rotation can be in flight. After native completion it verifies exact position/orientation, pair topology and pivot adjacency. Only then may the next member move. Missing readiness or completion times out; invalid requests stop execution.

Completing the list alone is insufficient: `finishPairs()` checks that each released member is adjacent only to its own partner and that the remaining source is connected. A script that stops while still attached fails. The successful endpoint is logged as `PASS PAIRS_RELEASED ... ladder_formation=0`.

## Run

In Ubuntu / WSL:

```sh
cd /mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master
make -C applicationsSrc/safeDetach -j2
cd applicationsBin/safeDetach
sh run-paired.sh
```

The launcher selects `config-paired.xml` explicitly. Use `r` to run if paused and `i` for VisibleSim's communication sidebar. The green wireframe marks the current primitive destination; red marks the mover, yellow the partner/pivot, and blue the source. The interface identifies this as paired detachment only and displays safety results.

Headless verification:

```sh
./safeDetach -t -R -c config-paired.xml
```

From the project root:

```sh
make -C applicationsSrc/safeDetach test-paired test-sequential test-communication
```

## Files and test evidence

- `applicationsSrc/safeDetach/safeDetach.cpp`: paired mode, predicted scene checks, alternating turns, departure handshake, revalidation and final separation check.
- `applicationsSrc/safeDetach/pairedSafety.h`: pair validation and grounded-component BFS shared with the earlier integration experiment.
- `applicationsBin/safeDetach/config-paired.xml`: standalone scene and six-step departure route.
- `applicationsBin/safeDetach/run-paired.sh`: detachment-only launcher.
- `applicationsSrc/safeDetach/tests/paired_test.py`: live native simulation cases for successful departure, occupied/out-of-grid targets, pair separation, ungrounded scene, duplicate/missing pair assignments, unrequested mover, incomplete release, disconnected source remainder and repeated member turn.
- `applicationsSrc/safeDetach/tests/paired_safety_test.cpp`: nine graph-policy tests.
- `applicationsBin/safeDetach/paired-*.log`: build, scenario and regression output.

The successful standalone case requires six native movements, twelve processed neighbor messages, ordered movers 1/2/1/2/1/2, six verified arrivals and a final separated pair. Negative cases require no movement except the intentionally truncated and repeated-turn scripts, which fail after their first legal move.

Verified on 2026-10-05 after rebuilding: **141 checks passed** (11 paired simulation cases, 9 paired graph cases, 6 sequential cases, 61 existing detachment safety cases and 54 existing communication cases). Those results are in `applicationsBin/safeDetach/paired-regression.log`. The later sideways-route update changes the XML route, not the controller. Its successful live trace is `applicationsBin/safeDetach/paired-side-by-side.log`; the paired tests also check all six destination coordinates. Final staging poses are Catom 1 at (5,8,0), orientation 6, and Catom 2 at (4,8,0), orientation 6. These are headless simulation results; visual presentation was not independently inspected in this change.

## What can be claimed

This implements and tests a standalone partner-supported paired detachment controller and a complete departure example, consistent with the paired stepping convention in Eva's supplied code. The legacy single-Catom examples remain available as separate fixtures.

It does not move a pair as a rigid body. Native motion temporarily disconnects the moving member's communication interfaces; pair adjacency is an endpoint requirement. Multiple grounded components are allowed once the pair leaves, so continuous global connectivity is not claimed. Ground reachability is not physical balance, force or load-bearing simulation. Collision checks cover the native Catom lattice/motion model; this scene has no external building mesh or environmental collision mask.

The current driver consumes explicit primitive targets; it is not an arbitrary pair route planner. It deliberately handles partner-supported departure, while Eva's later ladder climbing may use other support modules. Future integration must pass proposals through the checks, assign one controller ownership of each motion and agree on the staging/ready signal. A separate external-pivot departure protocol and arbitrary routing are outside this demonstrated stage.

For Eva: “My standalone detachment takes a requested pair, alternates supported moves, checks safety and communication, then stops with the pair separated and ready at a staging position. Your ladder controller owns the later route and formation. We still need to connect the handoff.”

Do not describe this as every proposal requirement being complete: rigid-group transport, mechanical stability and continuous global connectivity are not established by this simulation.

## Comparison with the proposal's actual task allocation

The preserved proposal (`references/VisibleSim_FYP_Proposal.docx`, Task Allocation) assigns Zahraa: safe detachment algorithm, connectivity constraints, safe return check and initial structure check. It assigns Eva target shape, collision prevention during movement, target-location checking and safe attachment.

Initial structure checking and a tested paired departure with connected source remainder are implemented for the configured scene. The release pair and primitive route are provided in XML: automatic selection/planning of eligible departure groups is not yet implemented in this paired driver.

The safe return check is only partial for the current paired scope. Each primitive checks an inverse endpoint, but paired mode retains only the latest certificate and rejects `requestReturn()`. Consequently it does not establish that the full paired departure sequence can safely return to the initial configuration. The legacy single-Catom round-trip feature is not evidence of a paired round trip. This proposal item remains to be completed and tested for paired departure before claiming all of Zahraa's allocated work is finished.

The proposal does not explicitly require simultaneous rigid-body pair motion or physical hardware construction. Do not treat those as newly added prerequisites for completing Zahraa's assigned software scope. Connectivity of the remaining source is explicitly required and checked here; any stronger interpretation of continuous whole-swarm connectivity needs to be distinguished from that rule.

The sideways-route revision passed all 11 live paired cases and 9 graph cases; see `applicationsBin/safeDetach/paired-side-by-side-tests.log`.
