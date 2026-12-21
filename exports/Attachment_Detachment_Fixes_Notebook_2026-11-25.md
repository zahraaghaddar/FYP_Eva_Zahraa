# Attachment and detachment fixes notebook

Prepared for Zahraa and Eva · 25 November 2026

**The listed corrections are implemented and validated in Ubuntu/WSL.** This notebook explains the fixes to `VisibleSim-River-Bridge-Ladder (1).zip` in a separate working copy. All 31 adaptive scenarios, three city variants, one complete city return, and four additional safety/exit cases passed: 39 runtime cases in total. The final city round trip executed 4,678 native movements and restored all 40 original poses and physical neighbor sets. Helper, fixture and independent trace-auditor checks also passed.

## 1. What the project does

The city example starts with 40 Catoms. The application observes the scene, forms logical pairs, plans a bridge across the river, moves the pairs across, recovers the bridge modules and builds a ladder to the building. Catoms move through VisibleSim's supported native rotations.

The pair members are coordinated teammates. A native primitive moves one member around a stationary pivot. They do not translate together as one rigid object. The code checks pair relationships at completed steps, and the moving member's communication connectors are temporarily removed during a native rotation.

Zahraa's safety work determines whether departure is permitted, whether the remaining source is protected, and whether the intended result and safe return are verified. Eva's formation logic provides construction goals and routes. Both responsibilities meet at the movement controller.

Catom 1 combines received observations and coordinates the plan. The other Catoms check their local connections, give consent and report completion. The controller allows one native movement transaction at a time.

## 2. Small dictionary

| Word | Beginner explanation |
|---|---|
| Cell `(x,y,z)` | A position in VisibleSim's lattice. It is not a distance in metres. |
| Orientation | The Catom's discrete rotational state. Two Catoms can occupy the same cell at different times with different orientations. |
| Pose | Position **and** orientation together. |
| Pivot | The stationary Catom that supports a native rotation. |
| Graph | Catoms represented as points, with links between neighbors. |
| BFS | Breadth-first search: visit one point, its neighbors, then their neighbors until no new point can be reached. |
| ACK | An acknowledgement message: an endpoint's reply that it received or approved a request. |
| Transaction | A numbered movement request. Its number prevents an old reply from approving a newer movement. |
| Stage | One part of the mission, such as crossing the river or constructing the ladder. |
| Supply | The stage's Catoms that have not yet been deployed from their source group. |
| Mission return | The complete journey back to every Catom's original pose. It is larger than undoing the last construction stage. |
| LIFO | Last in, first out: undo the most recent movement before the earlier ones. |
| Transform matrix | The numbers that describe a module's position and rotation during native animation. |
| Clearance stencil | The lattice cells that a native motion rule requires to be empty. |
| Coordinator | The Catom that combines reports and proposes the next movement. |
| Physical connection | A neighbor interface used for attachment and local movement consent. |
| Wireless route | A communication path between modules, including separated groups. It does not provide physical support. |

## 3. Why changes were needed

| Problem in the supplied version | Required correction | Verification status |
|---|---|---|
| A set of disconnected ground-supported pieces could pass a check described as source connectivity. | Check the remaining source's connectivity explicitly, while permitting the selected pair to depart. | Implemented; runtime results below. |
| Arrival checked the cell but did not check the actual orientation. | Compare the complete actual pose with the expected pose. | Implemented; runtime results below. |
| A stored native event could start after an earlier approval without a final application safety check. | Use guarded dispatch at the instant the event starts. | Implemented; runtime results below. |
| Selecting the ladder stage erased the earlier crossing history. | Preserve the information needed for complete mission return. | Implemented; runtime results below. |
| Ordinary reverse motion did not require the original orientation. | Record and verify source orientations during reversal and final restoration. | Implemented; runtime results below. |
| The packaged test runner referenced missing XML files. | Supply runnable fixtures and use the current trace format. | Fixtures and auditor unit checks passed. |
| The executable returned success even after a blocked or incomplete run. | Report the controller's actual outcome through the exit status. | Implemented; runtime results below. |
| Each robot retained large terrain maps inside every observer report, in addition to its merged knowledge map. | Keep compact per-observer pose/link summaries and merge the terrain into `known`. | Implemented; runtime results below. |
| Bridge allocation associated a bank goal with a fixed end of the source line, which could choose the wrong exposed pair. | Compare the exposed source ends by target distance and validate bridge movement with native route search. | PASS: 19-pivot bridge and exact two-stage return. |

## 4. Fix one: protect the remaining source

### The difference between connected and grounded

**Connected** means that a path of neighbor links joins every member of the required source group. **Grounded** means that a module can reach a module with a valid ground contact.

These conditions are different. Two separate pieces can each sit on the ground. Every module is then grounded, although the two pieces are not connected to each other.

The previous detachment check started its search from every ground-contact Catom. That is useful for ground reachability, but cannot by itself establish that the remaining source is one connected group.

### The intended check

The controller tracks the stage's undeployed **supply**. At a pair's first departure, it identifies that pair's connected supply component, excludes both members of the departing pair, and saves the remaining IDs as `Motion.sourceRemainder`. A BFS must reach all of those identified remaining source members.

The selected pair is deliberately allowed to separate from the source. Requiring the entire swarm to remain connected after a successful release would reject the requested detachment itself. Already deployed target groups are excluded from undeployed supply. A pair becomes deployed after its first committed movement, so later ladder construction is not confused with a fresh departure from the supply line.

The saved source IDs travel with the journal entry and its inverse. Return therefore checks the same protected source group. Ground reachability remains a separate check for every stationary module. The helper counterexamples and recorded source checks in the runtime cases passed.

On later forward steps the controller filters the pair's source cohort against the supply that is still undeployed. This permits another pair to leave safely in between steps. The exact membership used for each individual movement is saved with that movement; reversal reuses that saved membership rather than inventing a new source group.

### Example

```text
Allowed goal:
remaining source:  3 — 4 — 5 — 6       released pair:  1 — 2

Unsafe source split:
source fragment:   3 — 4               source fragment:  5 — 6
```

In the first example the pair leaves and the source stays connected. In the second, source members have split into separate pieces. Ground contacts alone do not make the second case acceptable.

The removal check excludes both partners together. Checking each Catom individually is insufficient: an adjacent pair can jointly split a two-row source even when either member alone could leave safely. The source unit tests include this counterexample. BFS after the complete proposed removal directly checks the required pair-level condition.

## 5. Fix two: verify position and orientation

Suppose Catom 7 should arrive at cell `(5,8,0)` with orientation 6. Reaching `(5,8,0)` with orientation 9 is not the same pose. Connector directions and the next legal native motion can depend on orientation.

The controller preserves the actual source orientation, specifies the expected destination orientation and compares both parts of the pose after motion. `onMotionEnd()` rejects a wrong position or orientation before attachment completion. A `DONE` message carries an actual snapshot, and the coordinator checks it against the pending movement rather than accepting the planned orientation as an observation.

The same rule applies to return: the final check compares every Catom's actual position and orientation with its original pose. It requests fresh sensor reports after reversal and compares the initial neighbor sets with the reported final connector sets. Empty history alone is not sufficient evidence of restoration.

## 6. Fix three: check again when movement starts

The coordinator proposes movements through radio messages. Partner, supporting-pivot and external-connector consent uses real physical neighbor interfaces. Wireless reachability by itself does not count as attachment or pivot support.

The movement sequence is:

```text
Propose → Check → Obtain endpoint approvals → Queue guarded start
                                                    ↓
                                    Revalidate current state
                                                    ↓
                                    Start native rotation
                                                    ↓
                                  Verify pose and connections
```

An approval is valid for a particular transaction and scene. Between approval and the scheduled start, a stop, stale state or connector change could make that approval unsuitable.

`dispatchApproved()` checks that the request is still current, the controller has not stopped, required acknowledgements exist, and the participant poses and support are still valid. A new movement is re-enumerated through the native motion engine. Return instead revalidates its exact trajectory certificate, recorded post-scene and live clearance cells. An invalid or cancelled request never reaches the native start operation. The checked native event is consumed immediately inside that callback, avoiding another application-level unchecked scheduling gap.

This is not a promise to reverse an already executing rotation instantly. A queued motion can be prevented; an already started native motion must be handled through its completion/failure rules.

## 7. Fix four: remember the complete route home

The original city mission begins on the near bank. After the crossing, the ladder is built on the far bank. Undoing the ladder alone only returns to the far-bank staging configuration.

The supplied version cleared the movement history when it selected the next construction. This lost the earlier crossing. Its final comparison still expected the original near-bank configuration, so the retained history was insufficient.

The correction separates the information needed for local backtracking or reuse from the information needed for full mission return. A full return also needs the correct pair and assignment context, because assignment indices can change between stages. An index on its own does not permanently identify the same team.

Each saved movement retains the moving Catom, pivot, source pose, destination pose and protected source IDs. The mission journal is preserved when a new stage starts. `stageBase` records where that stage began in the journal, and `stageInitial` stores its starting configuration. Local reuse can stop at that boundary; full mission return uses boundary zero.

`missionHistory.h` resolves the current pair assignment through the moving Catom's stable ID, so reordering assignment indices does not select an unrelated pair. `exactInverseMotion()` swaps both positions and orientations, and invalid or incomplete pose records cannot authorize return. Stage reuse, full mission return, nonzero-orientation return and duplicate-message return tests passed.

### Returning along the actual trajectory

Testing found that asking the native rule enumerator for a movement back to the source cell can select a different orientation, or fail to list the exact inverse. Merely swapping destination coordinates was therefore insufficient.

`exactRotation.h` preserves the native rotation's two phases and builds their mathematical inverse. Before any forward start, the controller checks that all 41 native animation matrices retrace in reverse order and that the inverse endpoint has the original orientation. It saves the inverse, the original native blocking-cell stencil, and the complete reported post-movement pose scene with that journal entry.

During return, the recorded post-scene must match the current reports. The recorded inverse must reach the exact requested pose; the current terrain clearance, live lattice occupancy of the saved stencil, participant poses, reciprocal pivot connection, source connectivity and ground support are checked again. Fresh partner and support approvals are required. The inverse then executes through the same native rotation events; no Catom is teleported or assigned a new position by the application.

This is certified LIFO replay of a recorded native path. It is not permission to replay a path in a changed scene, and it is not an arbitrary new motion planner. Final success also requires fresh reports reproducing every original pose and physical neighbor set.

After the mission's purpose is confirmed, `D` requests full mission return. The controller restarts route advertisements and allows the wireless routing tree to refresh before issuing reverse movements. It refuses disassembly while external use has not been cleared. In the city profile the configured point-route probe confirms modeled access; it is not a physical person using the ladder.

The return check must establish all of the following:

- Every Catom is present.
- Every Catom has its original cell.
- Every Catom has its original orientation.
- Required pair relationships and source safety rules hold.
- Return history is consumed consistently, without skipping an unreturned stage.
- Fresh final reports reproduce the original physical neighbor sets.

## 8. Fix five: make tests runnable and outcomes meaningful

The archive supplied only the three city XML scenarios, but its adaptive test runner also opened `adaptive_climb.xml`, `adaptive_ground.xml`, `adaptive_bridge.xml` and `adaptive_mission.xml`. Their absence caused an immediate `FileNotFoundError` before those tests could validate the application.

The corrected package includes reconstructed adaptive fixtures, a dependency on the required native planner executable and an auditor for the current trace format. The four adaptive fixtures were newly reconstructed for the expected scenarios; they are not recovered copies of the missing originals. A test must inspect actual movement and completion records, not simply search for an optimistic label.

Exit status is the small integer a program returns to its launcher. `catoms3DLadderPairs.cpp` now returns `AutonomousAssembly::exitStatus()`:

| Code | Meaning |
|---|---|
| 0 | A verified acceptable endpoint: finished mission, exact restoration, or a verified structure intentionally waiting for external use confirmation. |
| 2 | The controller blocked the run. A safe rejection is still a non-successful mission outcome. |
| 3 | Execution ended before an accepted endpoint was reached. |

Code zero alone does not prove complete mission return. That claim requires `MISSION_RESTORED` and the independent actual-pose checks. Failure is latched: after a controller reports a block, a later successful callback cannot overwrite the failure status.

### Memory use during observation

The city profile sends large terrain observations. Previously each robot stored each observer's complete terrain dictionary inside `reports`, as well as a merged map of that terrain in `known`. Repeating these large dictionaries across many robots unnecessarily multiplied memory use.

The corrected report handler merges measured terrain into `known`, then retains only the observer's ID, time, pose, color and neighbor links in its per-observer summary. The controller keeps the information needed for decisions without retaining a second set of all individual terrain maps. This addresses duplicate storage; it is not a claim that memory consumption has a proven universal bound.

### Bridge assignment discovered during testing

The first reconstructed bridge run stalled. Investigation showed that a bank target had been forced onto a particular source-line endpoint, although the nearer exposed pair could be at the opposite end. The corrected assignment compares available exposed endpoint pairs by distance to their targets. Generic bridge construction can also use native route search, with each resulting primitive still checked by the live controller. The small bridge then completed 19 native movements. The two-stage mission completed 84 movements, including 42 inverse movements, and restored the initial poses and connections.

The existing route planner searches possible two-member poses, including orientations. Its weighted best-first priority combines movement depth with three times a Manhattan-distance estimate. It uses a 16,000-state stopping threshold. This is bounded heuristic planning, not a claim to find the shortest possible route. A returned route is still only a proposal until the live safety controller authorizes each primitive.

### Duplicate messages and physical-interface queues

A duplicate-message stress test exposed a simulator-specific communication race. Approvals could arrive while additional packets were still queued on a physical interface. Native movement disconnects that interface; the leftover queue could then prevent a later completion exchange from being delivered.

The controller now treats a repeated consent request as the same operation, rather than creating another approval. It also waits for the moving Catom's physical interface queues and their connected peer queues to drain before starting. The watchdog still bounds that wait. This protects the communication path without bypassing missing approvals or declaring an unconfirmed movement complete.

### Evidence table

| Test category | What it should establish | Actual result |
|---|---|---|
| Build | Updated application compiles against the supplied simulator core. | PASS: final application and native planner built. |
| Source connectivity | End departure allowed; middle or joint-pair departure that splits the source rejected. | PASS: source helper tests, joint-cut counterexample and independent source checks in runtime traces. |
| Pose verification | Correct arrival accepted; wrong orientation rejected. | PASS: actual arrivals audited; injected wrong orientation stopped before acceptance. |
| Guarded dispatch | Stale or cancelled queued movement cannot start. | PASS: both injected faults produced zero native movements and exit 2 after approvals. |
| History and return | Stage changes preserve return context; original poses and links restored. | PASS: two-stage, duplicate-message, nonzero-initial-orientation and full city returns. |
| Ladder geometry | Generated rails/rungs and connection requirements are checked. | Packaged geometry tests PASS. |
| Native climb | A real adaptive-climb execution reaches its verified endpoint. | PASS: 23 pivots, 23 checked arrival poses, `WAIT_PURPOSE`, exit 0. This was not a return test. |
| Reconstructed bridge | An exposed source endpoint can be assigned and routed to its bank goal. | PASS: 19 native movements; verified bridge. |
| Communication faults | Missing/stale/duplicate approvals cannot authorize an incorrect movement. | PASS: expected blocks, ignored stale traffic, duplicate full return and release rollback. |
| Baseline city | Forward mission and its milestones are independently checked. | PASS: 2,339 movements, all 40 across, bridge recovered, ladder and roof route verified. |
| Shifted river | Changed terrain is handled safely. | PASS: 2,344 movements; complete mission. |
| Blocked landing | An obstructed landing triggers an observed alternative. | PASS: row 21 rejected, row 20 used; 2,386 movements; complete mission. |
| Delayed city return | Return still works after the radio route has aged out. | PASS: return requested after 3 seconds; 2,339 forward + 2,339 inverse movements; 40 original poses and connector sets restored. |
| Unfinished execution | Ending before validation cannot report success. | PASS: bounded startup run returned exit 3 with zero movements. |

These are actual headless simulation results, not screenshots or a force calculation. `doc/collect_validation.py` independently checked that the scenario evidence matches the final controller and binary fingerprints, and that VisibleSim's native motion counters match the reconstructed traces.

### Confirmed test-tool checks

All seven packaged scenario XML files parse, contain unique occupied cells and match their declared module inventories. Eleven synthetic trace-auditor unit tests passed. They exercise rejection of missing approvals, missing actual arrival records, wrong arrival or inverse orientations, erased history, source-subset connectivity and inverse preservation, and confusion between stage and mission restoration. Source, history and ladder-geometry C++ helper suites passed. The isolated wireless probe also passed: wireless communication retained the 12 physical faces without creating a mechanical neighbor.

These helper checks are separate from the 39 runtime cases. The latter consist of 31 adaptive scenarios, three city variants, one delayed full-city return, and four dedicated safety/exit cases. A negative scenario passes when it safely refuses the unsafe operation; that does not mean its mission completed.

### Four focused safety and status cases

| Case | Native movements | Accepted completions | Exit | Result |
|---|---:|---:|---:|---|
| Stale participant after approvals | 0 | 0 | 2 | Stopped before native start. |
| Stop after approvals, before dispatch | 0 | 0 | 2 | Queued callback did not move a Catom. |
| Injected incorrect arrival orientation | 1 | 0 | 2 | Detected the wrong result and stopped further work. |
| Execution cut off during startup | 0 | 0 | 3 | Reported unfinished execution. |

The arrival-fault case intentionally allows one native movement to finish before injecting the incorrect orientation. It tests detection and refusal to continue, not prevention of that already executed movement.

### Actual nonzero-orientation example

The nonzero-orientation case starts every module at orientation 6. Its first movement includes this actual trace record, with only the leading simulation timestamp omitted:

```text
PIVOT_START tx=1 moving=8 pivot=7 source=(9,5,0) dest=(8,6,0) sourceOrientation=6 destinationOrientation=0
```

After 23 forward and 23 inverse movements, the fresh return check reports:

```text
MISSION_RESTORED exact=1 positions=1 orientations=1 connectors=1 freshReports=8
```

The city round trip reports the same conditions with `freshReports=40`. This is evidence of restoring the original orientations, rather than merely putting modules back in their original cells.

### Where to find the evidence

`test-results/verification-summary.json` combines the final checks. Individual input scenes, complete traces, runtime statistics and evaluations are under `test-results/adaptive`, `test-results/city` and `test-results/city-return`. `unit-tests.log` and `source-joint-test.log` record helper checks. The code ZIP contains source, configurations and tests; this standalone notebook is provided separately. The saved evidence remains in the fixed working copy and can be regenerated with the test commands.

## 9. File map

Paths below are relative to this fixed project root, `integration/river-bridge-ladder-fixed-2026-11-25` in Zahraa's checkout.

| File | Responsibility |
|---|---|
| `applicationsSrc/catoms3DLadderPairs/AutonomousAssembly.cpp` | Safety, messages, dispatch, stages, arrival and return. |
| `applicationsSrc/catoms3DLadderPairs/AutonomousAssembly.h` | Controller state and saved movement information. |
| `applicationsSrc/catoms3DLadderPairs/sourceSafety.h` | Explicit source-membership and connected-remainder helpers. |
| `applicationsSrc/catoms3DLadderPairs/missionHistory.h` | Exact inverse poses, stable pair lookup and stage boundaries. |
| `applicationsSrc/catoms3DLadderPairs/exactRotation.h` | Inverse native trajectory, matrix-retrace validation and exact pose return. |
| `applicationsSrc/catoms3DLadderPairs/catoms3DLadderPairs.cpp` | Program entry point and final exit status. |
| `applicationsSrc/catoms3DLadderPairs/nativePairPlanner.cpp` | Bounded native-route search in a separate planning world. |
| `applicationsSrc/catoms3DLadderPairs/test_adaptive.py` | Runtime scenarios and independent trace checks. |
| `applicationsSrc/catoms3DLadderPairs/audit_motion_trace.py` | Trace-audit entry point. |
| `applicationsSrc/catoms3DLadderPairs/test_trace_auditor.py` | Synthetic auditor regression tests, separate from simulation tests. |
| `applicationsSrc/catoms3DLadderPairs/test_safety_faults.py` | Three live fault injections and an unfinished-run exit-status check. |
| `applicationsSrc/catoms3DLadderPairs/testMissionHistory.cpp` | History and exact-inverse unit tests. |
| `applicationsSrc/catoms3DLadderPairs/testSourceSafety.cpp` | Connected source and permitted departure unit scenarios. |
| `applicationsSrc/catoms3DLadderPairs/Makefile` | Build and test dependencies. |
| `applicationsBin/catoms3DLadderPairs/*.xml` | Scenario inputs. |
| `doc/Fixes_Notebook.html` | Readable browser version of this notebook. |
| `doc/collect_validation.py` | Checks current source/binary fingerprints and SDK statistics against saved runtime results. |

## 10. How to demonstrate the work

Build the fixed copy from Ubuntu / WSL. If the code ZIP is extracted elsewhere, use that extracted folder as the project root:

```sh
cd /mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master/integration/river-bridge-ladder-fixed-2026-11-25
bash run-city.sh --build-only
```

Run the city visualisation:

```sh
bash run-city.sh
```

The launcher prints the folder containing that execution's logs. Do not confuse those new results with saved logs from an older binary.

Use the fixed copy's own `simulatorCore`: the supplied project contains its wireless API implementation. Copying only the application onto an older simulator core can produce an incompatible build.

### Quick safety demonstration

The full city mission contains thousands of primitive rotations. For explaining individual checks, the reconstructed eight-Catom fixture is much shorter:

```sh
cd applicationsBin/catoms3DLadderPairs
CATOMS_NATIVE_PLANNER="$PWD/nativePairPlanner" ./catoms3DLadderPairs -a 12345 -c adaptive_climb.xml -r
cd ../..
```

This is a small safety test frame, not the final city ladder. At its verified waiting state, `U` confirms that use is finished. When the mission is done, `D` requests exact return. `i` opens the communication console. Space pauses/resumes realtime mode. The native viewer supports `r` for realtime and `R` for fastest execution. Use realtime for explaining a short movement; use the complete city evidence and full mission for integration results.

Available test commands from the fixed project root:

```sh
make -C applicationsSrc/catoms3DLadderPairs test-fixtures test-auditor test-history test-source
make -C applicationsSrc/catoms3DLadderPairs test-safety-faults
make -C applicationsSrc/catoms3DLadderPairs test
make -C applicationsSrc/catoms3DLadderPairs test-city
make -C applicationsSrc/catoms3DLadderPairs test-city-return
```

These commands describe how to reproduce checks. The result table, not the presence of a command, establishes what actually ran.

### Useful trace records

| Record | What to inspect |
|---|---|
| `SOURCE_REMAINDER` | The IDs of protected source members for that transaction and the connectivity result. |
| `PIVOT_START` | An actual guarded native start with source and destination orientation. |
| `ARRIVAL_POSE` | Actual position and orientation checked after native motion. |
| `STAGE_BEGIN` | The journal boundary before a new construction stage. |
| `INVERSE_CERTIFIED` | A forward native trajectory has an inverse that retraces the animation matrices. |
| `REPLAY_AUTHORIZED` | The saved post-scene, native clearance stencil and replay endpoint were revalidated. |
| `DUPLICATE_CONSENT_IGNORED` | A repeated request did not generate another consent operation. |
| `RESTORATION scope=STAGE` | Return to the stage's starting configuration only. |
| `MISSION_RESTORED` | Full return checked against original mission positions, orientations and fresh connector reports. |
| `MISSION_RETURN_BEGIN` | Operator/test request to consume the full remaining journal after confirmed clearance. |
| `BLOCKED` | Explicit reason for refusing or stopping the operation. |

For the doctor, present a successful movement and a rejected movement. Explain what the controller checked, which message allowed the next step, and what evidence confirms completion. Show the verified complete-return result, including orientations and final physical connections. The short fixture makes individual checks easier to follow; the city traces establish the complete integration result.

Suggested explanation:

> We represent Catoms and their links as a graph. Before releasing a selected pair, we protect the connectivity of the required source group and check supported native movement. Endpoint messages authorize the movement. A final check occurs when motion actually starts. Afterward we compare the actual pose and connections with the expected result. The return mechanism records stage context so returning means restoring the original mission configuration, not just undoing the last ladder stage.

## 11. What these checks do not establish

Graph grounding is not a calculation of force, stress, mechanical balance or human load capacity. The collision model remains the simulator's native Catom rules and the application's modeled terrain clearance. Pair checks at stable endpoints do not make native animation a rigid-body pair translation.

These are boundaries of the modeled software. They should not be described as additional hardware requirements in a simulation-only proposal.

The city mission remains scoped to 40 modules and a two-cell-wide river. The tests exercise the supplied static environment scenarios and controller-owned motions; arbitrary dynamic edits or additional resource sizes need their own planning and validation work.
