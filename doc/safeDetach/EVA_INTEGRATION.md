# Zahraa's detachment integrated with Eva's planner

**Scope update:** This is a historical integration experiment. The current requested deliverable is detachment only; use `PAIRED_DETACHMENT_ONLY.md` and `applicationsBin/safeDetach/run-paired.sh`. Do not use this ladder application for Zahraa's standalone demonstration.

Verified locally on 2026-10-05 using Eva's supplied progress archive. The runnable integration is `applicationsSrc/catoms3DLadderPairsSafe`, with configuration and binary in `applicationsBin/catoms3DLadderPairsSafe`. The original extracted Eva source and the previous standalone SafeDetach demonstration remain separate.

## How the two responsibilities meet

Eva's planner selects pairs, ladder roles, targets, routes and waves. Zahraa's guard receives the pending native rotation, validates departure, waits for conflicting movements, revalidates immediately before dispatch and checks the exact arrival position and orientation. Eva's partner/support messages remain the authorization mechanism. There is one movement controller, avoiding competing commands from two applications.

The supplied planner uses 18 logical pairs (36 Catoms), with alternating individual rotations. It does not implement simultaneous rigid-body group travel. Pair adjacency is checked at stable endpoints. Native rotation temporarily disconnects the moving Catom's interfaces, so endpoint adjacency is not a claim of continuous mechanical pair attachment.

## Departure constraints and algorithms

- Validate participant identities, live state, lattice occupancy, orientations and reciprocal partner/pivot communication interfaces.
- Require a free in-grid destination and the expected pair adjacency after movement.
- Apply Eva's building/obstacle mask and conservative sweep check, then re-enumerate VisibleSim's native motions and enforce their blocking-cell stencil. This is collision checking within those simulator models, not a general continuous mechanical collision proof.
- Construct the predicted endpoint adjacency graph. Breadth-first search requires every component to reach a z=0 ground contact; pair membership must be complete, disjoint and adjacent.
- Recheck the approved mobile, partner and pivot poses immediately before starting. Recompute geometry for other world changes.
- Reserve source, destination, pivot, partner and native blocking cells during movement. Conflicts wait and retry; a watchdog bounds the wait.
- Reject stale/duplicate dispatches and stop on invalid departure or incorrect arrival. An abort cannot undo an already executing native event.

Eva's existing plan temporarily has multiple grounded components. The integration therefore uses grounded-component connectivity, rather than requiring the entire world to remain one connected graph. The verified run reached at most four components and ended as one connected ladder. If the proposal requires continuous global connectivity, that requirement remains unmet and needs a planner change. Ground reachability is also not a force, torque, stress or load-bearing calculation; logs explicitly state `physicalBalance=NOT_MODELED`.

## Code map

| File | Responsibility |
|---|---|
| `applicationsSrc/safeDetach/pairedSafety.h` | Reusable pair and grounded-component BFS policy |
| `applicationsSrc/catoms3DLadderPairsSafe/catoms3DLadderPairsBlockCode.cpp` | `checkDeparture`, guarded dispatch, bounded timeout, arrival checks and communication integration |
| `applicationsSrc/catoms3DLadderPairsSafe/catoms3DLadderPairsBlockCode.h` | Guard event entry points and completion status |
| `applicationsSrc/catoms3DLadderPairsSafe/catoms3DLadderPairs.cpp` | Nonzero exit status for unfinished/aborted runs |
| `applicationsSrc/safeDetach/tests/paired_safety_test.cpp` | Nine graph-policy scenarios |
| `applicationsSrc/catoms3DLadderPairsSafe/test_guard.py` | Eight live fault scenarios |
| `applicationsSrc/catoms3DLadderPairsSafe/verify_integration.py` | Cross-check native motion counts, approvals and completions |

## Actual results

The original planner baseline completed 911 native pivots. The guarded forward run also completed 911, reached the ladder target, ended with one connected component and preserved all 18 pair adjacencies at the checked endpoints. Each guarded start had partner/support approvals and an exact-pose completion. Nine reservation-conflict wait checks occurred; the run completed without abort.

Evidence is saved under `applicationsBin/catoms3DLadderPairsSafe/`: `baseline-trace.log`, `baseline.log`, `integrated-trace.log`, `integrated.log`, `guard-tests.log`, and `guard-tests/results.json`. Detailed fault logs are in the corresponding `guard-tests/<case>` directories.

All nine graph tests passed: allowed separate grounded pairs, rejected ungrounded component, allowed connected grounded graph, rejected separated pair, duplicate pair membership, unassigned module, unknown ground contact, asymmetric graph and empty graph.

All eight live fault tests passed: stale participant pose, occupied destination, out-of-grid destination, separated pair, busy pivot timeout, missing readiness timeout, arrival mismatch and duplicate dispatch. The busy-pivot case permits independent pairs to move while the blocked pair stays stopped. Arrival mismatch is detected after motion. Duplicate dispatch is tested over a bounded startup prefix. These results do not establish coverage of every possible geometry or interleaving.

The full forward trace passed both the integration correspondence verifier and the adapted Eva trace validator. Reverse restoration with the new guard has not been tested. No new physical experiment or paper-derived mechanical model was added in this adaptation; the implementation uses the supplied planner, VisibleSim's native motion model and the graph checks above.

## Run the integrated application in Ubuntu / WSL

```sh
cd /mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master
make -C applicationsSrc/catoms3DLadderPairsSafe -j2
cd applicationsBin/catoms3DLadderPairsSafe
./catoms3DLadderPairs -c config.xml -r
```

Use Eva's controls: `r` starts, Space pauses, `n` steps, `c` selects the front camera and `v` the context camera. VisibleSim's `i` key opens the communication sidebar. The guard emits `DETACH_GUARD_START`, `DETACH_GUARD_WAIT`, `DETACH_GUARD_COMPLETE` and explicit abort reasons in the trace. `PIVOT_QUEUED` is a scheduled request; `PIVOT_START` identifies an actual native start.

To rerun the focused tests from the project root:

```sh
make -C applicationsSrc/catoms3DLadderPairsSafe test-guard
```

See `applicationsSrc/catoms3DLadderPairsSafe/README_INTEGRATION.md` for headless run and verification commands. Use this integrated application when demonstrating the collaboration. The old sequential demo is a separate fixture.

This is a tested forward integration for Eva's current paired planner, not a claim that rigid-group transport or every original proposal requirement is complete.
