# Zahraa + Eva: paired departure integration

This separate application combines Eva's supplied ladder planner with Zahraa's departure guard. The original `safeDetach` application and Eva's extracted source/ZIP remain available unchanged by this integration (a new reusable paired-topology header was added to safeDetach).

## Interpretation based on Eva's supplied implementation

Pairs are logical permanent teams. Their members execute alternating supported native rotations, not simultaneous rigid-body motion. Pair adjacency is required at completed steps. Multiple components may exist during construction, but every predicted stable component must contain a z=0 contact. This is graph-based support, not force, gravity, stress or load-capacity simulation. It replaces the old single-component policy only in this new integration application.

## Responsibilities

Eva chooses roles, routes, pairs, targets, construction waves and the final ladder. Her real partner/support message exchange authorizes each primitive. Zahraa's layer checks that exact primitive immediately before the native event begins, and validates its completed position/orientation. One controller owns the motion; the standalone SafeDetach controller is not run beside Eva's controller.

Before approval, the guard checks participants, occupancy, orientation, reciprocal pivot/partner interfaces, bounds, free target, pair adjacency, Eva's environment mask, and every predicted component's ground reachability. It matches the stored rotation against the current native motion enumeration, including its pivot, final orientation and rotation description, and enforces the native blocking-cell stencil.

At actual dispatch it rechecks participant positions/orientations and all these predicates. Source/target/pivot/partner/blocking cells are reserved for active motions. A conflicting or busy request waits and is checked again; an invalid request stops the controller. A bounded watchdog prevents a missing reply or unresolved conflict from waiting forever. A stopped controller cannot start a queued guarded motion. It cannot undo an already started native motion.

Other independent pairs may move during a wait; changes to unrelated modules are handled by fresh geometry checks rather than a whole-world snapshot equality that would forbid Eva's concurrency. Pair partner and pivot changes invalidate the saved approval.

## Files

- `../safeDetach/pairedSafety.h`: reusable BFS policy for pair membership, adjacency and grounded components.
- `catoms3DLadderPairsBlockCode.cpp`: `checkDeparture`, `consumeGuardedPivot`, `consumeGuardTimeout`, and exact-pose checks in `onMotionEnd`.
- `test_guard.py`: live fault cases for stale state, occupied/out-of-grid targets, separated pairs, busy pivot, missing readiness, arrival mismatch and duplicate dispatch.
- `../safeDetach/tests/paired_safety_test.cpp`: nine graph-policy unit scenarios.
- `verify_integration.py`: native-statistics, approval and completion correspondence checks.

The supplied README describes Eva's original version and its own host's results. This file describes the adaptation. New runtime traces distinguish `PIVOT_QUEUED` from actual `PIVOT_START`. `DETACH_GUARD_START`, `DETACH_GUARD_COMPLETE`, `DETACH_GUARD_WAIT` and `ABORT ... DETACH_GUARD...` identify Zahraa's decisions. Physical balance is now explicitly logged as NOT_MODELED instead of an unsupported PASS.

## Build and run in Ubuntu/WSL

```sh
cd /mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master
make -C applicationsSrc/catoms3DLadderPairsSafe -j2
cd applicationsBin/catoms3DLadderPairsSafe
./catoms3DLadderPairs -c config.xml -r
```

Eva's original controls remain: r starts, Space pauses, n steps, c selects the front camera and v the context camera. VisibleSim's i key opens its native communication sidebar. The HUD identifies Zahraa's active guard. The planner uses 36 Catoms / 18 pairs. Supplied motion timing is fast (`motionDelay multiplier=0.05`); visual speed is a configuration choice and not a different algorithm.

Reproducible headless forward run:

```sh
./catoms3DLadderPairs -t -R -c config.xml -s 10000000000 > integrated.log 2>&1
cp ladder_pairs_trace.log integrated-trace.log
python3 ../../applicationsSrc/catoms3DLadderPairsSafe/verify_integration.py integrated-trace.log integrated.log
bash ../../applicationsSrc/catoms3DLadderPairsSafe/validate_trace.sh integrated-trace.log config.xml
```

The shell validator checks reverse restoration only with `--require-reverse`. The integration was verified in forward mode; reverse restoration has not been verified with the new guard.

From the project root, run `make -C applicationsSrc/catoms3DLadderPairsSafe test-guard`. Fault logs are isolated in `applicationsBin/catoms3DLadderPairsSafe/guard-tests`. The busy-pivot test permits an independent pair to move but requires the blocked pair never to start. The arrival-mismatch test intentionally fails after native motion; it is not a zero-motion test. The duplicate-dispatch test checks a bounded startup prefix, not a whole ladder run.

Zahraa's previous one-by-one demonstrations are separate test fixtures and are not the integration entry point. Do not run two controllers on the same world or bypass the guarded start event when extending Eva's planner.
