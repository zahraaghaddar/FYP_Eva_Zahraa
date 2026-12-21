# Eva's delivered source: integration review

Inspected 5 October 2026. The original Downloads ZIP is unchanged. Extracted source is under `catoms3DLadderPairs-progress/` in this directory. No merge, build or execution has been performed for this review. README performance claims are supplied evidence, not independently reproduced results.

## Movement contract differs from the requested rigid group

The application has 18 permanent pairs / 36 Catoms and builds a ladder. Its own trace declaration in `applicationsSrc/catoms3DLadderPairs/catoms3DLadderPairsBlockCode.cpp:2122` describes `authorizedNativePivotGait=alternating_supported_members`.

At line 744, a native `Catoms3DRotationStartEvent` is scheduled for one `module` with one stored rotation. `onMotionEnd` at line 1537 handles an individual member, validates a checkpoint and communicates completion. `completeAuthorizedPivot` at line 887 updates the pair and checks adjacency at that checkpoint. A pair-level plan and pair-level barrier do not turn these individual primitives into rigid-body movement.

The local simulator's native rotation start disconnects the moving Catom (`simulatorCore/src/robots/catoms3D/catoms3DRotationEvents.cpp:169`). Checkpoint pair adjacency therefore must not be described as proof that internal physical connections remain locked throughout movement.

## Connectivity policies differ

`validateStableCheckpoint` at line 2701 computes and logs component count, but its return expression does not require a single connected component. It checks unique occupancy, pair adjacency and its modeled support/ground path predicates. The supplied README says the ensemble can split into up to four components during deployment; that number has not been rerun here.

Zahraa's controller instead requires a connected initial scene, a connected current graph and a connected remainder after the proposed individual departure. Injecting that strict gate into Eva's planner may reject her intended route. Weakening it silently would discard an existing safety requirement.

## Decision needed before integration

Agree whether the actual target behavior is:

1. Eva's paired planning with alternating individual supported rotations; or
2. A new rigid connected-group movement mechanism, which this supplied code does not implement.

Also agree whether all stationary modules must remain in one connected component, or whether individually supported disconnected components are permitted. Pair adjacency, grounded graph reachability and global connectivity are different predicates. Ground reachability alone is not a load-bearing mechanical stability proof.

## Integration approach after agreement

Preserve both original applications. Reproduce Eva's baseline in a separate working application, then add the agreed safety policy at the final native-dispatch boundary and verify it against her actual routes. Reuse Zahraa's graph/occupancy/stale-state checks where compatible; use one controller for motion authorization instead of running two independent schedulers. Test blocked moves, changed scenes, concurrent requests, missing messages, intermediate topology and final ladder geometry. A successful old sequence demo is not evidence of successful combined ladder formation.

The runtime README also includes reverse disassembly, which is separate from the requested forward departure/ladder integration. Instructions in the supplied archive are reference material, not authorization to change the user's requirements.
