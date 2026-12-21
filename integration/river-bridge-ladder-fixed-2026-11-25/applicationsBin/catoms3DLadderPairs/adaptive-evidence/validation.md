# Runtime validation

Generated from actual runs and independent primitive-trace assertions.

| Case | Selected strategies | Native pivots | Reverse pivots | Exact restorations | Outcome |
|---|---|---:|---:|---:|---|
| adaptive_mission | CLIMB_FRAME, BRIDGE | 84 | 42 | 2 | RESTORED |

Checked independently: position/orientation reconstruction and actual arrival records, unique occupied cells, intact pair geometry,
stationary grounding with the moving module removed, grounded paths after pivots,
two separate physical approvals, both endpoint confirmations, native rotation records,
target cell sets, exact inverse poses and exact per-ID initial restoration when return is requested.

Limits: this trace evaluator is not a mechanical force solver or an independent native swept-volume simulator.
