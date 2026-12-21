# Runtime validation

Generated from actual runs and independent primitive-trace assertions.

| Case | Selected strategies | Native pivots | Reverse pivots | Exact restorations | Outcome |
|---|---|---:|---:|---:|---|
| climb | CLIMB_FRAME | 23 | 0 | 0 | WAIT_PURPOSE |
| reject_short_full_ladder |  | 0 | 0 | 0 | BLOCKED |
| ground | NO_CONSTRUCTION | 0 | 0 | 0 | WAIT_PURPOSE |
| bridge | BRIDGE | 19 | 0 | 0 | WAIT_PURPOSE |
| same_goal_without_gap | NO_CONSTRUCTION | 0 | 0 | 0 | WAIT_PURPOSE |
| hidden_terrain | BRIDGE | 19 | 0 | 0 | WAIT_PURPOSE |
| default_observation_ranges |  | 0 | 0 | 0 | BLOCKED |
| id_permutation | CLIMB_FRAME | 23 | 0 | 0 | WAIT_PURPOSE |
| nonzero_orientation_return | CLIMB_FRAME | 46 | 23 | 1 | RESTORED |
| mission | CLIMB_FRAME, BRIDGE | 84 | 42 | 2 | RESTORED |
| mission_retains_final | CLIMB_FRAME, BRIDGE | 65 | 23 | 1 | COMPLETED |
| mission_changed_order | NO_CONSTRUCTION, CLIMB_FRAME | 46 | 23 | 1 | RESTORED |
| detour_no_construction | NO_CONSTRUCTION | 0 | 0 | 0 | WAIT_PURPOSE |
| insufficient |  | 0 | 0 | 0 | BLOCKED |
| measured_height_budget |  | 0 | 0 | 0 | BLOCKED |
| wireless_range |  | 0 | 0 | 0 | BLOCKED |
| unknown_space |  | 0 | 0 | 0 | BLOCKED |
| missing_approval | CLIMB_FRAME | 0 | 0 | 0 | BLOCKED |
| duplicate_requests | CLIMB_FRAME | 23 | 0 | 0 | WAIT_PURPOSE |
| duplicate_mission | CLIMB_FRAME, BRIDGE | 84 | 42 | 2 | RESTORED |
| stale_requests | CLIMB_FRAME | 23 | 0 | 0 | WAIT_PURPOSE |
| stale_offers | CLIMB_FRAME | 23 | 0 | 0 | WAIT_PURPOSE |
| detach_while_in_use | CLIMB_FRAME | 23 | 0 | 0 | WAIT_PURPOSE |
| release_rollback | CLIMB_FRAME | 1 | 0 | 0 | BLOCKED |
| blocked_motion | CLIMB_FRAME | 0 | 0 | 0 | BLOCKED |
| wireless_non_neighbour |  | 0 | 0 | 0 | BLOCKED |
| wireless_boundary |  | 0 | 0 | 0 | BLOCKED |
| default_radio_outside |  | 0 | 0 | 0 | BLOCKED |
| wireless_outside |  | 0 | 0 | 0 | BLOCKED |
| wireless_sphere_outside |  | 0 | 0 | 0 | BLOCKED |
| wireless_sphere_inside |  | 0 | 0 | 0 | BLOCKED |

Checked independently: position/orientation reconstruction and actual arrival records, unique occupied cells, intact pair geometry,
stationary grounding with the moving module removed, grounded paths after pivots,
two separate physical approvals, both endpoint confirmations, native rotation records,
target cell sets, exact inverse poses and exact per-ID initial restoration when return is requested.

Limits: this trace evaluator is not a mechanical force solver or an independent native swept-volume simulator.
