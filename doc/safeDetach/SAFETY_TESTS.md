# Detachment safety tests

Automated result: **61/61 cases passed**.

Run `make -C applicationsSrc/safeDetach test-detachment` from the project root in WSL.

These tests execute detachment only. No ladder formation, application attachment messages,
or return sequence runs. Each positive XML case completes one movement to its specified
destination. Each negative XML case must execute zero movements.

## Open a clear example

From `applicationsBin/safeDetach`, run:

```sh
./safeDetach -c safety-cases/01_safe_endpoint.xml
# Or reject a middle Catom because it would split the structure:
./safeDetach -c safety-cases/04_middle_cut_vertex.xml
# Or reject an empty destination with a blocked route:
./safeDetach -c safety-cases/09_blocked_route.xml
```

Press lowercase `r` to start. Red is the requested mover and the green outline is
the requested destination. Rejected examples remain stationary. Other XML files
are in the same folder. Fault injection cases run only in the separate test executable.

## Results

| Case | Constraint | Expected | Result |
| --- | --- | --- | --- |
| 01_safe_endpoint | Valid endpoint departure to the specified target | PASS DETACHMENT_COMPLETE | PASS |
| 02_safe_other_endpoint | Departure from the opposite end of the structure | PASS DETACHMENT_COMPLETE | PASS |
| 03_two_modules | Smallest supported configuration retains a pivot | PASS DETACHMENT_COMPLETE | PASS |
| 04_middle_cut_vertex | Leaving would split the stationary remainder | DISCONNECTS_REMAINDER | PASS |
| 05_occupied_destination | Destination occupied by another Catom | TARGET_OCCUPIED | PASS |
| 06_same_cell | No-op target is already occupied by the mover | TARGET_OCCUPIED | PASS |
| 07_bounds_x_negative | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_x_upper | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_y_negative | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_y_upper | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_z_negative | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_z_upper | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 08_unreachable_empty_cell | Empty target has no supported one-rotation route | NO_LEGAL_REVERSIBLE_ROTATION | PASS |
| 09_blocked_route | Connected structure and empty target, but motion clearance blocked | NO_LEGAL_REVERSIBLE_ROTATION | PASS |
| 10_fixed_module | Protected module cannot depart | FIXED_MODULE | PASS |
| 11_unknown_module | Requested module does not exist | UNKNOWN_MODULE | PASS |
| 12_disconnected_initial | Initial structure is disconnected | INITIAL_DISCONNECTED | PASS |
| 13_no_support | Single module has no pivot | INITIAL_REQUIRES_AT_LEAST_TWO_MODULES | PASS |
| 14_group_unsupported | Coordinated group detachment is not implemented | Group detachment is unsupported | PASS |
| 15_invalid_coordinates | Malformed move must not execute | Each move requires | PASS |
| 16_multiple_requests | Single-departure demo must reject a multi-move script | Detachment example accepts exactly one explicit move | PASS |
| 17_orientation_00 | Valid departure with starting orientation 0 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_01 | Valid departure with starting orientation 1 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_02 | Valid departure with starting orientation 2 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_03 | Valid departure with starting orientation 3 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_04 | Valid departure with starting orientation 4 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_05 | Valid departure with starting orientation 5 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_06 | Valid departure with starting orientation 6 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_07 | Valid departure with starting orientation 7 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_08 | Valid departure with starting orientation 8 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_09 | Valid departure with starting orientation 9 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_10 | Valid departure with starting orientation 10 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_11 | Valid departure with starting orientation 11 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_12 | Valid departure with starting orientation 12 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_13 | Valid departure with starting orientation 13 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_14 | Valid departure with starting orientation 14 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_15 | Valid departure with starting orientation 15 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_16 | Valid departure with starting orientation 16 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_17 | Valid departure with starting orientation 17 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_18 | Valid departure with starting orientation 18 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_19 | Valid departure with starting orientation 19 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_20 | Valid departure with starting orientation 20 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_21 | Valid departure with starting orientation 21 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_22 | Valid departure with starting orientation 22 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_23 | Valid departure with starting orientation 23 | PASS DETACHMENT_COMPLETE | PASS |
| pivot_moving | Pivot already rotating | Fault rejected or ignored; invariants checked | PASS |
| pivot_actuating | Pivot already actuating | Fault rejected or ignored; invariants checked | PASS |
| module_stopped | Moving module unavailable | Fault rejected or ignored; invariants checked | PASS |
| invalid_orientation | Corrupted live orientation | Fault rejected or ignored; invariants checked | PASS |
| occupancy_mismatch | Module pose disagrees with lattice occupancy | Fault rejected or ignored; invariants checked | PASS |
| asymmetric_interface | Nonreciprocal connection | Fault rejected or ignored; invariants checked | PASS |
| disconnected_interfaces | Communication graph disconnected | Fault rejected or ignored; invariants checked | PASS |
| false_neighbor | Connected interfaces disagree with geometric neighbors | Fault rejected or ignored; invariants checked | PASS |
| stale_evaluation | Scene changed since initialization | Fault rejected or ignored; invariants checked | PASS |
| stale_dispatch | Scene changed between approval and execution | Fault rejected or ignored; invariants checked | PASS |
| busy_scheduled | Second move requested while first is queued | Fault rejected or ignored; invariants checked | PASS |
| busy_moving | Second move requested while first is moving | Fault rejected or ignored; invariants checked | PASS |
| wrong_completion | Completion signal names the wrong module | Fault rejected or ignored; invariants checked | PASS |
| arrival_mismatch | Actual arrival does not match the approved pose | Fault rejected or ignored; invariants checked | PASS |
| motion_timeout | Native motion completion notification is lost | Fault rejected or ignored; invariants checked | PASS |
| stopped_controller | Controller already stopped after a safety failure | Fault rejected or ignored; invariants checked | PASS |

## What this covers and does not prove

The matrix covers the implemented detachment constraint categories: initial validity,
remaining connectivity, pivot availability, occupancy, grid bounds, modeled motion
clearance, explicit destination selection, serialization, stale-state detection,
arrival validation and timeout handling. Unsupported groups fail closed.

Fault tests temporarily corrupt live state or completion notifications in a test-only
executable. Precondition fault tests restore the fixture and then require a valid
departure to succeed. Dispatch and arrival failures stop further commands.
A timeout stops progression; it cannot undo an already executed native motion.

These are constraint-category and scenario tests, not exhaustive branch coverage or a
proof for every possible geometry. No continuous mesh collision, gravity, stress,
load capacity or coordinated group-motion guarantee is tested. Collision checks follow
VisibleSim. The inverse-endpoint gate remains part of the implementation, but this
detachment-only suite does not execute returns. Existing optional kinematics tests
are documented separately.

Detailed logs and machine-readable results are in
`applicationsBin/safeDetach/safety-cases/logs`.
