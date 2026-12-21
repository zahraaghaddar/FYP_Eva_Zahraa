# Detachment communication and visible-check tests

Result: 54/54 passed.

45 XML cases repeat the existing safety scenarios with real departure communication enabled.
27 positive cases each deliver two messages before executing exactly one departure.
18 negative cases reject before sending a prepare request or starting motion.
Nine fault cases test missing, late, duplicate, incorrect or stale readiness and busy/pivot states.
The six failing-protocol cases require zero native motions. The other three require exactly one.

| Case | Expected | Result |
| --- | --- | --- |
| 01_safe_endpoint | PASS DETACHMENT_COMPLETE | PASS |
| 02_safe_other_endpoint | PASS DETACHMENT_COMPLETE | PASS |
| 03_two_modules | PASS DETACHMENT_COMPLETE | PASS |
| 04_middle_cut_vertex | DISCONNECTS_REMAINDER | PASS |
| 05_occupied_destination | TARGET_OCCUPIED | PASS |
| 06_same_cell | TARGET_OCCUPIED | PASS |
| 07_bounds_x_negative | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_x_upper | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_y_negative | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_y_upper | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_z_negative | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_z_upper | TARGET_OUT_OF_BOUNDS | PASS |
| 08_unreachable_empty_cell | NO_LEGAL_REVERSIBLE_ROTATION | PASS |
| 09_blocked_route | NO_LEGAL_REVERSIBLE_ROTATION | PASS |
| 10_fixed_module | FIXED_MODULE | PASS |
| 11_unknown_module | UNKNOWN_MODULE | PASS |
| 12_disconnected_initial | INITIAL_DISCONNECTED | PASS |
| 13_no_support | INITIAL_REQUIRES_AT_LEAST_TWO_MODULES | PASS |
| 14_group_unsupported | Group detachment is unsupported | PASS |
| 15_invalid_coordinates | Each move requires | PASS |
| 16_multiple_requests | Detachment example accepts exactly one explicit move | PASS |
| 17_orientation_00 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_01 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_02 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_03 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_04 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_05 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_06 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_07 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_08 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_09 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_10 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_11 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_12 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_13 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_14 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_15 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_16 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_17 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_18 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_19 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_20 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_21 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_22 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_23 | PASS DETACHMENT_COMPLETE | PASS |
| prepare_timeout | PIVOT_READY_TIMEOUT | PASS |
| ready_timeout | PIVOT_READY_TIMEOUT | PASS |
| late_ready | PIVOT_READY_TIMEOUT | PASS |
| stale_prepare | STALE_SCENE_DURING_PREPARE | PASS |
| pivot_not_ready | PIVOT_NOT_READY | PASS |
| stale_after_ready | STALE_SCENE_AT_DISPATCH | PASS |
| busy_preparing | Exactly one departure | PASS |
| forged_ready | Exactly one departure | PASS |
| duplicate_ready | Exactly one departure | PASS |
