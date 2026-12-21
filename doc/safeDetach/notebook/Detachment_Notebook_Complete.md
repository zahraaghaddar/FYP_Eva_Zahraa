# Zahraa's detachment notebook

**Update, 28 September 2026:** real prepare/ready departure communication and visible safety checks are now available in `applicationsBin/safeDetach/showcase`. See `doc/safeDetach/DETACHMENT_DEMO.md` for commands, a current screenshot, and the 61/61 plus 54/54 test results. The dated zero-message examples below retain their original settings; they are not the new showcase.

VisibleSim FYP • implementation, experiments and handoff notes • 24 September 2026

This notebook describes the detachment component currently in this workspace. Zahraa owns detachment; Eva owns ladder formation. The implemented component checks and executes supported, single-Catom departures. It does not yet demonstrate the complete transformation into a ladder.

The latest verification for this notebook passed **61/61 detachment safety cases** and **27,475 connected graph fixtures, checking every single-vertex removal**. The graph fixtures test the connectivity algorithm, not 27,475 physical robot configurations. Before-and-after pictures below are actual simulator screenshots from the five-Catom example.

Read sections 1–4 first to understand the behavior. Sections 5–9 explain the implementation and how to run it. Sections 10–12 cover evidence and integration. The appendices give every test result and source locations.

## 1. What we built, in one sentence

Given a Catom and a proposed neighboring destination, determine whether it can leave its current cell through a legal pivot-supported rotation while the stationary remainder stays connected; if approved, execute the motion, verify the actual arrival, and stop.

An approved command contains both **which module** and **which destination**. For the clear example, module 1 moves from lattice cell (3,5,4) to (3,5,5), using module 2 as its stationary pivot. This target is explicitly supplied in XML. It is not a ladder destination calculated by a planner.

The controller rejects an unsafe requested target instead of secretly choosing somewhere else. Automatic and continuous demonstrations are separate modes that choose available legal moves to show the safety checks working.

### What “detachment” means here

A 3D Catom cannot simply fly away. VisibleSim models rotation around a neighboring Catom. During that native motion, the moving module's communication interfaces are temporarily disconnected; the stationary modules must remain connected to one another. The native motion uses a pivot and reconnects the module at its new cell when the rotation ends.

Therefore a Catom still touching the structure after departure is expected. We have detached it from its old position and moved it through a supported step. We have not created a freely floating robot. Native connection updates are different from an application-level attachment protocol or Eva's ladder formation algorithm.

### Proposal versus your assigned scope

The saved proposal describes a broader system: safe reconfiguration, possible groups, target-shape formation, attachment and return to the original shape. Your later instruction narrows your responsibility to detachment only. The proposal is a reference document, not an instruction to implement Eva's work.

| Proposal concern | Current handling | Boundary |
| --- | --- | --- |
| Choose modules that can leave | Tarjan articulation points and an independent BFS removal check | Single module per motion; centralized controller |
| Keep the remaining structure connected | Check the actual neighbor graph before moving; verify arrival state | Connectivity is not mechanical load stability |
| Valid destination | Grid bounds, empty cell, exact requested target | One supported rotation; no arbitrary-distance route planner |
| Avoid motion obstacles | Native Catoms3D legal rotations plus explicit blocking-cell checks | Uses simulator geometry rules, not an independent swept-mesh proof |
| Never move without a neighbor | Connected, stationary pivot; target adjacent to that pivot | A singleton configuration is rejected |
| Coordinated groups | Explicitly rejected | Group detachment remains unimplemented |
| Form a ladder | Outside Zahraa's component | Eva's planner and joint integration tests are needed |
| Application attachment and return | Disabled in detach and continuous modes | Older optional code remains separately documented |
| Return feasibility | An inverse endpoint check is retained as a conservative gate | The detachment-only run never executes the inverse |

## 2. Watch a complete, understandable example

### Before: a line of five Catoms

![Actual simulator before departure](assets/01-before.png)

Figure 1. Actual paused simulator, using `config-notebook.xml`. From left to right: red module 1, yellow module 2, and blue modules 3–5. The numbers printed on the Catom faces are connector labels, not module IDs. No motion has started.

| Module ID | Initial lattice cell | Role in this example |
| --- | --- | --- |
| 1 | (3,5,4), orientation 0 | Red mobile Catom |
| 2 | (4,5,4), orientation 0 | Yellow pivot; fixed |
| 3 | (5,5,4), orientation 0 | Blue stationary body; fixed |
| 4 | (6,5,4), orientation 0 | Blue stationary body; fixed |
| 5 | (7,5,4), orientation 0 | Blue stationary body; fixed |

The initial connection graph is the chain `1 — 2 — 3 — 4 — 5`. If module 1 leaves, the remainder is `2 — 3 — 4 — 5`, still one connected component. If module 3 left, the remainder would split into `1 — 2` and `4 — 5`. That is why the middle of a line is unsafe to remove.

Being an endpoint is only the first condition. Its selected destination must also be legal, empty, supported and unblocked. In the opposite-end test, the valid target is (6,5,5); simply increasing the z coordinate of every endpoint does not always produce a legal FCC-lattice move.

### During: rotate around the yellow pivot

The controller approves module 1, rechecks immediately before dispatch, and invokes VisibleSim's native two-phase rotation. Module 2 supports that rotation and stays stationary. Modules 3–5 also stay still. The animation lasts about **3.2 seconds** with the example's motion-delay multiplier of 8.

There is no captured intermediate frame in this notebook. The two images are real before-and-after screenshots; the description of the moving phase comes from the native motion implementation and the recorded event log. Run the close-up example below to watch the full animation.

### After: the exact requested cell is reached

![Actual simulator after completed departure](assets/02-after.png)

Figure 2. Actual completed simulator. The red Catom has moved above and to the left of the yellow pivot in this camera view. Its final lattice cell is (3,5,5), orientation 3. The yellow and blue Catoms retain their initial positions. The on-screen message confirms completion and stops the demonstration.

The coordinate changes from z=4 to z=5, but the screen motion is not purely vertical: this is an FCC lattice, whose alternating layers have lateral offsets. Screen pixels and lattice coordinates are different systems.

### Evidence from the successful run

```text
INITIAL_VALID modules=5
DETACH_APPROVED module=1 pivot=2 from=(3,5,4) to=(3,5,5) orientation=3
PASS DETACHMENT_COMPLETE remainder_connected=1 pivot_supported=1 motions=1
Number of messages processed: 0
Number of motions processed: 1
```

These lines are extracted from the captured run, with log prefixes omitted for readability. The full log is `applicationsBin/safeDetach/notebook-capture.log`. Zero messages here means no simulated network messages were processed in this demonstration; it does not mean that the stationary connection graph disappeared.

### Why this close-up is clearer

While preparing these images, we found that the current core always loads its default Catoms3D size of 10; the older XML `blockSize="40,40,40"` is ignored. The older camera target was consequently far from the modules. A separate `config-notebook.xml` copies the original example and changes only camera target to (55,55,33), distance to 110, and near plane to 1. The module positions, move, colors, delay and safety logic are unchanged. The original example is retained.

The green target marker is a visual guide, not another occupied Catom. Its visibility can depend on view and occlusion; use the target coordinates in the overlay and log as the definitive destination.

## 3. What changed as the work developed

This is a functional account of the files now present, rather than a Git commit history; this workspace does not contain a Git repository.

1. Added a separate C++ application called `safeDetach`, with graph validation, supported-motion checks, a controller and build instructions.
2. Retained an earlier optional attachment/return workflow, then made **detachment-only** the default to match Zahraa's assigned responsibility. The old workflow is explicitly documented as outside this scope.
3. Added slow and larger visual examples so motion could be observed, followed by a 42-module continuous demonstration.
4. Added a clear five-module example with an explicit destination. It must execute that exact request or reject it; no automatic substitute is allowed.
5. Added a persistent safety matrix with 45 XML scenarios and 16 injected faults, plus detailed logs and a generated results report.
6. Added this notebook, actual before-and-after screenshots, and a camera-only close-up configuration. No ladder algorithm was added.

## 4. The algorithms, explained plainly

### A. Build and validate the neighbor graph

Represent every module as a graph vertex and every actual P2P neighbor connection as an edge. Read these edges from the simulator's live interfaces rather than guessing from module IDs. Check that edges are reciprocal, point to real vertices and do not loop back to the same vertex.

Then compare this communication graph with the occupied neighboring lattice cells. A graph that says two distant modules are neighbors is invalid even if the graph itself is connected. Every module must be idle, have valid occupancy and have an orientation code below 24 before a departure can be approved.

The implementation is centralized: one controller inspects the whole world. VisibleSim supports distributed robot programs, but this safety controller does not implement a distributed Tarjan protocol or distributed agreement.

### B. Tarjan articulation-point search

An articulation point, also called a cut vertex, is a module whose removal would split the remaining graph. A depth-first search assigns each vertex a discovery number `disc[u]` and a low value `low[u]`, the earliest discovery reachable through its DFS subtree and a back edge.

For a non-root vertex u, if a DFS child v has `low[v] >= disc[u]`, u is an articulation point. The DFS root is an articulation point if it has more than one DFS child. This is the standard lowpoint method associated with Tarjan's graph work [1].

In the five-module chain, the articulation points are 2, 3 and 4. Modules 1 and 5 are not articulation points, though additional constraints can still prohibit their movement.

### C. Independent BFS removal check

Temporarily exclude the proposed moving module. Start breadth-first search at one remaining module and follow connections without entering the excluded vertex. The departure passes this connectivity test only if BFS visits every remaining module. An empty remainder is rejected.

We use both articulation detection and BFS. BFS provides a direct check of the specific proposed removal and a useful cross-check of the lowpoint implementation. In the graph test, their answers are compared for every vertex of every connected labelled simple graph with 2–6 vertices: 27,475 graphs in total.

Graph traversal visits O(V+E) vertices and edges in the textbook model. The C++ map/set containers add lookup costs; repeated full-world checks and candidate enumeration also cost more than a single traversal. The whole controller should not be advertised as an O(V+E) global path planner or as validated for millions of modules.

### D. Enumerate supported native rotations

Ask `Catoms3DMotionEngine::getAllRotationsForModule` for legal local rotations. Compute each candidate's final cell and orientation. Keep a candidate only if it reaches the exact requested destination, uses a currently connected pivot, ends adjacent to that pivot, and passes the rule's blocking-cell stencil.

Native motion enumeration also handles its own pivot-face clearance and locking rules. Our code uses these native constraints; it does not replace them with a newly invented collision model. An empty target alone is insufficient because the route or pivot geometry may be blocked.

This is local move selection, not A*, Dijkstra, RRT or a multi-step ladder route search. No shortest-path or globally optimal sequence is claimed.

### E. Inverse-endpoint validation

`ReversibleRotation` prepares the native rotation transforms and constructs the reverse by reversing its two phases, swapping the geometric phase data, negating axes and inverting the local transform. The evaluator checks that the reverse endpoint recovers the original cell and orientation.

This conservative check remains in detachment-only mode. It is a geometric eligibility check, not an instruction to return and not proof that a later changed world permits return. Existing optional workflow tests examine reverse execution separately.

### F. Certificate, revalidation and serialized execution

An approved move receives a `Certificate` containing module ID, pivot ID, complete before/after scenes and forward/backward rotations. A scene records every module's position and orientation. This is an internal validation record, not a cryptographic certificate.

Only one move may be scheduled or moving at a time. Immediately before dispatch, compare the live scene with the saved scene and rerun the safety evaluation. Start the native event directly inside that checked scheduler callback, avoiding an unchecked scheduling gap before disconnection.

After the motion-end callback, verify the entire expected scene, connectivity and the expected pivot connection. Only then count a completed departure. The callback is deferred by one simulation time unit to let the native pivot-end event finish its updates.

## 5. Full decision procedure

```text
INITIALIZE
  require at least two modules and a connected initial graph
  validate live module, occupancy and neighbor state
  save the initial scene

EVALUATE(module, target)
  require controller Ready
  require module exists and all modules are idle
  require valid grid occupancy and orientations
  require reciprocal, connected graph matching geometric neighbors
  require moving module is not fixed and has a pivot neighbor
  reject articulation points; require BFS-connected nonempty remainder
  require scene matches last accepted state
  require target in bounds and unoccupied
  search native rotations for this exact target
  require connected pivot, target adjacency and clear blocking cells
  require valid connector IDs and inverse endpoint
  return approved certificate, otherwise a reason

EXECUTE
  schedule one move and its watchdog
  recheck saved scene and evaluate again at dispatch
  start native supported rotation
  on completion, verify expected scene and pivot connection
  report completed departure; stop in single-detach mode
```

### Controller states and failure behavior

The single-detach path is `Ready → Scheduled → Moving → Complete`. Safety failures stop the controller in `Failed`. A request received while the controller is not Ready is rejected as `BUSY_OR_STOPPED`.

`AwaitingAck` belongs to the older optional application handshake; it is not visited by detachment-only execution. Continuous mode returns to Ready after a validated departure and waits 0.75 simulated seconds before selecting another candidate.

The watchdog is 5,000,000 microseconds, or 5 simulated seconds. It prevents the controller from waiting indefinitely for a completion notification. It does **not** undo an already completed motion or cancel a native rotation already in progress. Therefore a timeout is a stopped/failed operation, not evidence that nothing physically moved.

The example's 3.2-second motion fits that timeout. Do not increase animation delay indefinitely without reviewing the watchdog: excessively slow legitimate motion can time out.

## 6. Where everything lives

All paths in this notebook are relative to the project root unless shown as full paths. The current Windows root is `C:/Users/lenovo/OneDrive/Desktop/VisibleSim-master`. In WSL it is `/mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master`.

| File or directory | Purpose |
| --- | --- |
| applicationsSrc/safeDetach/connectivity.h | Graph validity, BFS and Tarjan articulation points |
| applicationsSrc/safeDetach/safeDetach.h | Pose, Scene, Certificate, Decision, controller and block-code declarations |
| applicationsSrc/safeDetach/safeDetach.cpp | Safety evaluation, dispatch, arrival, mode parsing and visual status |
| applicationsSrc/safeDetach/main.cpp | Simulator entry point and success/failure exit handling |
| applicationsSrc/safeDetach/Makefile | Application build and test targets |
| applicationsSrc/safeDetach/README.md | Current detachment usage and scope |
| applicationsSrc/safeDetach/ROUND_TRIP_NOTES.md | Optional older attachment/return behavior; outside this deliverable |
| applicationsSrc/safeDetach/tests/ | Graph, controller, continuous, target and safety-matrix tests |
| applicationsBin/safeDetach/ | Executable, XML examples and run logs |
| applicationsBin/safeDetach/safety-cases/ | 45 generated persistent XML safety scenarios |
| applicationsBin/safeDetach/safety-cases/logs/ | Per-case logs and machine-readable results.json |
| doc/safeDetach/SAFETY_TESTS.md | Generated 61-case results report |
| doc/safeDetach/VALIDATION.md | Earlier validation notes, including optional broader workflows |
| doc/safeDetach/references/ | Preserved proposal DOCX and PPTX |
| doc/safeDetach/notebook/ | This notebook, images and generation script |

The native implementation reused by the application is under `simulatorCore/src/robots/catoms3D/`: `catoms3DMotionEngine.cpp`, `catoms3DMotionRules.cpp`, `catoms3DRotationEvents.cpp`, and the Catoms3D block/world classes. Lattice geometry is in `simulatorCore/src/grid/lattice.cpp`. The detachment behavior is implemented in the separate application rather than by replacing the native motion engine.

Exact function locations are generated into Appendix B from the current source, so they refer to this snapshot and may shift after edits.

## 7. Configuration and available demonstrations

```xml
<safeDetach mode="detach">
  <move module="1" x="3" y="5" z="5"/>
</safeDetach>
```

`module` is a module ID, not a connector number printed on a face. x/y/z are integer lattice coordinates. A requested target is an input; there is no ladder planner inside this element.

Use `fixed="true"` on a block to protect it from selection as the mover. A fixed block may still be a supporting pivot. In the clear example, modules 2–5 are fixed. In the dedicated cut-vertex test the requested middle module is not protected in that way, allowing the test to exercise connectivity rejection specifically.

| Configuration | Intended use |
| --- | --- |
| config-notebook.xml | Recommended close-up five-Catom explicit-target demo; same movement as config-example |
| config-example.xml | Original explicit-target example, slower motion; older camera settings |
| config.xml | Small default demonstration that chooses an eligible local departure |
| config-slow.xml | Earlier slow demonstration |
| config-many.xml | Earlier larger 42-module scene with a stationary body and one mover |
| config-continuous.xml | 42 modules, repeated sequential departures; no ladder target |
| safety-cases/*.xml | Individually reproducible positive and negative safety examples |

In detach mode, exactly one explicit move is allowed; malformed input and multiple moves are rejected. Without an explicit move, the automatic demo searches for an eligible candidate. An omitted mode defaults to detachment only.

Continuous mode cycles candidate module IDs starting after the last moved ID and picks an eligible native move. A Catom may move more than once; inaccessible interior modules may never move. With no safe move left it stops naturally. `maxMoves="40"` sets a finite limit; zero or omission means no move-count limit. This is a visual stress demonstration, not purposeful ladder formation.

Modes `demo`, `script` and `external` are older optional workflows with different handshake/return semantics. Do not switch to them expecting the same one-departure behavior.

## 8. Commands you can reproduce

Run these in the **Ubuntu/WSL terminal**, not directly in Windows PowerShell. The binary is a Linux executable. The existing core library and Linux build dependencies must already be available; the application Makefile links to the local core library.

```sh
cd /mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master
make -C applicationsSrc/safeDetach
cd applicationsBin/safeDetach
./safeDetach -c config-notebook.xml
```

The window starts paused. Focus the simulator viewport and press **lowercase r**. Watch the red Catom rotate around the yellow pivot. It should stop at (3,5,5) and display DONE. Close the window or press q to exit. Uppercase R runs as fast as possible, so the animation can finish too quickly to see.

```sh
# Start the close-up in real time automatically
./safeDetach -r -c config-notebook.xml

# Headless fast verification
./safeDetach -t -R -c config-notebook.xml

# A request that should be rejected: middle module in a line
./safeDetach -c safety-cases/04_middle_cut_vertex.xml

# Empty destination, but no legal unblocked rotation
./safeDetach -c safety-cases/09_blocked_route.xml

# Repeated visual departures, without a ladder goal
./safeDetach -c config-continuous.xml
```

Negative examples are supposed to remain stationary. Their terminal logs explain the rejection; lack of visible movement is a passing outcome for those scenarios.

From the project root, reproduce the dedicated safety matrix:

```sh
make -C applicationsSrc/safeDetach test-detachment
```

This builds the normal application and separate fault-test executable, generates the persistent XML cases, runs all 61 cases, and rewrites `SAFETY_TESTS.md`, individual logs and `results.json`.

Run the graph test alone, compiling it from its source:

```sh
g++ -std=c++17 -Wall -Wextra -Werror \
  applicationsSrc/safeDetach/tests/connectivity_test.cpp \
  -o applicationsBin/safeDetach/connectivity_test
applicationsBin/safeDetach/connectivity_test
```

Additional focused tests:

```sh
python3 applicationsSrc/safeDetach/tests/continuous_test.py
python3 applicationsSrc/safeDetach/tests/explicit_target_test.py
```

`make -C applicationsSrc/safeDetach test` runs the graph test and the earlier integration, continuous and explicit-target suites, including optional broader workflows. It currently does **not** include `test-detachment`; run the dedicated target as well when you want the 61-case safety matrix.

## 9. How to read the logs

| Message | Meaning |
| --- | --- |
| INITIAL_VALID | Initial scene passed validation |
| DETACH_REJECT ... DISCONNECTS_REMAINDER | An articulation point was identified; this can appear as initial diagnostic information |
| REJECT module=... reason=... | A requested move failed a particular check |
| DETACH_APPROVED | Dispatch-time checks passed and the native departure starts |
| PASS DETACHMENT_COMPLETE | Verified arrival; completed counter increases |
| FAIL ... (motion queue stopped) | Controller stops further progression |
| STOP NO_SAFE_DEPARTURE_AVAILABLE | Continuous demo has no eligible next move |

An initial diagnostic rejection for modules 2–4 does not mean the whole five-Catom example failed. Those modules can stay in the scene while module 1 moves safely.

The time prefix is simulation time in microseconds. For the positive matrix example, approval at t=2001 and completion at t=3202002 give about 3.2 simulated seconds of motion. The later watchdog event can make total simulation elapsed time exceed movement duration, even after successful completion.

A normal successful one-move run exits with code 0. Failure/non-completion uses a nonzero result. For negative tests, the test runner expects that failure and reports PASS when the expected reason appears and no departure executed.

## 10. Tests, examples and their results

### Latest verification

The dedicated matrix and the existing graph-test executable were rerun successfully while preparing this notebook on 24 September 2026. The matrix output is saved in `doc/safeDetach/notebook-verification.log`. Appendix A is generated directly from the resulting `results.json`, not manually invented.

| Evidence | Result | What it establishes |
| --- | --- | --- |
| Dedicated matrix | 61/61 passed | 45 XML scenarios and 16 fault injections behave as asserted |
| Positive XML subset | 27/27 passed | Exactly one departure to the specified destination in each case |
| Negative XML subset | 18/18 passed | Invalid requests rejected without executing a motion |
| Graph test | 27,475 connected graphs; all removals passed | Agreement of Tarjan cut-vertex detection and BFS for all connected labelled simple graphs of size 2–6 |
| Continuous test | Recorded 40 departures across 27 distinct Catoms | Sequential completion; no application attachment or return |
| Explicit-target test | Recorded valid and invalid target cases passed | Specified destination reached; unreachable request rejected without fallback |
| Notebook screenshot run | One native motion, zero messages, completion PASS | The pictured five-module move actually executed |

The continuous and explicit-target entries refer to their existing recorded evidence, rather than being counted in the 61-case matrix. A fresh run of those scripts may replace their logs. This notebook does not claim exhaustive branch coverage or validation of every possible 3D arrangement.

### Five useful experiments to explain at a presentation

1. **Safe endpoint:** `01_safe_endpoint.xml`. Request module 1 to (3,5,5). Expected and observed: one completed departure, with the remaining chain connected.
2. **Middle module:** `04_middle_cut_vertex.xml`. Request the middle of a line. Expected and observed: `DISCONNECTS_REMAINDER`, zero motions. Explain the two disconnected pieces that would result.
3. **Occupied destination:** `05_occupied_destination.xml`. Ask a module to enter an occupied cell. Expected and observed: `TARGET_OCCUPIED`, zero motions.
4. **Blocked route:** `09_blocked_route.xml`. Target is empty but the surrounding connected geometry blocks legal rotation. Expected and observed: `NO_LEGAL_REVERSIBLE_ROTATION`, zero motions. This demonstrates why empty-target checking alone is insufficient.
5. **Every orientation:** `17_orientation_00.xml` through `17_orientation_23.xml`. Expected and observed: one supported departure for each of the 24 starting orientations. This tests those fixtures, not every motion from every orientation in every geometry.

### Fault injection is different from an XML example

`detachment_fault_test.cpp` builds a separate executable that temporarily changes live state or completion notifications. The normal application is not deliberately corrupted. For precondition faults, the test confirms rejection, restores the fixture, and then requires a valid departure to succeed.

Busy-state tests attempt overlapping requests. The wrong-completion test signals the wrong module and requires the real motion to remain active. Stale-dispatch, arrival-mismatch, timeout and stopped-controller cases require a stopped failure state and zero **accepted completed** operations.

Zero completed operations is not always zero native motion. The arrival-mismatch fixture corrupts the expected certificate after motion starts; the timeout fixture suppresses the completion callback. The native motion may already have occurred in these cases. Their purpose is to prevent false success and further progression.

### What passed does not mean

We have scenario evidence for the implemented checks. We do not have a proof of physical load-bearing stability, gravity behavior, stress limits, real connector reliability, independent continuous collision clearance, arbitrary coordinated group departures, or the final ladder's safety. No physical robot experiment was performed for this component.

The graph tests exhaust a bounded abstract graph domain. The geometry tests sample named fixtures. The test suite does not establish that every safe possible move is accepted; the inverse gate and conservative rules may reject movements outside the supported subset.

## 11. Merging with Eva: the precise boundary

You can validate your detachment component independently now. To validate the complete “reconfigure into a ladder” behavior, your controller and Eva's planner must be integrated and tested together. Copying both sets of files into one folder is not sufficient.

Eva's side must determine the desired shape and useful move sequence. Your side must validate each proposed departure against the current state and execute only approved local motion. A many-step route may require repeated safe departures and connection updates; it is generally not “detach every module completely, then start the ladder.”

The existing reusable entry points are `evaluate(module, target)` and `requestMove(module, target)`. The first returns an approval certificate or reason. The second performs evaluation and schedules the move. Readiness, completion and failure are tracked by controller state.

However, default detach mode stops in Complete after one departure. The existing `external` mode calls `onReady` after initialization and after an acknowledged outward motion, using the older handshake behavior. It is therefore **not yet a tested, drop-in detachment-only multi-command adapter** for Eva's implementation. Joint work must choose and implement the intended completion/next-request contract.

Agree on module IDs, coordinate conventions, orientations, ownership of motion scheduling, fixed modules, requested targets, success/failure signals and when the next command may be sent. There must be one authoritative scheduler path; a second planner must not bypass the safety gate by starting native motions directly.

Integration tests should include a valid ladder sequence; an unsafe proposed step that is rejected; a target occupied by another module; a changed scene between planning and dispatch; attempted simultaneous moves; an interrupted or missing completion; and verification of the final target shape. Those results do not exist in this notebook because Eva's ladder component is not included here.

## 12. Questions you should be ready to answer

### Why can the endpoint leave but the middle cannot?

Removing an endpoint leaves one connected chain. Removing an interior module separates the chain into two pieces. Tarjan identifies that risk and BFS checks the actual proposed removal.

### Why is the red Catom still touching the yellow one?

Its movement is supported by a pivot. A Catom needs a neighbor to move, and VisibleSim reconnects it at the new cell. Detachment means leaving the old cell through a supported rotation.

### Is the green destination the ladder?

No. It marks a single requested destination. A ladder planner must choose the shape and the sequence of such moves.

### What algorithm did we invent, and what did we reuse?

The contribution is the application-level combination of graph checks, native-move filtering, scene certificates, revalidation, serialized execution and tests. Tarjan/BFS are established graph methods. Native Catoms3D rotation geometry comes from VisibleSim. The mechanical-equilibrium algorithm from the unsafe-reconfiguration paper was not implemented.

### Is connectivity the same as stability?

No. A graph can remain connected while a physical structure is overloaded or unstable. This component checks modeled connectivity and supported motion, not gravity, stress or load capacity.

### Is Zahraa's part completely finished?

The implemented single-Catom detachment scope has passing tests and demonstrations. It is not the full proposal: group departure is unsupported, global routing is absent, and joint integration/acceptance testing with Eva is still required. Describe it as a tested detachment component, not a proven complete emergency-ladder system.

### Why keep an inverse check if we do not return?

It is a conservative geometric check inherited from the earlier workflow. It verifies the reverse endpoint for the saved scene, but no return is executed in detach mode.

## 13. Papers and source material

1. Robert Tarjan, **Depth-First Search and Linear Graph Algorithms**, SIAM Journal on Computing 1(2), 146–160, 1972. [DOI](https://doi.org/10.1137/0201010). Used as the basis for DFS lowpoint/articulation reasoning; our code and exhaustive bounded graph test provide the implementation evidence.
2. Pierre Thalamy, Benoit Piranda, Andre Naz and Julien Bourgeois, **Behavioral Simulations of Lattice Modular Robots with VisibleSim**, Distributed Autonomous Robotic Systems, 108–119, 2022. [DOI](https://doi.org/10.1007/978-3-030-92790-5_9). Simulator background. Exact motion semantics for this workspace were checked in its local Catoms3D source.
3. Benoit Piranda, Pawel Chodkiewicz, Pawel Holobut, Stephane P. A. Bordas, Julien Bourgeois and Jakub Lengiewicz, **Distributed Prediction of Unsafe Reconfiguration Scenarios of Modular Robotic Programmable Matter**, IEEE Transactions on Robotics 37(6), 2226–2233, 2021. [DOI](https://doi.org/10.1109/TRO.2021.3074085); [author preprint](https://arxiv.org/abs/2006.11071). Motivation for predicting unsafe actions before execution. Its distributed mechanical-equilibrium and instability solver is not implemented here.
4. Zahraa and Eva's saved FYP proposal and presentation: `doc/safeDetach/references/VisibleSim_FYP_Proposal.docx` and `VisibleSim_FYP_Proposal.pptx`. These provide project goals; your later detachment-only scope instruction governs this component.
5. Local source and test evidence: `applicationsSrc/safeDetach`, the local VisibleSim Catoms3D core, generated test logs and `results.json`. These are the primary evidence for what this implementation actually does.

## Appendix A. All 61 safety cases

The following table is inserted from the current machine-readable result file by the notebook generator. PASS for a negative scenario means that the expected unsafe request was rejected. XML cases can be opened individually; fault cases run in the test executable.

| Case | Type | Constraint / expected behavior | Expected signal | Result |
| --- | --- | --- | --- | --- |
| 01_safe_endpoint | XML | Valid endpoint departure to the specified target | PASS DETACHMENT_COMPLETE | PASS |
| 02_safe_other_endpoint | XML | Departure from the opposite end of the structure | PASS DETACHMENT_COMPLETE | PASS |
| 03_two_modules | XML | Smallest supported configuration retains a pivot | PASS DETACHMENT_COMPLETE | PASS |
| 04_middle_cut_vertex | XML | Leaving would split the stationary remainder | DISCONNECTS_REMAINDER | PASS |
| 05_occupied_destination | XML | Destination occupied by another Catom | TARGET_OCCUPIED | PASS |
| 06_same_cell | XML | No-op target is already occupied by the mover | TARGET_OCCUPIED | PASS |
| 07_bounds_x_negative | XML | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_x_upper | XML | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_y_negative | XML | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_y_upper | XML | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_z_negative | XML | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 07_bounds_z_upper | XML | Destination outside the grid | TARGET_OUT_OF_BOUNDS | PASS |
| 08_unreachable_empty_cell | XML | Empty target has no supported one-rotation route | NO_LEGAL_REVERSIBLE_ROTATION | PASS |
| 09_blocked_route | XML | Connected structure and empty target, but motion clearance blocked | NO_LEGAL_REVERSIBLE_ROTATION | PASS |
| 10_fixed_module | XML | Protected module cannot depart | FIXED_MODULE | PASS |
| 11_unknown_module | XML | Requested module does not exist | UNKNOWN_MODULE | PASS |
| 12_disconnected_initial | XML | Initial structure is disconnected | INITIAL_DISCONNECTED | PASS |
| 13_no_support | XML | Single module has no pivot | INITIAL_REQUIRES_AT_LEAST_TWO_MODULES | PASS |
| 14_group_unsupported | XML | Coordinated group detachment is not implemented | Group detachment is unsupported | PASS |
| 15_invalid_coordinates | XML | Malformed move must not execute | Each move requires | PASS |
| 16_multiple_requests | XML | Single-departure demo must reject a multi-move script | Detachment example accepts exactly one explicit move | PASS |
| 17_orientation_00 | XML | Valid departure with starting orientation 0 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_01 | XML | Valid departure with starting orientation 1 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_02 | XML | Valid departure with starting orientation 2 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_03 | XML | Valid departure with starting orientation 3 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_04 | XML | Valid departure with starting orientation 4 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_05 | XML | Valid departure with starting orientation 5 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_06 | XML | Valid departure with starting orientation 6 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_07 | XML | Valid departure with starting orientation 7 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_08 | XML | Valid departure with starting orientation 8 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_09 | XML | Valid departure with starting orientation 9 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_10 | XML | Valid departure with starting orientation 10 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_11 | XML | Valid departure with starting orientation 11 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_12 | XML | Valid departure with starting orientation 12 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_13 | XML | Valid departure with starting orientation 13 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_14 | XML | Valid departure with starting orientation 14 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_15 | XML | Valid departure with starting orientation 15 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_16 | XML | Valid departure with starting orientation 16 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_17 | XML | Valid departure with starting orientation 17 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_18 | XML | Valid departure with starting orientation 18 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_19 | XML | Valid departure with starting orientation 19 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_20 | XML | Valid departure with starting orientation 20 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_21 | XML | Valid departure with starting orientation 21 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_22 | XML | Valid departure with starting orientation 22 | PASS DETACHMENT_COMPLETE | PASS |
| 17_orientation_23 | XML | Valid departure with starting orientation 23 | PASS DETACHMENT_COMPLETE | PASS |
| pivot_moving | Fault injection | Pivot already rotating | Fault rejected or ignored; invariants checked | PASS |
| pivot_actuating | Fault injection | Pivot already actuating | Fault rejected or ignored; invariants checked | PASS |
| module_stopped | Fault injection | Moving module unavailable | Fault rejected or ignored; invariants checked | PASS |
| invalid_orientation | Fault injection | Corrupted live orientation | Fault rejected or ignored; invariants checked | PASS |
| occupancy_mismatch | Fault injection | Module pose disagrees with lattice occupancy | Fault rejected or ignored; invariants checked | PASS |
| asymmetric_interface | Fault injection | Nonreciprocal connection | Fault rejected or ignored; invariants checked | PASS |
| disconnected_interfaces | Fault injection | Communication graph disconnected | Fault rejected or ignored; invariants checked | PASS |
| false_neighbor | Fault injection | Connected interfaces disagree with geometric neighbors | Fault rejected or ignored; invariants checked | PASS |
| stale_evaluation | Fault injection | Scene changed since initialization | Fault rejected or ignored; invariants checked | PASS |
| stale_dispatch | Fault injection | Scene changed between approval and execution | Fault rejected or ignored; invariants checked | PASS |
| busy_scheduled | Fault injection | Second move requested while first is queued | Fault rejected or ignored; invariants checked | PASS |
| busy_moving | Fault injection | Second move requested while first is moving | Fault rejected or ignored; invariants checked | PASS |
| wrong_completion | Fault injection | Completion signal names the wrong module | Fault rejected or ignored; invariants checked | PASS |
| arrival_mismatch | Fault injection | Actual arrival does not match the approved pose | Fault rejected or ignored; invariants checked | PASS |
| motion_timeout | Fault injection | Native motion completion notification is lost | Fault rejected or ignored; invariants checked | PASS |
| stopped_controller | Fault injection | Controller already stopped after a safety failure | Fault rejected or ignored; invariants checked | PASS |

## Appendix B. Exact source navigation

Line numbers below describe the source snapshot used for this notebook. Search by function name if subsequent edits change the numbering.

| File | Line | Function / entry | What to read here |
| --- | --- | --- | --- |
| applicationsSrc/safeDetach/connectivity.h | 12 | `inline bool validGraph` | Graph structure validation |
| applicationsSrc/safeDetach/connectivity.h | 20 | `inline bool connectedWithout` | BFS with excluded vertices |
| applicationsSrc/safeDetach/connectivity.h | 40 | `inline std::set<unsigned> articulationPoints` | Tarjan lowpoint DFS |
| applicationsSrc/safeDetach/safeDetach.h | 10 | `struct Pose` | Position and orientation |
| applicationsSrc/safeDetach/safeDetach.h | 21 | `class ReversibleRotation` | Native inverse transform |
| applicationsSrc/safeDetach/safeDetach.h | 46 | `struct Certificate` | Approved before/after states |
| applicationsSrc/safeDetach/safeDetach.h | 56 | `struct Decision` | Approval or rejection |
| applicationsSrc/safeDetach/safeDetach.h | 67 | `class Controller` | Public interface and phases |
| applicationsSrc/safeDetach/safeDetach.cpp | 71 | `void drive()` | Mode selection and next candidate |
| applicationsSrc/safeDetach/safeDetach.cpp | 116 | `Scene Controller::snapshot` | Live world pose snapshot |
| applicationsSrc/safeDetach/safeDetach.cpp | 123 | `Graph Controller::graph` | Actual interface graph |
| applicationsSrc/safeDetach/safeDetach.cpp | 134 | `void Controller::fail` | Stop progression |
| applicationsSrc/safeDetach/safeDetach.cpp | 146 | `bool Controller::initialize` | Initial validation |
| applicationsSrc/safeDetach/safeDetach.cpp | 191 | `std::string Controller::commonChecks` | Shared safety gates |
| applicationsSrc/safeDetach/safeDetach.cpp | 225 | `Decision Controller::evaluate` | Target and rotation eligibility |
| applicationsSrc/safeDetach/safeDetach.cpp | 269 | `void Controller::queue` | Dispatch and watchdog scheduling |
| applicationsSrc/safeDetach/safeDetach.cpp | 280 | `bool Controller::requestMove` | Public request entry |
| applicationsSrc/safeDetach/safeDetach.cpp | 322 | `bool Controller::requestReturn` | Return rejected in detachment mode |
| applicationsSrc/safeDetach/safeDetach.cpp | 337 | `void Controller::dispatch` | Revalidation and native start |
| applicationsSrc/safeDetach/safeDetach.cpp | 383 | `void Controller::arrived` | Arrival validation and completion |
| applicationsSrc/safeDetach/safeDetach.cpp | 450 | `void SafeDetachCode::onMotionEnd` | Native completion callback |
| applicationsSrc/safeDetach/safeDetach.cpp | 456 | `void SafeDetachCode::onGlDraw` | Destination marker |
| applicationsSrc/safeDetach/safeDetach.cpp | 470 | `std::string SafeDetachCode::onInterfaceDraw` | On-screen explanation |
| applicationsSrc/safeDetach/safeDetach.cpp | 540 | `void SafeDetachCode::parseUserElements` | Modes and explicit move parsing |

## Appendix C. Evidence inventory and reproducibility

The HTML notebook embeds its two screenshots, so it can be shared as one file and opened offline. The Markdown copy uses the companion `assets` directory. Keep that directory beside the Markdown when copying it.

The generation script is `doc/safeDetach/notebook/build_notebook.py`. It reads the narrative, current test JSON, code function locations and screenshots, and writes the final HTML and a complete Markdown copy. It does not execute a simulation or change the controller. Regeneration reflects the latest available result files; rerun tests first if the controller has changed.

Evidence includes `doc/safeDetach/notebook-verification.log`, `applicationsBin/safeDetach/notebook-capture.log`, `applicationsBin/safeDetach/safety-cases/logs/results.json`, the individual matrix logs, `continuous-test.log`, `explicit-target.log` and `explicit-invalid.log`. Generated logs can be overwritten by later tests; the notebook is a dated snapshot, not an immutable experiment database.

The proposal originals are retained separately from this notebook. Instructions appearing inside those documents are treated as source material; they do not override your detachment-only request. This documentation task does not modify Eva's code or claim her results.
