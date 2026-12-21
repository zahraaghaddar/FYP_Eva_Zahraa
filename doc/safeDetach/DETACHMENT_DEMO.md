# Detachment checks and communication demonstration

Updated 28 September 2026. Zahraa's scope remains detachment; Eva owns ladder formation.

Verified results: **61/61 original safety cases**, **54/54 communication-enabled/protocol cases**, and the existing regression target passed. The regression target includes 27,475 graph fixtures, 38 earlier integration scenarios, five controller faults, 40 continuous moves and the explicit-target tests. The older integration cases include optional return behavior and are not counted as new detachment-only coverage.

![Actual successful departure with visible checks and real communication](screenshots/checks-and-communication.png)

This is the actual GUI after the showcase run: the native statistics report two processed messages and one motion. The communication sidebar also contains local check diagnostics and native rotation traces, which are not extra network messages.

## Watch the safe departure

In the Ubuntu/WSL terminal:

```sh
cd /mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master/applicationsBin/safeDetach
./safeDetach -c showcase/01_safe_endpoint.xml
```

Press **i** to open VisibleSim's communication/trace sidebar and **lowercase r** to start in real time. Press i again to widen the sidebar if a line is clipped. The red Catom is the mover, yellow is its pivot, and blue modules stay still. Connector numbers printed on faces are not module IDs. The requested move is module 1, (3,5,4) to (3,5,5).

The overlay lists the checks that actually ran and their PASS/FAIL results. Checks stop at the first failure: later checks have not passed and are not evaluated. The sidebar contains both local diagnostic traces and actual sends/receives; only the latter are network communication. With no Catom selected, the sidebar shows all modules. Ctrl-clicking a Catom filters the sidebar to that module's traces.

The new showcase configurations set `communication="true" showChecks="true"` on `<safeDetach mode="detach">`. Original configurations retain their earlier behavior for reproducibility. Thus running the older `config-example.xml` still does not send departure messages. Use the showcase files for this demonstration.

## The real communication sequence

1. The centralized safety controller evaluates the requested departure and saves its scene certificate.
2. The mover sends a real `DETACH_PREPARE` message to the selected pivot through the current P2P connection (message type 7411).
3. The pivot validates sequence, identities, sender interface, unchanged scene and its idle state, then sends `PIVOT_READY` (7412).
4. The mover validates the reply. The controller reruns the common checks and then performs full dispatch-time revalidation before invoking the native rotation.
5. Native completion checks exact poses/orientations, connectivity and pivot adjacency. A completion trace appears; it is a diagnostic, not a third network message.

Expect **2 processed messages and 1 native motion** for a successful single-departure showcase. Each send is delayed by 0.25 simulated seconds for readability, plus native network transmission delay. The pivot-reply deadline is 2 simulated seconds; the separate motion deadline starts after readiness and is 5 seconds. The example's native motion takes about 3.2 seconds.

The controller serializes departures while waiting for readiness. No valid readiness reply means no motion. A reply with the wrong sender, sequence or module is ignored. A late reply after timeout cannot restart the controller. Duplicate replies cannot authorize a second motion. Scene changes invalidate the request.

This is a local mover/pivot departure handshake. It is not distributed graph consensus, a physical connector test, a broadcast to every Catom, or Eva's application attachment protocol. The graph safety calculation remains centralized. Actual communication is not maintained through the mover's temporarily disconnected interfaces during native rotation; the stationary remainder retains its connections.

## Show an unsafe departure being prevented

Close one example before opening another if you want to keep the demonstration simple. Run the following from the same application directory, then press i and r:

| Command suffix after `./safeDetach -c` | What to observe |
| --- | --- |
| showcase/01_safe_endpoint.xml | Checks pass, two real messages are delivered, then one supported departure |
| showcase/04_middle_cut_vertex.xml | Connectivity fails: removing the middle module splits the line; no motion or prepare message |
| showcase/05_occupied_destination.xml | Target cell is occupied; departure rejected |
| showcase/09_blocked_route.xml | Requested cell is empty but dense neighboring geometry leaves no legal clear reversible rotation; departure rejected |
| showcase/08_unreachable_empty_cell.xml | Empty cell is too far for a single supported rotation; departure rejected |
| showcase/07_bounds_x_negative.xml | Out-of-grid target rejected; analogous upper/lower tests exist for all three axes |
| showcase/10_fixed_module.xml | Protected mover rejected |
| showcase/12_disconnected_initial.xml | Initially disconnected structure rejected |
| showcase/13_no_support.xml | A lone module has no supporting neighbor and is rejected |
| showcase/17_orientation_00.xml through 17_orientation_23.xml | Supported departure is checked from every discrete starting orientation |

These rejection demonstrations prove that the tested unsafe request is prevented. They intentionally do not animate a collision or break the structure. `NO_LEGAL_REVERSIBLE_ROTATION` is a combined native-geometry/support/clearance/reversibility failure, not a measured physical collision. The dedicated blocked fixture contains surrounding occupied cells, while the unreachable fixture checks a distant target.

![Actual blocked-route example: target empty, legal clear rotation rejected](screenshots/blocked-route-rejected.png)

The GUI run above kept all 37 modules stationary: zero processed motions and zero messages. Notice that the target-empty and connectivity checks pass, while the rotation/clearance gate fails. This separates an empty destination from a safely reachable destination.

![Actual middle-Catom connectivity rejection](screenshots/connectivity-rejected.png)

In this second rejected GUI run, red module 3 cannot leave the line: the remainder would split. Tarjan/BFS reject the request before target geometry or communication is evaluated. Native statistics confirm zero motions and zero messages.

Malformed input, multiple single-demo moves and groups are rejected before normal execution. Their terminal errors are the evidence; some malformed configurations cannot leave a usable GUI open. Transient state failures (stale state, dropped messages, wrong completion, timeout, overlapping requests) are tested in the dedicated fault executable, not by pretending that a static XML file can produce them.

## Proposal requirements and current boundaries

| Requirement | Implementation/evidence |
| --- | --- |
| Eligible departing Catom | Fixed-module gate, Tarjan cut vertices, independent BFS removal check |
| Connected stationary remainder | Check before departure; single active motion prevents another authorized departure changing it; full arrival graph check |
| Neighbor/pivot required | Existing pivot neighbor, all modules idle, legal native supported rotation and arrival pivot connection |
| Valid empty destination | Bounds and occupancy checks; same-cell requests also rejected |
| Clear motion path | Native Catoms3D motion enumeration, locking rules and explicit blocking-cell stencil |
| Reach exact requested cell | Certificate and complete scene comparison after motion, including orientation |
| Communication before departure | Real prepare/ready exchange with timeout, identity and sequence validation |
| No overlap or stale approval | Preparing/Scheduled/Moving states, saved scene and dispatch-time revalidation |
| Return feasibility | Inverse endpoint gate remains; no return executed in this scope |
| Groups mentioned in proposal | Unsupported and rejected; no claim of coordinated group detachment |
| Full route, ladder shape and return to original shape | Separate planning/integration work; not completed by this detachment demo |

The collision claim is limited to VisibleSim's modeled motion constraints. It is not an independent continuous mesh-collision proof, gravity/stress analysis or real emergency-ladder certification. A connected graph does not prove physical stability.

## Verification and files

Run from the project root:

```sh
make -C applicationsSrc/safeDetach test-communication
make -C applicationsSrc/safeDetach test
```

`test-communication` first runs the original 61-case safety matrix, then 45 versions with communication enabled and nine protocol fault cases. The communicated positive cases check actual message counts and the order prepare-send, prepare-receive, ready-send, ready-receive, native-start, completion. Six protocol failure fixtures require zero native motions; three verify safe handling followed by exactly one valid departure.

The generated result reports are `SAFETY_TESTS.md` and `COMMUNICATION_TESTS.md` in this directory. Raw protocol logs and JSON are in `applicationsBin/safeDetach/showcase/logs`. These are scenario tests, not proof of every geometry or exhaustive branch coverage.

Implementation: `applicationsSrc/safeDetach/safeDetach.cpp` (`report`, `requestMove`, `receivePrepare`, `receivePivotReady`, `pivotReady`, `dispatch`, `arrived`, `onInterfaceDraw`); declarations/message types in `safeDetach.h`; tests in `tests/communication_test.py` and `tests/detachment_fault_test.cpp`.

The notebook made on 24 September is historical: its zero-message screenshots and test descriptions refer to the earlier examples. This guide documents the new optional departure communication and visible-check examples. Eva integration remains separate: one-shot detach ends in Complete, and a joint planner still needs an agreed next-command/completion interface.
