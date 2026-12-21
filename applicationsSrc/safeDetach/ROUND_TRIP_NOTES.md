# Previous optional round trip implementation

This document describes the earlier broader workflow. Zahraa's current scope is
detachment ONLY. The default application now uses `mode="detach"`, performs one
safe departure, and stops without an attachment handshake or return sequence.
See README.md for the current deliverable. Older modes remain available only
to preserve existing code and regression coverage; they are not Zahraa's tasks.

Zahraa's component checks and executes sequential, reversible 3D Catom departures.
Eva's ladder planner can propose individual rotations through this component.
The standalone demo starts with five Catoms in a line, rejects the three interior
Catoms as articulation points, executes two legal rotations, exchanges attachment
messages after each arrival, then returns through the two inverse rotations.

## Build and run

Run these commands in Ubuntu/WSL from this project's root directory:

```sh
make -C applicationsSrc/safeDetach
cd applicationsBin/safeDetach
./safeDetach -t -R -c config.xml   # terminal demonstration
./safeDetach -R -c config.xml      # graphical demonstration
```

The existing `simulatorCore/lib/libsimCatoms3D.a` and installed Linux OpenGL,
GLUT, GLEW, and muparser libraries are required. If the core library is absent,
build the Catoms3D simulator library using the repository's existing build setup
first. This application has its own Makefile; it does not change the root build,
the simulator core, or either student's existing applications.

From the project root, run the tests with:

```sh
make -C applicationsSrc/safeDetach test
```

Terminal execution returns 0 only when the exact initial configuration has been
restored and verified. Rejection, incomplete execution, or a safety failure gives
a nonzero exit status. Logs use the `[SAFE_DETACH]` prefix; native simulator output
is also present. The tests retain scenario logs in `applicationsBin/safeDetach`.

## Proposal requirements and implementation

| Requirement | Implementation |
| --- | --- |
| Initial structure check | Require at least two modules, a connected undirected graph, valid occupied cells, idle module states, and agreement between lattice adjacency and actual interfaces. |
| Safe detachment | Tarjan articulation points plus an independent BFS after removing the proposed mobile Catom. A rejected move is never scheduled. |
| Preserve remaining connectivity | The stationary remainder must remain connected. The mobile Catom retains the native rotation's physical pivot support. |
| Avoid isolated unsupported motion | Require a connected, stationary pivot adjacent to both the source and destination. Free flight is never used. |
| Target occupancy and bounds | Reject occupied destinations and positions outside the lattice before motion planning. |
| Collision and blockage checks | Use VisibleSim's legal rotation enumeration, pivot-face clearance, motion-rule blocking cells, and destination locking checks. See the model limits below. |
| Safe return before departure | Verify an exact inverse rotation and its original position AND orientation before approving the outward move. Save the full before/after scene as a return certificate. |
| Safe execution order | Schedule one checked rotation at a time; revalidate immediately before the native motion-start event. |
| Arrival and attachment | Verify position, orientation, connectivity, and the pivot interface. Send an actual attachment request after arrival and require an acknowledgement before continuing. |
| Recovery | Execute the saved inverse rotations in last-in-first-out order; check the full expected scene before every return step. No teleportation or reset is used. |
| Failure handling | Reject unsafe proposals with a reason; stop on stale state, failed arrival checks, invalid acknowledgement state, or a motion/acknowledgement timeout. |
| Group requests | Explicitly unsupported. The public movement API accepts one module. XML group detachment requests are rejected. |

The initial configuration need not be a line: the checker accepts any connected
configuration with compatible Catom connections. The supplied line is the baseline
scenario from the proposal. Connectivity is a graph property, not a load-bearing
or mechanical stability guarantee.

## Algorithms

### Connectivity

Construct an undirected graph using actual connected network interfaces, not
distance alone. In Tarjan's DFS, `discovery[u]` is the visit order and `low[u]` is
the earliest ancestor reachable through a descendant and a back edge. A non-root
vertex `u` is an articulation point if a child `v` has
`low[v] >= discovery[u]`. The DFS root is an articulation point when it has more
than one DFS child. Reject these vertices as detachment candidates.

Also run BFS on the graph without the candidate. Require every remaining vertex
to be reachable. This second implementation makes the safety check easy to audit
and serves as the independent oracle in the exhaustive graph tests.

The underlying graph algorithms perform O(V + E) visits. This small-project
implementation uses `std::map` and `std::set`, so container operations add
logarithmic factors. It recomputes checks on every proposal rather than keeping
potentially stale cached connectivity results. Recursive DFS is intended for the
small FYP scenarios, not million-module configurations.

### Motion selection

Enumerate native legal rotations for the selected module and choose a rotation
that reaches the requested empty cell. Validate its pivot, clearance stencil,
connector IDs, final pose, and exact inverse endpoint. Approval covers one native
rotation only. A distant target requires Eva's planner to propose a sequence of
reachable intermediate positions, with fresh checks at every step.

### Reversibility

VisibleSim represents a rotation as two geometric phases. The inverse swaps the
phases and their geometry, reverses the rotation axes, inverts the local transform,
and swaps pivot connectors. It is executed through the same native rotation events.
The kinematics audit compares the forward and reverse native `nextStep` matrices
at every animation step, including all 24 starting orientations in the tests.

Each certificate includes every module's ID, position and orientation before and
after its move. Only one move runs at a time. Reversing the most recent move restores
the exact obstacle arrangement for the previous certificate, allowing induction
back to the initial state. A scene mismatch invalidates this argument, so the
controller stops instead of claiming a safe return. This assumes the environment
and native motion rules remain unchanged and all module motion uses this controller.

### Communication and state machine

`Ready -> Scheduled -> Moving -> AwaitingAck -> Ready`

At the end of the return, transition to `Complete`. Safety violations transition
to `Failed`, preventing subsequent commands. Each request/acknowledgement carries
a sequence number, mobile ID, and pivot ID; sender identity and current phase are
checked. A five-second simulated timeout stops progression if a movement or
acknowledgement never completes. Timeout stops new commands; it cannot cancel a
native rotation already in flight.

VisibleSim removes the moving module's network connections during rotation and
automatically reconnects them at arrival. Therefore the moving module's network
connectivity is temporarily absent even though its physical pivot is retained.
The remaining modules stay connected. The application attachment handshake runs
after the native reconnect; it confirms arrival and authorizes the next move.
It is not a delayed physical docking mechanism. Changing physical docking would
require a separate simulator-core change and is outside this component.

## Eva's integration interface

Use `<safeDetach mode="external"/>` in the shared XML configuration and set
`SafeDetach::controller.onReady` before starting the simulator. This callback runs
after initial validation and after each acknowledged outward move. From it:

```cpp
auto decision = SafeDetach::controller.evaluate(moduleId, nextCell);
if (decision) {
    SafeDetach::controller.requestMove(moduleId, nextCell);
} else {
    // Choose another module, intermediate cell or formation order.
    std::cout << decision.reason << std::endl;
}
// After Eva verifies the completed ladder target:
// SafeDetach::controller.requestReturn();
```

`evaluate` does not move modules. `requestMove` re-evaluates and queues the request;
dispatch checks again. Use these methods from the simulator scheduler thread.
Do not mutate certificates/controller state, schedule independent native rotations,
teleport modules, change lattice geometry, or edit modules interactively during a
run. `requestReturn` begins validated LIFO restoration and disallows further
outward moves. Position AND orientation are part of the restoration requirement.

Eva remains responsible for defining the ladder's valid FCC target cells, choosing
the formation order and intermediate route, checking the complete ladder shape,
and deciding when to initiate return. Collision and attachment validation in this
component provide shared safety gates that her planner must use.

Alternatively, submit a fixed sequence for testing:

```xml
<safeDetach mode="script">
  <move module="1" x="3" y="5" z="5"/>
</safeDetach>
```

The example move is tested with the supplied five-module starting line. Whether
it is reachable in another configuration needs revalidation. Script mode returns
automatically after all moves. The default
demo chooses reachable moves automatically; it is not a ladder planner. Mark any
module `<block ... fixed="true"/>` to prohibit its movement. Fixed modules remain
available as pivots and collision obstacles. Moving a connected group is not
implemented by treating its members as independently detachable.

## Model limits

Collision checks follow this repository's discrete Catom motion model. They do not
provide an independent continuous mesh-intersection proof. Represent obstacles
as fixed Catoms in the connected scene; arbitrary meshes, disconnected scenery,
changing obstacles, torque, beam stress, gravity stability and human weight are
not modelled by this component. An unknown or invalid state is not approved.
The application's algorithm is centralized and reads the world graph. Attachment
confirmation uses actual messages, but connectivity checking is not a distributed
algorithm. These limits should be stated in the report rather than describing the
simulation as proof of a physically safe evacuation ladder.

## Research sources and attribution

1. Robert Tarjan, **Depth-First Search and Linear Graph Algorithms**, SIAM Journal
   on Computing 1(2), 146-160, 1972. DOI:
   https://doi.org/10.1137/0201010 . Basis for DFS lowpoints and articulation-point
   detection. The code is an implementation for this project; the tests use BFS
   removal checks as an independent oracle.
2. Pierre Thalamy, Benoit Piranda, Andre Naz, Julien Bourgeois,
   **Behavioral Simulations of Lattice Modular Robots with VisibleSim**, in
   Distributed Autonomous Robotic Systems, 108-119, 2022. DOI:
   https://doi.org/10.1007/978-3-030-92790-5_9 . Simulator context; actual motion
   semantics were checked against this repository's Catoms3D source files.
3. Benoit Piranda, Pawel Chodkiewicz, Pawel Holobut, Stephane P. A. Bordas,
   Julien Bourgeois, Jakub Lengiewicz, **Distributed Prediction of Unsafe
   Reconfiguration Scenarios of Modular Robotic Programmable Matter**, IEEE
   Transactions on Robotics 37(6), 2226-2233, 2021. DOI:
   https://doi.org/10.1109/TRO.2021.3074085 ; author manuscript:
   https://arxiv.org/abs/2006.11071 . Supports checking safety before execution.
   That paper solves mechanical equilibrium and instability prediction. This
   application does not implement that mechanical solver or claim its guarantees.

The return certificates, controller, integration API and tests are project-specific
engineering choices, not algorithms attributed to the cited papers. The original
proposal and slides are retained under `doc/safeDetach/references` as reference
materials; Zahraa's requested ownership is detachment, connectivity and safe return.
