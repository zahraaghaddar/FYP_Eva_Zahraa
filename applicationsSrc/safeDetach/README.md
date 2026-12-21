# Zahraa's detachment component

## Ordered one-by-one departures

Run `./safeDetach -r -c config-sequential.xml` from `applicationsBin/safeDetach`.
It moves Catom 1 and then Catom 5 to their specified cells, with checks and a
prepare/ready exchange before each motion. Press i for the communication sidebar.
The next request is evaluated only after verified completion of the previous one.
Any rejected step stops the list. See `../../doc/safeDetach/SEQUENTIAL_INTERFACE.md`.
Run `make -C applicationsSrc/safeDetach test-sequential` from the project root to test it.

## Visible checks and real departure communication (28 September)

Run `make -C applicationsSrc/safeDetach test-communication` from the project root.
Then, from `applicationsBin/safeDetach`, open
`./safeDetach -c showcase/01_safe_endpoint.xml`. Press **i** for the communication
sidebar and **lowercase r** to start. The overlay shows actual PASS/FAIL checks;
the mover sends DETACH_PREPARE and must receive the pivot's PIVOT_READY before
dispatch. A successful single-departure showcase processes two real messages.

Use `showcase/04_middle_cut_vertex.xml`, `05_occupied_destination.xml` and
`09_blocked_route.xml` to see connectivity, occupancy and native motion-clearance
rejections. The full guide is `../../doc/safeDetach/DETACHMENT_DEMO.md`.

These files enable `communication="true" showChecks="true"`. Original examples
retain their earlier settings. The no-message descriptions below apply to those
original configurations, not the new showcase. The new exchange authorizes
departure; it is not the optional application attachment/return workflow.

## Detachment safety test examples

Run `make -C applicationsSrc/safeDetach test-detachment` from the project root.
This creates and tests named examples under `applicationsBin/safeDetach/safety-cases`
and writes the results to `doc/safeDetach/SAFETY_TESTS.md`. Every successful XML
example performs one departure to its specified destination; rejected examples
must perform zero movements. Fault injection is confined to a separate test binary.

From `applicationsBin/safeDetach`, open a paused example and press lowercase `r`:

```sh
./safeDetach -c safety-cases/01_safe_endpoint.xml
./safeDetach -c safety-cases/04_middle_cut_vertex.xml
./safeDetach -c safety-cases/05_occupied_destination.xml
./safeDetach -c safety-cases/09_blocked_route.xml
```

The latter three should remain stationary because their requested departures are
unsafe. Logs identify the rejection reason. The test suite does not run ladder
formation, attachment messages or return sequences.

## Clear example with a specified destination

From `applicationsBin/safeDetach`, run `./safeDetach -c config-example.xml`.
The window starts paused. Press lowercase `r` to move red Catom 1 from (3,5,4)
to (3,5,5), marked by a green wire outline. Yellow Catom 2 is the stationary
pivot. The other three Catoms remain stationary and blue. One supported departure
executes over 3.2 seconds, then stops with an on-screen completion message.
The green marker is a visual guide, not an occupied lattice cell.

This example supplies one explicit `<move>` in detach mode. The controller must
reach that destination or reject the request; it cannot substitute an arbitrary
neighboring position. No ladder formation, application attachment handshake or
return runs. This is the recommended first example for understanding detachment.

## Continuous visual demonstration

From `applicationsBin/safeDetach`, launch `./safeDetach -c config-continuous.xml`
and press lowercase `r` in the window. This close-up, 42-module configuration
uses continuous mode: repeatedly select the next eligible module in ID order,
check all departure constraints, move it, then wait 0.75 seconds before selecting
another. The active module turns red and its pivot yellow. Each move lasts about
3.2 seconds. No attachment messages, ladder formation or return sequence runs.
Close the window to stop. If no safe departure remains, the demo stops naturally.

Continuous detachment means successive supported departures, not releasing modules
into free flight or guaranteeing that every interior module can move. The same
Catom can be selected again on a later pass. The original one-departure demo below
remains available. For a finite continuous run, set `maxMoves` on the `safeDetach`
element; zero or omission means no move limit.

Your responsibility is **detachment only**. The default demo validates the initial
structure, identifies an eligible Catom, checks its departure, executes one
pivot-supported rotation, verifies the result, and stops. It does not form a ladder,
send application attachment requests, or execute a return sequence.

## Your algorithm

1. Read the actual neighbor connections and validate the initial connected structure.
2. Find articulation points with Tarjan's DFS algorithm. Reject a Catom if removing
   it would split the remaining structure.
3. Independently verify the remaining connectivity using BFS.
4. Require a stationary pivot and a legal native rotation.
5. Check destination bounds, occupancy and the simulator's collision/blockage rules.
6. Recheck the scene immediately before executing the departure.
7. Execute one movement and verify the remainder is connected and pivot support is
   present. Report `PASS DETACHMENT_COMPLETE`, then stop.

The supplied five-Catom line demonstrates why its three interior modules cannot
detach while an endpoint may be eligible. Being an endpoint alone is insufficient:
its proposed rotation must also pass the motion checks.

## Run your demo

From the project root in Ubuntu/WSL:

```sh
make -C applicationsSrc/safeDetach
cd applicationsBin/safeDetach
./safeDetach -R -c config.xml
```

Use `./safeDetach -t -R -c config.xml` for a terminal run without graphics.
The supplied XML uses `<safeDetach mode="detach"/>`. Omitting the mode or the
whole `safeDetach` element also selects detachment only. Success means one checked
departure completed; it does not mean the original shape was restored.
Return commands are rejected in this mode.

From the project root, run tests using:

```sh
make -C applicationsSrc/safeDetach test
```

The detachment tests verify exactly one motion and no application attachment
request, acknowledgement, or return action. The suite also retains earlier
optional-workflow tests to avoid breaking existing code.

## Meaning of detachment in VisibleSim

A Catom cannot be released into free flight. Its departure is a rotation supported
by a neighboring pivot. VisibleSim automatically updates connections during and
after that rotation. These simulator updates are necessary for a valid departure;
they are not Eva's ladder algorithm or an application attachment protocol.

The stationary remainder must stay connected. During rotation the moving Catom's
network interfaces are temporarily absent, but the native motion retains its
physical pivot. Your demonstration ends after this departure.

Collision checks follow VisibleSim's motion rules and blocking cells. They do not
provide an independent continuous mesh-collision proof or a physical load-bearing
safety analysis. Group detachment is unsupported and rejected. The centralized
graph checker is intended for small FYP scenarios.

## Files and scope

- `connectivity.h`: Tarjan articulation points and BFS connectivity.
- `safeDetach.cpp`: state validation, legal departure selection and execution.
- `safeDetach.h`: controller types and the `evaluate` / `requestMove` interface.
- `../../applicationsBin/safeDetach/config.xml`: the five-Catom departure demo.

Older optional handshake and return code remains available in explicitly selected
legacy modes; it is disabled in the default detachment workflow. Its original notes
are preserved in ROUND_TRIP_NOTES.md, and it is not part of your assigned work.
The checker conservatively retains the existing inverse-endpoint validation, but
the default demo never executes a return.

Ladder design, formation order, target-shape validation and application attachment
are outside this deliverable. Your proposal and slides remain unchanged in
`doc/safeDetach/references`; your latest scope instruction takes precedence.

## Published references

- Robert Tarjan, *Depth-First Search and Linear Graph Algorithms*, SIAM Journal
  on Computing 1(2), 146-160, 1972. https://doi.org/10.1137/0201010 . Basis for
  the articulation-point algorithm used to reject connectivity-breaking departures.
- Pierre Thalamy, Benoit Piranda, Andre Naz, Julien Bourgeois, *Behavioral
  Simulations of Lattice Modular Robots with VisibleSim*, 2022.
  https://doi.org/10.1007/978-3-030-92790-5_9 . Simulator context; actual movement
  semantics were checked against this project's Catoms3D implementation.
- Benoit Piranda et al., *Distributed Prediction of Unsafe Reconfiguration Scenarios
  of Modular Robotic Programmable Matter*, IEEE Transactions on Robotics, 2021.
  https://doi.org/10.1109/TRO.2021.3074085 . Motivation for checking safety before
  acting. Its mechanical-equilibrium solver is not implemented here, and its
  physical stability guarantees are not claimed.
