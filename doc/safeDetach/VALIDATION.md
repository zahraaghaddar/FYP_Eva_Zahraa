# Detachment validation

Scope correction: the default configuration now uses detachment-only mode and
stops after one checked departure. Two additional tests cover explicit detach mode
and omission of the settings element, requiring one motion with no application
attachment messages or return sequence. The round-trip results below describe the
retained optional modes, not Zahraa's current deliverable.

Validated on 2026-09-24 using Ubuntu through WSL, g++ with C++17, and the
workspace's existing `libsimCatoms3D.a`. The new application compiles and links.
Compiler warnings originate from existing simulator headers (for example unused
parameters). Graph tests compile with `-Wall -Wextra -Werror`.

Command from the project root:

```sh
make -C applicationsSrc/safeDetach test
```

Results:

- Exhaustive connectivity test: all 27,475 connected labelled graphs on two
  through six vertices; compare Tarjan articulation points with independent
  vertex removal and BFS for every vertex. Additional malformed/empty graph checks.
- 38 simulator scenarios passed: default round trip, articulation rejection,
  occupied target, out-of-bounds target, unreachable target, unknown module,
  scripted round trip, an empty target with a blocked route, disconnected initial
  structure, singleton, fixed module, unsupported group, invalid mode, empty
  script, and all 24 module orientations.
- 5 controller fault scenarios passed: overlapping commands, stale scene before
  dispatch, missing attachment acknowledgement, early/stale acknowledgement, and
  a non-idle module state.
- Orientation cases use the actual native rotation interpolation to compare
  inverse and forward trajectories at every animation step (matrix tolerance
  0.001). Each case also executes a complete round trip.
- The default run executes four motions and eight messages, confirms arrival
  before each attachment request, and restores all module positions and orientations.
- The blocked-route scenario contains 174 Catoms, leaves the target empty,
  retains a connected remainder, and rejects movement before dispatch.
- SHA-256 checks confirm the retained proposal and presentation are byte-identical
  to the user-supplied files. Only the copied presentation filename was shortened.

The tests run headlessly; graphical display was not visually inspected. These
tests validate the application within VisibleSim's motion model, not continuous
mesh collision detection, real robot dynamics, or human-load safety. See the
implementation README for the simulation assumptions and research attribution.

Detailed logs are generated under `applicationsBin/safeDetach`. They are ignored
as build/test artifacts. Re-run the command above to regenerate them.
