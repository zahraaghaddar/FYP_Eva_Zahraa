# Zahraa's detachment-only handoff to Eva

Start here. This package contains Zahraa's standalone safeDetach source, configurations, tests and saved test evidence. It contains no ladder formation application or ladder planner. There are no compiled binaries or simulator-core libraries in this ZIP.

## Install and demonstrate

Use an existing compatible VisibleSim checkout with its Catoms3D simulator library built and its normal C++/OpenGL dependencies installed, on Linux or Ubuntu/WSL. This is an application overlay, not a standalone installation of VisibleSim.

Copy the supplied applicationsSrc/safeDetach, applicationsBin/safeDetach and doc/safeDetach folders into the corresponding folders of that checkout. If a safeDetach folder already exists, back it up or compare it before replacing files. Eva's ladder application stays in its own folder.

From the VisibleSim root:

```sh
make -C applicationsSrc/safeDetach -j2
cd applicationsBin/safeDetach
sh run-paired.sh
```

Use the launcher above: it explicitly selects config-paired.xml. The other configurations are older single-Catom regression fixtures. Press r if paused; i opens the communication sidebar.

## What this example does

Eight Catoms begin in a line. Catoms 1 and 2 depart through six alternating partner-supported rotations and stop next to each other at (5,8,0) and (4,8,0). The remaining six Catoms stay connected. Every destination is at ground level. There is no ladder formation.

The controller checks initial state, reciprocal connections, requested pair, alternating turns, occupancy, bounds, native motion clearance, pair adjacency, grounded components, source connectivity, prepare/ready messages, dispatch revalidation and exact arrival. Final completion requires actual separation from the source.

## Integration agreement to make later

Eva owns ladder targets/routes and formation. Zahraa owns departure validation and verified departure completion. Agree on the selected pair, staging poses including orientations, one controller that owns motion, and a handoff signal after successful detachment. Do not run two motion controllers in the same world. Controller::requestMove validates individual targets, but the current paired demo is driven by XML; it is not a finished plug-and-play adapter for Eva's planner.

Pairs alternate individual rotations; they do not translate as one rigid body. The current departure requires the pair partner to be the supporting pivot. Eva's later external-support climbing needs its appropriate authorization protocol. Pair adjacency is checked at stable endpoints; native motion temporarily disconnects moving interfaces.

## Unfinished items -- do not claim full proposal completion

- Full paired safe-return validation: inverse endpoints are checked, but the paired sequence is not executed/validated back to its initial configuration.
- Automatic selection of departure pairs and routes: these are currently supplied in XML.
- Integration adapter and joint acceptance tests with Eva's planner.

Ground reachability is a graph condition, not mechanical balance or load-capacity simulation. Collision checks use the native Catom motion model; this demo has no building mesh collision model.

## Tests and evidence

From the VisibleSim root:

```sh
make -C applicationsSrc/safeDetach test-paired
make -C applicationsSrc/safeDetach test-sequential test-communication
```

The sideways route passed 11 live paired cases and 9 graph cases. The earlier broader regression run passed 141 checks, before the sideways XML route update. Saved outputs are in evidence/. They are previous local results, not a guarantee about a different simulator version or arbitrary future scenes.

Read doc/safeDetach/PAIRED_DETACHMENT_ONLY.md for code responsibilities and algorithms. Some evidence paths in that document refer to Zahraa's original checkout; this ZIP puts the three main logs in evidence/.

MANIFEST.csv records SHA-256 hashes of all other packaged files so copies can be verified.
