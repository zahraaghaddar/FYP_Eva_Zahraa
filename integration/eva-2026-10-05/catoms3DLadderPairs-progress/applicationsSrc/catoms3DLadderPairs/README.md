# Catoms3D tall paired ladder

This application constructs a tall, narrow 36-Catom ladder using only native
Catoms3D pivot rotations and messages sent over real connected interfaces.
The initial state is one grounded line at `(x,5,0)`, `x=24..59`; consecutive
Catoms are the 18 permanent dimers.

## Final geometry

There are 14 blue Catoms in each rail and four yellow two-Catom rungs at
levels `z=2,5,8,11` (28 blue + 8 yellow = 36).

The FCC-compatible front silhouette is `B YY B`:

```text
L(z) = (40 + z/2, 13 + z/2, z)                 z=0..13
R(z) = L(z) + (2,-1,0)                         z=0..13
rung A(z) = L(z) + (1,0,0)                     z=2,5,8,11
rung B(z) = L(z) + (1,-1,0)                    z=2,5,8,11
```

The validation camera looks along FCC `(1,1,0)`. Its horizontal coordinate is
proportional to `x-y`, so the rail/rung cells project at offsets 0, 1, 2, 3.
The visible silhouette is exactly `B YY B`, both rails project straight, and
both rung Catoms project horizontally.

## Motion and communication

Every position change after startup is returned by
`Catoms3DMotionEngine::getAllRotationsForModule()` and executed by
`Catoms3DRotationStartEvent`. Before every pivot the moving Catom obtains one
partner approval and one mechanical-support approval over physical
`P2PNetworkInterface` links. `onMotionEnd()` validates the expected cell,
permanent-pair adjacency, occupancy and grounded support, then sends exactly
one pivot-complete message.

Construction is bottom-up in five waves. Waves 1--4 extend both rails and add
one supported two-Catom rung after both rail supports acknowledge. Wave 5
adds the final upper rail pairs. The two bases touch the floor and the two top
rails touch the roof collision mask. Pressing `d` requests detach approvals
and replays all native primitives in exact reverse order.

The external `building.obj` provides the gray wall/roof appearance.
VisibleSim's external/obstacle models are graphical in this checkout, so
`buildingCellBlocked()` and `buildingSweepClear()` mirror them with an
application collision mask used by destination, route and swept-path checks.

Four additional visible obstacles use the same dual representation: colored
`<obstacle>` cubes for rendering plus exact application collision volumes:

- teal low block: `(34..36,7..8,0..1)`;
- purple tall pillar: `(50..51,8..9,0..5)`;
- orange wide barrier: `(28..31,11..12,0..2)`;
- green start-line block: `(60..61,6..7,0..1)`.

Candidates whose destination or conservative swept bounding box touches any
of these cells are discarded before communication authorization. The planner
then enumerates another native rotation. Set
`CATOMS_LADDER_INJECT_ROUTE_BLOCK=1` to add a temporary block at `(25,6,0)`;
the regression records its rejection and still completes by replanning.

## Responsive interface

The original text HUD is now presented as three compact panels: Run Status,
Communication, and Controls. At 1100 pixels or wider they are centered in one
row; from 760 to 1099 pixels they use a centered 2+1 layout; below 760 pixels
they stack vertically. Panel widths are calculated from the current GLUT
viewport, so the layout has no horizontal scrolling or clipped text.

## Build and run

```sh
cd /home/eva/VisibleSim-master
make -C applicationsSrc/catoms3DLadderPairs -j2
cd applicationsBin/catoms3DLadderPairs
./catoms3DLadderPairs -c config.xml -r
```

Controls: `r` start/restart, Space pause, `n` one controller step, `d` exact
reverse disassembly, `c` front camera, and `v` side/context camera.

Deterministic forward/reverse regression:

```sh
CATOMS_LADDER_TEST_REVERSE=1 ./catoms3DLadderPairs -t -c config.xml -s 100000000000
../../applicationsSrc/catoms3DLadderPairs/validate_trace.sh \
  ladder_pairs_trace.log config.xml --require-reverse
```

Missing-acknowledgement negative test:

```sh
CATOMS_LADDER_DROP_SUPPORT_ACK=LEFT \
  ./catoms3DLadderPairs -t -c config.xml -s 3000000000
```

Injected-route replan test:

```sh
CATOMS_LADDER_INJECT_ROUTE_BLOCK=1 \
  ./catoms3DLadderPairs -t -c config.xml -s 10000000000
```

The obstacle-enabled verified baseline on this host used 911 forward pivots
and 911 exact inverse pivots. The whole ensemble can split into up to four
components while dimers deploy, but every permanent pair stays adjacent,
every pivot has a grounded support path, and the initial/final structures are
each one component.
