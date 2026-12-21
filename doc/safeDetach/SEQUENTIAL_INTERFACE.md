# Sequential departure interface

Verified in the GUI: two ordered departures completed, four messages processed, and the overlay displayed SEQUENCE COMPLETE. All six sequence tests passed. The pictured structure is an interface demonstration, not Eva's ladder target.

![Actual sequential interface after both departures](screenshots/sequential-complete.png)

The `sequential` mode accepts an ordered XML list of individual departures. It executes only the requested module and cell for each step. After verified arrival it saves the new scene, waits 1.5 simulated seconds, and evaluates the next request against that updated world. A rejection or execution failure stops the sequence: later requests do not execute. There is no automatic substitute, random move selection, ladder formation or return sequence.

Run from Ubuntu/WSL:

```sh
cd /mnt/c/Users/lenovo/OneDrive/Desktop/VisibleSim-master
make -C applicationsSrc/safeDetach
cd applicationsBin/safeDetach
./safeDetach -r -c config-sequential.xml
```

Press **i** to open the communication sidebar. Omit `-r` to start paused, then press lowercase r. Red marks the current mover; yellow marks its pivot. The overlay shows step 1/2 followed by 2/2 and the actual safety checks. The demonstration moves module 1 from (3,5,4) to (3,5,5), then module 5 from (7,5,4) to (6,5,5). Modules 2–4 remain fixed. Successful completion means two verified departures and four delivered prepare/ready messages.

```xml
<safeDetach mode="sequential" communication="true" showChecks="true">
  <move module="1" x="3" y="5" z="5"/>
  <move module="5" x="6" y="5" z="5"/>
</safeDetach>
```

This is an ordered request interface for a supplied plan. Eva can supply the move list, but this example is not her ladder plan and does not claim a final ladder. Each target must be reachable by one supported native rotation. Multiple rotations require multiple entries, potentially for the same module, each revalidated in order. An empty sequence and malformed entries are rejected at configuration time.

The controller logs `SEQUENCE_STEP`, `SEQUENCE_STEP_COMPLETE` and `SEQUENCE_COMPLETE`; a failure logs its specific check reason followed by a sequence stop. The cursor advances only on verified arrival. Existing `evaluate` and `requestMove` remain the low-level API, but callers must not inject extra requests while the XML driver owns the sequence. Live planner callbacks/streaming requests are a separate integration contract; this mode consumes a finite list parsed at startup.

`make -C applicationsSrc/safeDetach test-sequential` covers ordered and reversed valid sequences, rejection of a second step with suppression of the third, rejection of the first step, an empty sequence and a single-step sequence. It checks actual native motion/message counts, completion ordering and the absence of attachment/return execution. Logs are `applicationsBin/safeDetach/sequential-*.log`.
