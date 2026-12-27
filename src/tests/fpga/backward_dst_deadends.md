# backward_dst_deadends

Backward tracing uses persistent DST marks when choosing incoming JUMPs.
Run `ctest --test-dir build -R "^fpga.backward_dst_deadends$" --output-on-failure`.
The fixture runs `backward_dst_deadends_regression()` in `fanout_gap_replay.cpp`.

The fixture connects three Tiles using abstract node numbers.
JUMPs connect SRC_10 to DST_11 and SRC_20 to DST_21.
The route must reach the sink input LOCAL.
A second fixture gives one DST two incoming JUMPs from opposite directions.
One live predecessor prevents marking. An empty row also prevents marking.
Checking a fixture index must leave the angle tables unprepared.

Forward expansion reads SRC deadends and backward expansion reads DST deadends.
A deadend in the other direction must not reject a connection.
A JUMP from the driver Tile can finish the route without clearing a DST mark.

Each trace updates only its own directional mask.
Learning requires all directional exits to have persistent deadend marks.
A busy lease can later unwind or be preempted, so it cannot prove a mark.
Lease restoration must retain learned deadend bits.

Moving checks placement eligibility independently of free transit.
An ineligible intermediate Tile receives no placement callback.
SRC-mark controls prove forward marks cannot block backward tracing.
Transit controls must still reject marked directional jumps.

The original regression separated directional deadends from preemption.
Moving controls later covered endpoint eligibility and transit.
The two-source case checks the direct lookup added when angle sorting was removed.
