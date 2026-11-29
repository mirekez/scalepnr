# angle_source_same_joint

Retry another SRC through the same JOINT in angle_gap_priority_case(5).
Run the fpga.angle_source_same_joint CTest case.

The retained prefix arrives at (10,2)/DST12.
JOINT31 connects the arrival to SRC30 and SRC34.
Angle priority selects SRC30 before SRC34.
SRC32 is a lower-priority alternative through JOINT33.
SRC30 reaches (16,2)/DST50 and SRC70 continues to (17,2)/DST71 and LOCAL72.
LOCAL72 has no outgoing arc and is not the requested sink.
SRC34 instead reaches an intermediate Tile with a usable sink connection.
All topology and names are abstract.

The GAP decision log must show SRC30 attempted before SRC34.
The shared JOINT must remain available after the first recursive failure.
The completed route must use SRC34 and three physical jumps.
The test does not change the angle ordering to obtain that result.
GAP Repair reads persistent SRC marks but must not create them.
The search produces one GAP success without starting a source search.
Neither the failed SRC30 nor the successful SRC34 gains a mark here.
Immediate cancellation preserves leases and existing marks.
A one-state cap must leave the untried exit unmarked.
Route and ownership audits check the final binding.
Teardown verifies that no private resources remain occupied.

History: added for JOINT cursor loss, then moved Repair traversal from Docking.
History: only TraceRouteForward and TraceRouteBackward now learn marks.
2026-11-26: encoded the three fixture exits to match their physical offsets.
2026-11-29: switched the trace assertion to exact GAP decisions.
