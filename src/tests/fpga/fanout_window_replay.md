# fpga.fanout_window_replay

## Purpose

Replay the placed Fanout that approached Example 1's sink Crossbar
at (57,85) from a retained branch at (62,85).

## Fixture

The numeric 10×10 capture begins at (53,81). The fixture uses local
coordinates and generates every Crossbar node name from its type and ID.
It restores the original occupancies, deadends, reservations, endpoint
placements and complete sibling route. Physical links end inside the window.

The retained DST can approach (58,84), where SRC_3858 and its landing
DST_3857 at (57,85) are both occupied in the snapshot.
The target input LOCAL_119 is free.

## Checks

Generic Fanouts leaves the captured connection incomplete, preserves the
retained sibling and both placements, and installs no partial sink route.
The control releases the two recorded ends of that one physical jump.
Fanouts must reuse the retained DST, follow the exact freed jump and
Ground through JOINT_19 and JOINT_5 to LOCAL_119 at the original placement.
The control must reclaim the jump and lease the mapped input pin.

## History

Captured during Example 1 routing and replayed with the two-node fast
endpoint effort and the standard full-search allowance.
