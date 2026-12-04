# moving_distinct_node_revisit

Exercise the entrance limit on Moving's active forward search path.
Build four Tiles with separate Crossbar types and distinct DSTs.
Start from a leased DST in Tile zero.
Leave Tile zero for Tile one and return through a free DST.
Continue through Tile two to a different free DST in Tile zero.
Continue to Tile one and try a fourth arrival at another free DST.
Run the fast forward trace with a callback that accepts only that fourth DST.
Require failure with exactly one rejected entrance.
Check that Grounding sees the third arrival and never sees the fourth.
A separate callback accepts the third arrival and must complete.
The failure therefore identifies the Tile limit independently of occupancy.
Check that the failed probe preserves the existing root DST lease.

Repeat the trace with Grounding accepting the sibling detour.
That detour enters Tile three twice and returns to Tile zero.
Its final arrival is the second entrance into Tile zero on that branch.
Require successful Grounding at the sibling's distinct DST.
Set up two committed wires that already lead to the root DST.
Leave their SRC and DST leases installed and start a continuation there.
Require its legal second active entrance to reach another free DST.
Check that all active entrance counts unwind to zero.
Check that committed leases survive and temporary leases are released.
Keep the existing expansion bound for the small fixture.

## History

The earlier regression exercised a third angle-guided Tile entrance.
Updated to allow three active entrances and retain the sibling continuation check.
