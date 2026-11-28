# backward_local_successor_return

Resume the backward fast cursor after one LOCAL bridge reaches a dead DST.
The middle SRC has two distinct one-LOCAL paths to predecessor DSTs.
The first path uses LOCAL32 and reaches DST20.
The second path uses LOCAL33 and reaches DST21.
Only DST21 has a physical connection from the driver.

## Required checks

The trace expands the free sink ingress.
It tries the bridge through LOCAL32 first and reaches the dead DST20.
It returns to the parent's cursor and tries LOCAL33.
The second bridge reaches the driver through DST21.
The result keeps the chosen typed LOCAL arc.
The route does not contain any fragment from the rejected bridge.
Check the number of Tile expansions and driver probes.

## Controls

Occupy LOCAL33 and require the search to exhaust.
Cancel on descent and require a failed connection.
Check that both failure cases preserve original live occupancy.
Compare SRC, DST, JOINT, LOCAL and pin masks for every Tile.

## History

The original fixture used successors of a two-LOCAL chain.
The current graph exercises backtracking between single-LOCAL paths.
