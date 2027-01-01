# LOCAL and DST source order

Example 1 lost every free SRC during a Basic routing attempt.
The recorded driver was at (54,68) and its sink was at (54,59).
The fixture uses numeric routing nodes and synthetic names.

## Fixture

LOCAL 161 has the 24 recorded exits.
The snapshot includes 16 busy SRCs and no SRC deadends.
Only SRC 248 is both busy and reachable from LOCAL 161.
DST 161 has two synthetic exits disjoint from the LOCAL exits.
The original run did not record which earlier query caused the collision.

## Checks

The tests run visitAllForwardJoinNodes() from each typed node.
They reject each departure so the search visits every eligible SRC.
The snapshot checks all 24 exits before applying the recorded leases.
The next search must visit exactly the 23 free exits.
The DST-first and LOCAL-first tests compare against separate Crossbars.
A third search from the first role must repeat its original sequence.
The direction sweep checks both roles across 225 headings twice.

## History

The old cache used overlapping bits for the heading and node role.
A DST query could replace a LOCAL's exits with its own.
Separate key fields fixed that collision.
The regression now checks live callbacks after removal of the cache.
