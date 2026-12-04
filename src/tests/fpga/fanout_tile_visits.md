# fanout_tile_visits

## Purpose

A fixed Fanout trace starts at a retained DST and inherits the earlier Tile
visits along its source-connected prefix. Numeric DSTs can remain free even
when their Tile has already reached the three-visit limit.

## Fixture

A trunk supplies the first branch point. The re-entry control retains two
visits, then Grounds through the third arrival at a distinct DST.
The blocked control retains three visits before the free fourth exit.
Both near and distant geometries use the same visit pattern.
Each geometry also has a control with a legal detour from the parent.
The near detour initially moves away from the sink and stays within the Grounding window.

## Checks

Use a small recursion allowance for the fourth-arrival and detour controls.
The fourth arrival must leave its SRC and DST free in all blocked cases.
Require completion when Grounding needs exactly the third arrival.
With the legal detour, the Fanout must complete and own the detour's exit
and final landing at the sink.
Audit every Tile for missing leases, orphan leases and stale registrations.

## History

Revised when fixed Fanout tracing began carrying Tile visits into its
suffix search. The routing limit now admits three visits per Tile.
