# fanout_tile_visits

## Purpose

A fixed Fanout trace starts at a retained DST and inherits the earlier Tile
visits along its source-connected prefix. Numeric DSTs can remain free even
when their Tile has already reached the two-visit limit.

## Fixture

A trunk supplies the first branch point. The retained suffix enters the
same Tile twice and ends at a leaf with a free exit back to that Tile.
The third arrival would lead to Grounding at the mapped input LOCAL.
Both near and distant geometries use the same visit pattern.
Each geometry also has a control with a legal detour from the parent.
The near detour initially moves away from the sink and stays within the Grounding window.

## Checks

Run the production Fanout entry point with a small recursion allowance.
The third arrival must leave its SRC and DST free in all four cases.
With only the third-arrival path, the sink must remain incomplete.
With the legal detour, the Fanout must complete and own the detour's exit
and final landing at the sink.
Audit every Tile for missing leases, orphan leases and stale registrations.

## History

Revised when fixed Fanout tracing began carrying Tile visits into its
suffix search, after a captured route entered one Tile three times.
