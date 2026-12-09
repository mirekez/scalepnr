# ownership_query_work

Check the live owner index for numeric routing nodes on long Fanout paths.
Compare every indexed result with exhaustive physical-owner enumeration.

## Fixture

Thirty-two registered routes each cross 128 Tiles.
The middle Tile also has typed edges and duplicate fragments.
An ordinary Tile is touched by only two fragments of each binding.
Routes include shared landings, forks and owners on a second source.
Run with authoritative binding registrations and with legacy net registrations.

## Checks

Keep owner order and stop the predicate at the first rejecting source.
Each indexed Tile builds once while its routes remain unchanged.
The middle Tile fits within its registered fragment ranges.
The ordinary Tile examines at most 500 fragments across all its bindings.
The direct SRC owner lookup reads at most two fragments per registered binding.
Both index paths skip checks for non-owning replicas and merge repeated typed owners.
The owner index checks transit eligibility once for each newly recorded owner.
Unroute and republish a binding to check that the cache follows the live registry.
Append a Takeoff, Grounding and a later transit hop that upgrades the same DST owner.
An edge with a released arrival still owns its departure when specified.
Check a working set greater than 64 Tiles without rebuilding the same Tile.

## History

Added for repeated full scans of high-fanout source trees.
Extended after Example 1 visited millions of fragments while preparing Moving anchors.
The fragment limits also catch duplicate owner checks during index construction.
The direct lookup bound covers repeated ownership checks during Moving.

All fixture node and net names are synthetic.
