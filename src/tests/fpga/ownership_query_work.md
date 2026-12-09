# ownership_query_work

Compare indexed numeric owners on long Fanout paths with exhaustive enumeration.

## Fixture

Thirty-two registered routes each cross 128 Tiles.
The middle Tile has typed edges and duplicate fragments within its registered range.
An ordinary Tile is touched by only two fragments of each binding.
Both authoritative and legacy registrations cover shared landings, forks and foreign owners.

## Checks

Keep owner order and stop the predicate at the first rejecting source.
Each indexed Tile builds once while its routes remain unchanged.
The ordinary Tile examines at most 500 fragments across all its bindings.
The direct SRC owner lookup reads at most two fragments per registered binding.
Single SRC and incoming DST cuts find the same victim with either registration.
The authoritative cut lookup reads at most two fragments per binding.
Both index paths skip checks for non-owning replicas and merge repeated typed owners.
The owner index checks transit eligibility once for each newly recorded owner.
Unroute and republish a binding to check that the cache follows the live registry.
Append a Takeoff, Grounding and a later transit hop that upgrades the same DST owner.
An edge with a released arrival still owns its departure when specified.
Check a working set greater than 64 Tiles without rebuilding the same Tile.

## History

Added after Moving anchor preparation scanned millions of fragments on high-fanout trees.
The direct lookup and cut bounds cover repeated ownership checks during Moving.
