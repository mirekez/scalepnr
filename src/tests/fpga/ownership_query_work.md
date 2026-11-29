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
Legacy registrations can scan complete routes and still report the same owners.
Unroute and republish a binding to check that the cache follows the live registry.
Append a local Takeoff and Grounding and compare the owner and transit results.
Check a working set greater than 64 Tiles without rebuilding the same Tile.

## History

Added for repeated full scans of high-fanout source trees.
Extended after Example 1 visited millions of fragments while preparing Moving anchors.

All fixture node and net names are synthetic.
