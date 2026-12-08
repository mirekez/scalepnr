# routing_fanout_forest

Route a deterministic 50,000-cell design on a 100 by 100 Tile mesh.
Merge 80% of the reference nets into 12,000 fanout trees.
Run with `ctest -R '^puzzle.routing_fanout_forest$'`.

## Mesh

- Generate abstract SRCs and DSTs with physical jumps of lengths 1, 2 and 4.
- Use half of the mesh links for the generated reference routes.
- Join reference paths into trees with two or more sink connections each.
- Audit shared prefixes before releasing the reference route leases.

## Execution

- Prepare the immutable routing topology before timing the first Basic connection.
- Schedule one Basic trunk for each physical source.
- Finish unresolved seeds through production Moving Trunks before routing their Fanout branches.
- Route unresolved Fanout branches through production Moving destinations.
- Audit the final route binding for every sink.
- Run within the fixture's shared routing deadline.

## Failure diagnosis

The saved Fanout failure for `puzzle_net_35542` has a free three-jump path
from (59,71)/DST23 to LOCAL25 in (61,76). Its early sink entries can consume
the allowance before Docking considers the entry that connects to the branch.

## History

2026-11-28: report Fanout failure before entering another fixture stage.
On 2026-11-28 Grounding began checking two-relay joins across free sink entries.
On 2026-12-07 the shared harness stopped feeding Moving handoffs back into Basic.
On 2026-12-08 the fixture adopted the production ordering and dispatch for both Moving stages.
