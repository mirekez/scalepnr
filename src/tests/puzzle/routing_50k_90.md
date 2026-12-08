# routing_50k_90

Route the deterministic 50,000-cell puzzle on a 100 by 100 Tile mesh.
Use 90% of the links in the reference design and merge 4% of the nets into one fanout tree.
Run with `ctest -R '^puzzle.routing_50k_90$'`.

## Mesh

- Generate eight directions of physical jumps with lengths 1, 2 and 4.
- Encode and verify each jump's physical Tile offset and track in its numeric SRC and DST IDs.
- Generate balanced links and assign them to deterministic reference routes.
- Audit link occupancy, geometry and shared prefixes before releasing the reference routes.

## Checks

- Prepare the immutable routing topology before timing the first Basic connection.
- Finish unresolved Basic seeds through production Moving Trunks before starting Fanouts.
- Route unresolved Fanout branches through production Moving destinations within the fixture deadline.
- Verify every binding and every final route lease.
- Keep the original mesh, seed and time limits when changing the encoding.
- Report a failed batch in its original stage with the first unfinished connection.

## Diagnosis

The first trunk from (16,10) to (24,13) exposes offset errors before congestion develops.
At higher congestion, the saved Basic failure for `puzzle_net_44351` has a free
three-jump path from (18,51)/DST4087 to the input LOCAL in (16,46).

## History

On 2026-11-26 generated IDs adopted the Crossbar parser's encoding. On 2026-11-28 the fixture gained stage-specific failure reporting and Grounding gained the two-relay join.
On 2026-12-07 the fixture stopped recycling Moving Trunks work into Basic.
On 2026-12-08 the fixture adopted the production ordering and dispatch for both Moving stages.
