# routing_50k_90

Route the deterministic 50,000-cell puzzle on a 100 by 100 Tile mesh.
Use 90% of the mesh links for the generated reference design.
Four percent of the original nets supply one large fanout tree.
Run with `ctest -R '^puzzle.routing_50k_90$'`.

## Mesh

- Generate a fixed grid with eight jump directions.
- Provide physical jump lengths 1, 2 and 4.
- Encode each jump's Tile offset and track in its numeric SRC and DST IDs.
- Generate balanced links and assign them to deterministic reference routes.
- Audit link occupancy, route geometry and shared fanout prefixes.
- Clear the reference routes and their leases before rerouting.

## Checks

- Finish a Basic trunk for every source before extending its fanouts.
- Complete the Fanouts and any remaining Moving stages within the fixture deadline.
- Verify every binding and every final route lease.
- Check that each reference jump encodes its actual Tile displacement.
- Keep the original mesh, seed and time limits when changing the encoding.

## Diagnosis

The first trunk starts in Tile (16,10) and ends in Tile (24,13).
Its direct trace exposes offset errors before congestion develops.

## History

2026-11-26: generated SRC and DST IDs use the same encoding as the Crossbar parser.
