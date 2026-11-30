# subtype_test

Verify each Tile's Crossbar topology against switch and fixed-wire data.

## Internal wire fixture

Two Tiles share the same initial Crossbar type and same-wire continuation.
One Tile has an actual jump landing on that wire from a neighboring Tile.
The other Tile can use the wire only through its internal programmable arcs.
An attached resource Tile shares the Crossbar of the internal wire.
A second fixture returns a fixed wire to its source CB after a switchable tap.

## Checks

The internal wire becomes one JOINT with both of its directed connections.
Its annotations follow the new typed endpoints.
The old SRC and DST disappear from jump topology and presence masks.
Physical arrivals and departures keep their jump roles and connectivity.
The attached resource Tile follows the converted subtype.
The first external landing and the return tap both retain their DST roles.
The database audit verifies fixed-wire provenance for generated subtypes.
It checks focused incoming jumps, termination, and dedicated LOCAL links.
It also checks separate register Takeoffs and shared subtype storage.

## Running

Build `subtype_test` and run `ctest -R '^fpga.subtypes$'` with the prepared device database.

## History
Added after Grounding exposed a same-wire relay and a missing return tap.
