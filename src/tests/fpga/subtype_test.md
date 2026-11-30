# subtype_test

Verify that each Crossbar subtype represents the wires available at its Tile.
The test checks numeric topology against the physical switch and Tile data.

## Internal wire fixture

Two Tiles share the same initial Crossbar type and same-wire continuation.
One Tile has an actual jump landing on that wire from a neighboring Tile.
The other Tile can use the wire only through its internal programmable arcs.
An attached resource Tile shares the Crossbar of the internal wire.

## Checks

The internal wire becomes one JOINT with both of its directed connections.
Its annotations follow the new typed endpoints.
The old SRC and DST disappear from jump topology and presence masks.
Physical arrivals and departures keep their jump roles and connectivity.
The attached resource Tile follows the converted subtype.
The database audit verifies physical provenance for the generated subtypes.
It checks focused incoming jumps, termination, and dedicated LOCAL links.
It also checks separate register Takeoffs and shared subtype storage.

## Running

Build the `subtype_test` target and run `ctest -R '^fpga.subtypes$'`.
The database audit requires the prepared database under `tests/prjxray/db`.

## History
Added the wire-role case after a same-Tile relay appeared as a jump in Grounding.
