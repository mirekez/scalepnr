# Map Reduce final driver move

This replay routes the saved netlist and pinout from `routing.synth.1k.map_reduce` at `b76105c0`.
The unfinished connection is LUT2 `$abc$16290$lut$aiger16289$1417:O` to LUT6 `$abc$16290$lut$aiger16289$2437:I4`.
Its resource slots `(30,67)/139` and `(33,68)/3` use Crossbars `(31,67)` and `(32,68)`, respectively.

## Historical snapshot

The hook writes all grid tiles on entry to attempt 4381, before any placement or lease change by that call.
The fixture keeps every tile in the inclusive window from `(25,62)` to `(35,72)`.
Tiles record resident cells, packing slots, typed leases, pin leases, dead ends and incoming masks.
The full dump is `tiles.before.txt`. Writing it is excluded from the connection deadline.

## Acceptance

CTest requires a successful exit and checks every routing stage, the admitted cell count, and clock coverage.
The historical mode reconstructs live routes and owners, including bindings outside the window.
It requires all 121 tile blocks to match the captured snapshot.
On the known failure, it checks the selected input and at least 20,000 replacement expansions.
A run that matches the captured state and routes to completion also passes historical verification.

## Running

Enable `SCALEPNR_SYNTH_ROUTING_TESTS` and prepare the Project X-Ray database.
Run `ctest --test-dir build-release/main -R '^routing\.replay\.1k\.map_reduce_driver_move$' -V`.
Run the Python script with `--verify-historical-window` and the original snapshot-capable binary to check attempt 4381.

## History

The original failure explored 28,000 replacement states. The first capture reproduced 24,000. Current main completed the saved design.
