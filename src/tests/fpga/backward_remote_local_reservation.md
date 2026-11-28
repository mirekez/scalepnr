# backward_remote_local_reservation

Check a packed input reservation against a backward LOCAL bridge.
Pack an input with a physical mapping to LOCAL32 in the middle Tile.
Its reservation map begins cold and its pin has no lease.
The driver and sink lie on opposite sides of that Tile.

## Reserved bridge

Connect the middle DST to SRC through LOCAL32.
The cold reservation must block the bridge when first encountered.
Check that the initialized reservation identifies the correct driver.
Repeat with the warm reservation and require the same result.

## Unrelated reservation

Build a fresh fixture with the same packed input.
Connect the middle DST to SRC through LOCAL33 instead.
The reservation for LOCAL32 does not block that bridge.
The trace must find the original driver through LOCAL33.
Check that the reservation still belongs to LOCAL32.

## State checks

Verify SRC, DST, JOINT and LOCAL occupancy after each trace.
Check that the packed pin still has its original lease state.
Each graph starts fresh so deadend state cannot cross variants.

## History

The test now isolates each reservation on one transit LOCAL bridge.
