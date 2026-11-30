# moving_source_tile_reentry

Exercise source Repair on a captured path through 45 physical jumps.
Build separate Crossbar types from the witness's numeric arcs.
Retain the physical order and all repeated Tile coordinates.
Tile (4,21) uses a DST-to-LOCAL bridge to reach its outgoing SRC.
Use mapped output and input LOCALs at the ends of the route.
Leave the intervening nodes free of other owners.
The path arrives in Tile (4,19) through three different DSTs.
Check physical reachability before applying the Repair policy.
Audit Tile lease and registration ownership before any routing.

Call the production unbound source Repair entry with a 44-hop limit.
Require failure without an installed route or destination fragment.
Audit leases and registrations after the failed attempt.
Repeat with ample room for all 45 jumps and the same physical endpoint.
Require the two-entrance policy to reject the only path to that endpoint.
Check that failure leaves the binding and destination wires empty.
Audit Tile entrance counts and ownership after the longer attempt.

Add a new sink LOCAL reached directly from the Tile's second arrival.
Its route follows the first 29 physical jumps of the same witness.
Run source Repair with the same ample budget for the new Grounding pin.
Require the legal second arrival to produce a complete route.
Check that the installed route has the captured 29 physical jumps.
Audit the full fixture again after route installation.

## History

Originally captured a free physical path with a necessary third arrival.
Updated for the two-entrance search rule and added a legal terminal control.
Replaced the zero-offset jump at (4,21) with the LOCAL bridge.
