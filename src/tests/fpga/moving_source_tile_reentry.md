# moving_source_tile_reentry

Exercise source Repair on a captured path through 45 physical jumps.
Build separate Crossbar types from the witness's numeric arcs.
Retain the physical order and all repeated Tile coordinates.
Tile (4,21) uses a DST-to-LOCAL bridge to reach its outgoing SRC.
Use mapped output and input LOCALs and leave the intervening nodes free.
The path arrives in Tile (4,19) through three different DSTs.
Check physical reachability before applying the Repair policy.
Audit Tile lease and registration ownership before any routing.

Call the production unbound source Repair entry with a 44-hop limit.
Require failure without an installed route or destination fragment.
Audit leases and registrations after the failed attempt.
Extend the witness from its original terminal to a fourth arrival in Tile (4,19).
Use a distinct free SRC, DST and mapped sink LOCAL for the extension.
Audit physical reachability at the extended endpoint before searching.
Require the visit limit to reject the extended path with room for all its jumps.
Check that failure leaves the binding and destination wires empty.

Route to the original sink with room for all 45 physical jumps.
Require completion through the third arrival in Tile (4,19).
Count the 45 installed jumps and the three committed arrivals.
Audit the full fixture again after route installation.

## History

Originally captured a free physical path with a necessary third arrival.
Updated for three legal arrivals and a separate rejected fourth arrival.
Replaced the zero-offset jump at (4,21) with the LOCAL bridge.
