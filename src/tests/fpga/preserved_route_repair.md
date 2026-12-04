# preserved_route_repair

Repair partially routed nets while preserving their fixed endpoints.

- Build a synthetic source tree with 32 sinks.
- Eight branches share a contested transit hop.
- The other 24 branches fork before that hop.
- Preserve the source tree and mark its endpoints fixed before preemption.
- Grounding preemption cuts the shared transit.
- Queue the eight affected connections through production Fanouts.
- Keep the requester's newly grounded route occupied.
- Repair each GAP through a free bypass.
- Require the private trunk prefix to remain a Fanouts repair task.
- Require all 32 connections to finish.
- Reject repairs left in a deferred Moving queue.
- Preserve unaffected branch geometry and allow one survivor to own the shared Takeoff landing.
- Verify fixed endpoint placement and audit every Tile's leases against live route owners.
- Repeat the repair with the router's explicit device pointer.
- Measure four, five, and six Tiles between the driver DST and sink SRC.
- Require full search at distances four and five.
- Require the fast angle selector at distance six.
- Verify the chosen replacement uses the available physical exit.
- Preserve the physical arrival at the driver DST and the outgoing jump from the sink SRC.
- Audit the repaired boundary cases for missing or orphaned leases.

## History

- Kept private-prefix GAPs in the Fanouts repair stage.
- Added distance-boundary checks when repair moved to RouteRepair.
- December 2026. Updated the distance fixture after the GAP boundary rule reversed.
