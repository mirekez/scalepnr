# preserved_route_repair

Repair partially routed nets while preserving their fixed endpoints.

- Build a synthetic source tree with 32 sinks.
- Eight branches share a contested transit hop.
- The other 24 branches fork before that hop.
- Preserve the source tree and mark its endpoints fixed.
- Grounding preemption cuts the shared transit.
- Queue the eight affected connections through production Fanouts.
- Keep the requester's newly grounded route occupied.
- Repair each GAP through a free bypass.
- Require the private trunk prefix to remain a Fanouts repair task.
- Require all 32 connections to finish.
- Reject repairs left in a deferred Moving queue.
- Preserve unaffected branch geometry and allow one survivor to own the shared Takeoff.
- Keep every fixed endpoint in its original placement.
- Audit every Tile's leases against the live route owners.
- Repeat the repair with the router's explicit device pointer.
- Measure four, five, and six Tiles between the trimmed GAP anchors.
- Require full search at distances four and five.
- Require the fast angle selector at distance six.
- Verify the chosen replacement uses the available physical exit.
- Preserve the source anchor and nearest downstream routed fragment.
- Audit the repaired boundary cases for missing or orphaned leases.

History:

- Kept private-prefix GAPs in the Fanouts repair stage.
- Added distance-boundary checks when repair moved to RouteRepair.
