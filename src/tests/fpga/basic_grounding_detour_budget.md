# basic_grounding_detour_budget

Complete the captured Basic Grounding approach using an explicit caller limit.
The free prefix from (41,8)/LOCAL146 reaches (37,36)/LOCAL83's Grounding window.
A registered foreign transit occupies the required terminal approach.

## Required checks

An independent reachability check must find the sink blocked before the cut.
Immediate cancellation must leave the requester and the victim alone.
The explicit positive request has 2,097,152 states and a 17-hop bound.
Require completion on the first source attempt after checking existing Takeoff.
Allow only the exact Grounding cut whose resources belong to the victim.
Count one accepted cut and one complete physical requester binding.
Verify both fixed endpoints and the 17-hop route bound.
The displaced route must retain a GAP and its unaffected fragments.
Reject the victim’s occupied GAP origin and route the released victim through its private bypass.
Audit all leases and registrations before and after requester teardown.

## Controls

The protected-owner variant reaches the same owner and refuses the cut.
The disconnected variant removes the actual terminal continuation.
The test supplies the search limit directly to the source-routing entry point.
The fixture uses abstract numeric connectivity and registered owners.

The fixture uses inter-Tile obstructions and JOINTs for its internal continuations.

## History

Gave the victim a separate departure so the cut tests only the sink DST.
2026-11-26 — sized the allowed states to reach the captured approach in encoded angle order.
