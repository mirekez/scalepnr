# lease_release_owner_work

Purpose. Verify owner-aware lease release after a private route is cut.
Run with the fpga.lease_release_owner_work regression.

## Fixture

Thirty-three branches traverse alternating Tiles.
Each branch has a long private prefix and a shared tail.
Per-binding registrations identify the owners.
Two successive cuts exercise independent binding changes.

## Required checks

The cut releases the first affected CB visit in its entirety.
Its predecessor retains the physical departure.
The cut Tile's DST has no lease from the removed wire.
A preserved tail starts at the next complete visit.
The suffix keeps the landing needed by its first retained CB.
Untouched branches keep their physical routes and lease flags.
A later cut can neither change the earlier hole nor restore its claims.

The work counters bound Tile index construction, bindings and fragment scans.
Each released resource must still go through a real owner check.
Audits verify that the remaining leases have live owners.

## History

Added coverage for indexed release of a long private path.
Updated the release and suffix checks for whole-CB visits.
