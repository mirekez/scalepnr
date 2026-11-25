# fanout_island_landing

Verify replacing a route preserves a sibling's borrowed DST beyond a GAP.
The two branches share an island after their common interrupted prefix.

## Fixture

- Install the captured parent and sibling in an abstract numeric graph.
- Make two partial cuts and preserve whole neighboring CBs.
- Keep the shared landing at (50,32)/DST3619.
- Arrange one real owner and one borrowing sibling at that landing.
- Install a foreign owner on the parent's original approach.
- Provide a fourteen-hop replacement with an intermediate LOCAL.

## Checks

- Cancelling the candidate repair leaves leases and owners intact.
- The parent takes the continuous replacement path.
- Replacing the parent leaves DST3619 leased.
- The surviving fork has a live owner for its reused landing.
- A subsequent cut can use that DST as a retained boundary.
- The landing remains protected from another source.
- Tearing down the surviving sibling frees only its resources.
- The repaired parent's route stays complete.
- Audit route registrations and ownership after each operation.

## History

Source replacement previously skipped shared islands after the first GAP.
The replay now creates its starting islands with complete whole-CB cuts.
