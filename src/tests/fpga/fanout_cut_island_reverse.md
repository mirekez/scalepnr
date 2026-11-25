# fanout_cut_island_reverse

Verify a Fanout can rejoin a retained island when siblings are registered in reverse order.
The caller must still use the live boundary of the retained suffix.

## Fixture

- Start with two routed siblings and a numeric shared approach.
- Register the surviving sibling before its parent branch.
- Release each named Tile CB in its entirety.
- Keep each neighboring CB's complete route.
- Form the retained downstream island at its original DST.
- Offer the captured connection from the live upstream prefix.

## Checks

- Find the expected GAP boundary in the fixture.
- Preserve the live prefix and the arriving branch point.
- Confirm the final retained DST still has its owner.
- Resume routing through the surviving island.
- Verify every hop in the reconstructed path.
- Keep the sibling and foreign routes intact.
- Verify the affected route's completion.
- Check that leases match the live fragments.
- Exercise the same cuts with reversed owner registration.

## History

Updated the captured cut footprint to match whole-CB ownership.
Run `ctest --test-dir build-release -R '^fpga.fanout_cut_island_reverse$'`.
