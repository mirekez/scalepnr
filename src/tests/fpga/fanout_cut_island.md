# fanout_cut_island

Verify an unequal whole-CB cut preserves a sibling's borrowed branch DST.
The parent and sibling share a prefix before their private routes diverge.

## Fixture

- Start with a common trunk and two complete branches.
- The parent owns the arrival at (53,35)/DST26.
- The sibling uses that arrival for its private branching SRC.
- Cut the parent's route more deeply than the sibling's route.
- Keep the earlier transition into the surviving downstream island.
- Run both owner registration orders in separate tests.

## Checks

- Preview releases only nodes actually removed by the cuts.
- The borrowed DST is absent from the released footprint.
- Both contested SRCs become free.
- The surviving sibling retains a real owner for DST26.
- A later cut makes DST26 the sibling's new repair boundary.
- A synthetic bypass joins the new boundary continuously.
- Removing the parent leaves the repaired sibling complete.
- Removing the last borrower releases DST26.
- Audit node leases and route registrations at every transition.

## History

A retained fork previously lost its lease when an unequal cut removed its owner.
Updated the cut footprint to reflect complete visits to each cut CB.
