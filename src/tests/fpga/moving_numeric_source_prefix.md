# moving_numeric_source_prefix

Verify that Destination Moving can reuse a numeric source-connected prefix.
Exercise both successful and malformed sibling route bindings.

## Fixture

Install a real source hop and a mapped alternate destination.
Represent the driver LOCAL as a source reference in this variant.
Cut a transit Tile to leave a real retained prefix and a gap.
Run the branch with or without a source index.
Use both a shared RTL net and an alias of the same physical source.
Vary which route is removed first after successful sharing.

## Checks

Require a live source SRC before accepting a retained prefix.
Check that the successful new branch borrows the same source hop.
Keep the driver LOCAL and the physical output pin unleased.
Preserve the sibling when building the replacement.
Keep the necessary SRC lease after removing either branch.
Check whether the surviving route uses the landing before testing its DST.
Reject the malformed prefix and leave existing leases unchanged.
Remove both bindings and ensure every route lease is released.
Audit the live route owners after each successful mutation.

## History

Make missing-source and missing-landing controls independent of free Takeoff.
