# fanout_complete_input_other

Reject reuse of a complete sibling route to a different input.
Use raw exact GAP Repair to observe a failed repair in isolation.

## Fixture

Install two complete sibling bindings on the same source tree.
Connect both to the same physical input.
Add an interrupted third binding from the same source.
Keep its destination at a different physical input.
Leave the third binding’s GAP open.
Keep all leases attached to their original registered owners.

## Checks

Require the GAP attempt to fail.
Compare both siblings’ physical paths before and after Repair.
Keep the third binding incomplete.
Compare complete route history around the failed search.
Check that the foreign input has no new claim.
Keep the original source and sink coordinates.
Prove the requester gained no connected suffix.
Audit physical leases and registrations.
Contrast with same-input reuse in the positive companion.

## History

Started as the different-input control for complete input reuse.
Moved the immutability check to the raw GAP primitive.
