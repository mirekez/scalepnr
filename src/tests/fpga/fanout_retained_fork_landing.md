# fanout_retained_fork_landing

Verify a fork can repair after a whole-Tile cut and trunk removal.
The cut frees the next CB while the preceding fork remains usable.

## Fixture

Install a completed source trunk before building the branch.
Share the physical trunk prefix with the new branch.
Give the branch a private departure into a transit Tile.
Keep a routed suffix from that Tile to its real sink LOCAL.
Cut the branch SRC in the landing CB.
Audit the live owners of the shared trunk and branch.

## Checks

Require a GAP starting at the cut CB's landing DST.
Keep the preceding fork's physical SRC lease.
Require the landing DST to be free after the whole-CB cut.
Remove the original trunk without losing the retained departure.
Verify removing the trunk does not claim the free landing.
Repair the branch through the original free route.
Require the repaired branch to reclaim the landing and become complete.
Audit the live binding and every lease throughout.
Unroute the repaired branch and require the landing lease to clear.

## History

Align the fork landing assertion with whole-Tile unrouting.
