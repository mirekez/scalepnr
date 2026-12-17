# fanout_retained_fork_anchor

Verify a fork can repair after a whole-Tile cut and trunk removal.
The cut frees the next CB while the preceding fork remains usable.

## Fixture

Install a completed source trunk before building the branch.
Share the physical trunk prefix with the new branch.
Give the branch a private departure into a transit Tile.
Keep a routed suffix from that Tile to its real sink LOCAL.
Cut the branch SRC in the anchor CB.
Audit the live owners of the shared trunk and branch.

## Checks

Require a GAP starting at the cut CB's anchor DST.
Keep the preceding fork's physical SRC lease.
Require the anchor DST to be free after the whole-CB cut.
Remove the original trunk without losing the retained departure.
Verify removing the trunk does not claim the free anchor.
Repair the branch through the original free route.
Require the repaired branch to reclaim the anchor and become complete.
Audit the live binding and every lease throughout.
Unroute the repaired branch and require the anchor lease to clear.

## History

Align the fork anchor assertion with whole-Tile unrouting.
