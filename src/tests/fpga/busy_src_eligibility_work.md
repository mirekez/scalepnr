# busy_src_eligibility_work

Measure busy SRC ownership work during recursive exact GAP Repair.
Use three scales of incoming DSTs and occupied SRCs.

## Fixture

Use eight, sixteen, and thirty-two distinct incoming DSTs at the hub.
Install thirty-two, sixty-four, or 128 real busy SRCs per scale.
Give each busy resource a routed owner and register unrelated transits.
Exercise a free exit, closed exits, shared routing, and a net alias.
Connect the shared SRC only through its real incoming DST and end the GAP at the mapped input LOCAL.
Give a separate parent DST two shared departures and one foreign SRC.
Place an occupied foreign exit in each child reached from that parent.

## Checks

Require every eligible free arrival to be considered in the closed control.
Check that foreign SRCs are filtered without individual owner queries.
Count one ownership scan at each reached Tile with a reusable departure.
Require two exact busy-SRC checks in the shared and alias controls.
Require the parent to resume its second branch after the first child fails.
Check owner scan counts exactly in the parent and both blocked children.
Preserve sibling and foreign routes, including after immediate cancellation.
Audit every installed node and registration after routing.

## History

Added to prevent full Tile-binding scans for each busy SRC.
Updated for frame-local ownership and canonical LOCAL boundaries.
